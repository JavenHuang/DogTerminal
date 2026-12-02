#ifndef NAVIGATOR_H
#define NAVIGATOR_H

#include <QObject>
#include <QVector>
#include <QPointF>
#include "Protocol/DogProtocol.h"

// ============================================================
// 点到点导航控制器（机动控制）
// 策略（已确认）：
//   1. 转向对准阶段：原地转向使机头对准目标航向（±容差）+ 最小前进量
//      （MATRiX walk 在 forward=0 时不执行转向，必须边走边转）
//   2. 直行阶段：固定 maxSpeed 巡航，两种速度策略可切换（见 SpeedMode）
//   3. 软到达：dist ≤ SoftArriveRadiusMul × arriveRadius 发 MR_ARRIVED
//      feedback 但不停车，给服务器留出无缝下发下一个航点的时间窗
//   4. 硬到达：dist ≤ arriveRadius 必停车（即使已发过软到达 feedback）
//   5. 超时/跑飞 硬到达（finishHard + stopRequested）
// 输出为归一化遥控量(joystick)：forward/turn ∈ [-1,1]
// ============================================================
class Navigator : public QObject
{
    Q_OBJECT
public:
    // 速度策略：两种可切换模式，通过 ini 配置 Nav/SpeedMode 选择
    // - Cruise：匀速巡航，vDes 直接硬切 maxSpeed；收油段仍启用（防过冲）
    //   起步猛冲、收油靠 MATRiX 原生
    // - Profile：三段式，起步加速度过渡 → 匀速巡航 → 收油减速度约束减速
    //   更像真车，起步不猛冲；收油段物理约束下减速，避免冲过终点反向大转向
    // 【强制】两种模式都启用收油衰减（stopArriveRadiusMul），否则
    // 快速巡航到终点狗冲过目标后目标方向反向、大转向、站不稳
    enum SpeedMode
    {
        SpeedMode_Cruise  = 0,
        SpeedMode_Profile = 1
    };

    // 转向律：腿足平台"原地转向"是最大的打滑源（实测里程计单帧跳 1~2m），
    // 所以默认走 PurePursuit —— 不停车、边走边转、连续曲率跟踪。
    // AlignThenGo 保留用于回归对比。
    enum SteeringMode
    {
        Steering_AlignThenGo = 0,
        Steering_PurePursuit = 1
    };

    struct Params
    {
        // 速度策略选择（0=Cruise 匀速硬切，1=Profile 三段式）
        SpeedMode speedMode;
        double headingToleranceRad;   // 对准容差 rad
        double reAlignThresholdRad;   // 超出此误差重新对准 rad
        double kpAlign;               // 转向P增益（输出 rad/s）
        // 转向D增益：用可信的 yawRate 做阻尼，抑制真狗约 38° 的停转惯性过冲
        // 输出 = Kp*err - Kd*yawRate
        double kdAlign;
        // 接近对准容差时的"减速带"：|err| < alignSlowBandRad 时把转向角速度
        // 限制到 alignSlowMaxTurnRate 以内，让惯性收敛在容差里而不是冲过去反向
        double alignSlowBandRad;
        double alignSlowMaxTurnRate;
        double kpHoldYaw;             // 直行中航向保持增益
        double kpDist;                // 距离→期望速度增益 (1/s)（当前未使用，保留）
        double kpVel;                 // 速度闭环P增益（输出 m/s 修正）
        double maxTurnRate;           // 最大转向角速度 rad/s
        double maxLinearSpeed;        // 最大线速度 m/s（终端上限）
        double joyLinearScale;        // joystick=1.0 对应的线速度 m/s
        // 【单位语义】下发给狗端的 SetRemote 线速度轴到底是"归一化摇杆[-1,1]"
        // 还是"物理速度 m/s"。实测摇杆 1.0 → 1.0m/s，两种解释都成立；
        // 若狗端 SDK 的 SetRemote 直接吃 m/s，终端就必须发 m/s、不能 clamp 到 1.0，
        // 否则服务端下发 2.0 会被砍成 1.0（现场"限速2.00 实际1.00"就是这个）。
        bool joyCmdIsMps;             // true=按 m/s 下发（默认），false=归一化摇杆
        // 【归一化换算的分母】狗端 action 协议的 forward 轴是 [-1,1] 归一化摇杆量
        // （MatrixDogClient::sendRemote 末尾 clamp ±1.0），而导航内部 vDes 是 m/s。
        // 两者之间必须有一个"满摇杆对应多少 m/s"的换算，否则 2.0m/s 会原样写成
        // forward=2.0、又被 clamp 回 1.0 —— 所有 1.0~2.0 的指令全部退化成满摇杆
        // （服务端下发 1.5，狗实际跑 1.4，与"下发多少就走多少"直接冲突）。
        // joyCmdIsMps=true 时：fwdJoy = vDes / fullStickMps，再 clamp 到 ±1.0。
        // 取值 = 当前速度档位下"摇杆 1.0"的实测线速度（normal≈1.4、fast≈2.0）。
        double fullStickMps;          // 默认 1.4
        double joyTurnScale;          // joystick=1.0 对应的角速度 rad/s
        bool allowBackward;           // 允许倒退接近
        // MATRiX walk 需 forward≠0 才执行转向，对准阶段的最小前进速度
        double alignCreepSpeed;       // 对准阶段最小前进速度 m/s（默认 0.25）
        // 对准阶段是否走"纯原地转"：转起来之后 forward 归零，只在起转不出来时
        // 打短脉冲补 alignCreepSpeed 破摩擦。
        // 现场反馈（11-26）：对准段一直给 0.25 前进，132° 的转向走出半径 0.35m
        // 的圆弧（位移 0.8m），观感是"边走边转、不是原地转"。
        // 1 = 纯原地（转起来后 fwd=0），0 = 旧行为（恒定 creep 边走边转）
        bool alignPureRotate;         // 默认 true
        // 直行自转抑制：指令几乎没让转（|turnRate|<0.15rad/s）、狗却在转
        // （|yawRate|>8°/s）时按 -k·yawRate 补反舵。0 = 关闭。
        // 现场 16:35：满速 2m/s + gyro_z 63°/s → 半径 1.8m 的大圆弧。
        double spinDampK;             // 默认 0.6
        // 【停转预测提前量 s】原地旋转的 P 项不再直接用"剩余角"，而是用
        // remaining − yawRate×lead 作为预测剩余。位姿反馈有 0.5~1.3s 滞后时，
        // 看到"还差 10°"其实已经又转过 15~40°，只按当前值给舵必然过冲。
        // 默认 0.30；位姿确认是 1Hz 时可调到 0.8。0 = 关闭（退回旧行为）。
        double rotateStopLeadSec;     // 默认 0.30
        // MATRiX/UE 摇杆轴死区：|axis|<0.2 的输入被仿真器直接丢弃
        double minAxisOut;            // 最小有效摇杆量（默认 0.22）
        // 转向轴单独的死区下限：转向指令远比前进灵敏，用 0.22 会把正常的小修正
        // 放成 0.22 的大舵量，表现为"直线上左右摆头、轨迹锯齿轮"。
        double minAxisOutTurn;        // 转向轴最小输出（默认 0.06（≈ 狗端转向死区量级））
        // 原地旋转时的前进量（保持狗端处于 walk 步态）。现场 forward=0 时
        // turn=0.727 连发 20s，狗只转 0.76°；同参数带微小前进量才真转。
        double rotateCreepFwd;
        // 旋转容差上限 deg：服务端常下发 20°，导致差 17° 就报"到位"。
        double rotateToleranceMaxDeg;
        // 原地旋转的"起转舵量下限"（转向轴归一化量，0=关闭）。
        // 现场 2026-11-25 13:40：剩余 8.4°、turnJoy 只有 0.06 连发数秒，rawYaw 只挪 5°——
        // 腿足静止摩擦大，小舵量原地根本不动。剩余角还大、狗又没转起来时，
        // 把舵量抬到这个值先让它动；yawRate 起来后自动让位给 P+D 收尾。
        double rotateKickJoy;         // 默认 0.55
        // 起转补偿的作用带（度）：剩余角大于它才抬舵量（默认 4°，即容差外沿）
        double rotateKickBandDeg;     // 默认 4.0
        // 旋转专用"转向量→摇杆"换算系数（只作用于原地旋转，不影响 PP 直行）。
        // 服务端 RotateCmd 常下发 maxTurnRate=0.8，用全局 joyTurnScale(1.1) 换算后
        // turnJoy 只有 0.727 —— 比遥控器 q/e 满舵(1.0) 小 27%，现场表现就是
        // "原地不动、只有狗头在扭"。这里单独给旋转一个 0.80，让 0.8rad/s 打成 1.0 满舵。
        double rotateTurnScale;       // 默认 0.80
        // 旋转"已经转起来"之后的维持前进量：起转用 rotateCreepFwd(0.25) 保证进
        // walk 步态，陀螺角速度起来后收到这个值 —— 仍留在 walk 但少走，
        // 现场抱怨的"边走边转"就是 creep 一直 0.25 造成的（转 90° 走 0.66m）。
        double rotateCreepHoldFwd;    // 默认 0.12
        // 起步转正判据（deg）：任务起步时朝向偏差超过这个角度就先原地转正。
        // 用 headingToleranceRad（默认 20°）太宽，边还是会斜 20°，所以单独收紧到 8°。
        double alignStartToleranceDeg;
        // 起步转正超时 ms：超过就直接放行，避免打滑把任务卡死在对准阶段。
        qint64 alignStartTimeoutMs;
        // 启动静默期 ms：终端启动后这段时间内收到的任务一律丢弃。
        // 用途：UIEDC 以 MQTT retained 消息发任务，订阅即收到上一次会话的残留任务，
        // 现场表现是"程序一启动狗自己就走了"。0 = 关闭该保护。
        qint64 startupIgnoreMs;
        // 收油段（两种模式都强制启用）
        double stopArriveRadiusMul;   // 到达半径多少倍内开始 vDes 线性衰减（默认 6.0）
        double minCreepSpeed;         // 收油段衰减到的最小速度 m/s（默认 0.25）
        double stopBodyVxDeadzone;    // 判定"狗已静止"的机体系前向速度阈值 m/s
        double holdYawOutDeadzoneRad; // 航向保持输出死区：航向误差小于此值直接输出 0
        double arriveRadiusDefault;   // 服务器未下发 arriveRadius 时的默认到达半径 m
        // 服务端下发 arriveRadius 的上限钳位（0 = 不钳）。
        // 现场 UIEDC 每段都下发 1.00m，把终端默认的 0.4 直接盖掉 —— 于是每次都
        // 停在离末点将近 1 米处。钳到 0.5 以内，服务端要精细可以给 0.4~0.5。
        double arriveRadiusMax;
        // 软到达半径倍数：dist <= mul × arriveRadius 时先发一次 MR_ARRIVED
        // feedback 但继续走，给服务器留出无缝下发下一个航点的时间窗；
        // 真走到 arriveRadius 则硬到达停车。mul <= 1 表示关闭软到达。
        double softArriveRadiusMul;
        // 【到点前瞻】按"接近速度 × 该秒数"提前判到点。
        // 的原因：位姿来自 1~1.5s 前的差分（实测最大帧间隔 1558ms），直接
        // 按 dist 判"进 0.5m 圆"，终端以为还差 0.5m 时狗已经又走了 0.5~0.8m，
        // 现场就是"每次任务都超过终点"。速度越快越早停，速度降下来前瞻量
        // 自然收缩，不会造成欠冲。0 = 关闭（退回旧行为）。
        double arriveLeadSec;

        // Profile 模式专用（Cruise 模式忽略）
        double maxAccel;              // 最大加速度 m/s²（默认 1.0，起步 2m/s 需 2s）
        double maxDecel;              // 最大减速度 m/s²（默认 2.0，收油比加速快）

        // ---- Pure Pursuit 转向律 ----
        SteeringMode steeringMode;    // 0=AlignThenGo(旧) 1=PurePursuit(默认)
        double ppLookaheadMin;        // 前视距离下限 m（必须 > 到达半径，否则曲率病态）
        double ppLookaheadMax;        // 前视距离上限 m
        double ppYawDamp;             // 转向阻尼（乘 yawRate），抑制左右摆头极限环
        // PP 专用转向角速度上限（rad/s）。与 maxTurnRate 分开管理：
        // maxTurnRate 供"原地对准/原地旋转"用（需要大转向、否则转正慢到卡任务），
        // PP 在直线段只需要小修正。现场（2026-11-25 15:53）直线段取 0.8rad/s 时，
        // 狗端把这个舵量兑现成 ±60°/s、每秒翻转一次，轨迹画成蛇形——限速降到
        // 0.35rad/s 后舵量只有 0.32，狗体跟不上指令，摆幅直接掉一半以上。
        double ppTurnRateMax;         // 默认 0.35
        // PathLegMode 直行段航向 PD 限速（rad/s）。与 ppTurnRateMax 解耦：
        //   Pure Pursuit 直线段要边走边跟曲率，ppTurnRateMax 可以给到 0.90 来压
        //   狗自转；但 PathLegMode 直行段段方向是固定的，航向保持只需要纠偏——
        //   太高的上限（>0.4 rad/s）配合 kpHoldYaw 会把小偏差放大成大舵量。
        //   默认 0.35 rad/s (20°/s)，30° 误差才给 0.21 rad/s → turnJoy=0.14。
        double legYawHoldMaxTurnRate; // 默认 0.35
        // 转向指令每帧最大增量（0=关闭）。20Hz 下 0.10 ≈ 2.0/s，0.5 秒到满舵。
        // 现场极限环的"另一半"来自指令阶跃：误差反号时转向轴瞬间从 +0.73 跳到
        // -0.73，腿足惯性跟不上，于是又过冲回去。限斜率后每拍只动一点，环自然收敛。
        double joyTurnRateLimit;      // 默认 0.10
        // 航向一阶低通时间常数 s（0 = 关闭）。现场 IMU 稳定航向后一秒内仍在
        // -31→-68 之间摆 37°，纯追踪每拍按错的朝向算 α，转向量左右翻 → 轨迹锯齿。
        double yawLpfTau;
        double ppLookaheadK;          // 前视距离 = K * 巡航速度（秒）

        // ---- 横向偏差项（Stanley）----
        // Pure Pursuit 只纠"朝向"，不纠"站在路径左边 0.5m 却航向正对路径"这种
        // 平行偏移：这种情况曲率律算出的 α 可能是 0，狗会一直平行偏下去。
        // 现场地图上"整条路径整体平移"的一半就是它（另一半是参考朝向错/串源）。
        // Stanley 项：turnRate += -k * atan2(横距, v)，横距左侧为正。
        // 加这一项后才真正"贴着航线走"，而不是"朝着航点走"。
        double kCte;                  // 横向误差增益，默认 0.35（0=关闭）
        double cteMaxM;               // 横距钳制，默认 1.0m（防止大偏差时猛打舵）

        // ---- 原地空转脱困 ----
        // 曲率律假设狗按指令速度前进；狗一旦原地打滑（真实 bodyVx≈0 而
        // turnRate 很大），方位角不变、指令不变，就会一直原地画圈。
        // 判据：|turnRate|>=ppStuckTurnMin 且 期望前进速度>=ppStuckFwdMin 且
        //       |bodyVx|<=ppStuckVxMax，持续 ppStuckSec 秒即判定空转，
        //       改走"前进有效值归零 + 方向饱和转向"的对准段，直到朝向误差
        //       回到 ppStuckExitDeg 以内再交还 Pure Pursuit。
        double ppStuckSec;            // 判定空转所需持续秒数（<=0 关闭）
        double ppStuckTurnMin;        // 触发空转的转向角速率门限 rad/s
        double ppStuckFwdMin;         // 触发空转的期望前进速度门限 m/s
        double ppStuckVxMax;          // 触发空转的实际前向速度上限 m/s
        double ppStuckExitDeg;        // 退出对准段的朝向误差（度）

        // ---- 速度闭环：摇杆归一化值 → 实际 m/s 的自适应增益 ----
        // SetRemote 传的是归一化量，"1.0 摇杆 = 多少 m/s"随地面材质、
        // 电量、速度档位漂移。开启后用实测 bodyVx 反算真实增益并慢速跟随，
        // 替代固定的 joyLinearScale，避免水泥地冲过头 / 地毯上跑不动。
        bool joyGainAdaptEnable;
        double joyGainMin;            // 自适应下限 m/s per joy
        double joyGainMax;            // 自适应上限 m/s per joy
        double joyGainTau;            // 一阶低通系数（越小越稳、越大越快）

        // 诊断日志：5Hz 打印 [NvDbg] 行（默认关闭，排查航向/坐标一致性时打开）
        bool debugLog;

        // ---- 整段路径（MovePathCmd）专用 ----
        // 中间航点的过点判据：到点距离小于它即视为已过点、直接切下一个点
        double pathPassRadius;        // m（默认 0.30；服务端 cmd.passRadius>0 时以服务端为准）
        // 换点时两段路径夹角超过此值才停一次转正，否则边走边切
        // 默认 120°：矩形直角(90°)不停车，只有接近掉头才停
        double pathTurnStopRad;       // rad（默认 45°）

        // ---- 分段直线模式（整段路径专用，2026-12-01）----
        // 【为什么要有这一套】差分是"延迟 1~2s 的真值"，而 Pure Pursuit 的前提是
        // "位姿=实时真值"。位姿每 0.26s 才刷新一次、还带 1~2m 结算跳变时，PP 会把
        // 数据跳变当成真实运动去追，方向/距离/速度三样同时错（现场 task2 绕首个
        // 航点转 40s）。分段直线把三个闭环拆开，各用各自的传感器：
        //   航向 → 陀螺（零延迟）；速度 → 开环直给下发值；横距 → 差分慢修正。
        // true = 分段直线（默认）；false = 旧 Pure Pursuit（回退用）。
        bool   pathLegMode;
        double legAlignTolRad;        // 段首原地对准容差（默认 3°，对应指标 ±3°）
        double legCteGain;            // 横距→航向修正增益 rad/m（默认 0.5）
        double legCteMaxRad;          // 横距修正角上限（默认 15°）
        double legNearSlowM;          // 距当前航点多远开始收油（默认 2.0m）
        double legNearSpeedMps;       // 收油后的速度（默认 0.5m/s）
        // ---- 走—停—校（2026-12-01）----
        // 差分只有停稳时才是准的（AnchorMode=rest：停稳 1.2s 取 12 帧中值）。
        // 与其在运动中追一个延迟 1~2s 的值，不如每走 legChunkM 停一次，
        // 用停稳后的真值位姿把方向/横距/剩余距离重新算一遍，误差不跨段累积。
        // legChunkM=0 关闭（恢复连续行走）。
        double legChunkM;             // 每段行进距离（默认 4.0m）
        qint64 legSettleMs;           // 停车校核等待（默认 1800ms，覆盖 1.2s 停稳窗）

        // ---- 轨迹方向闭环 + 安装偏差角自学习（2026-12-02）----
        // 根因：差分 yaw（天线相位中心朝向）≠ 狗体实际前进方向（安装偏差+四肢倾斜+步态侧滑）。
        // 只对准差分 yaw 再开环直行，狗走的是"段方向 + 固定偏差角"，所以一直绕圈。
        // 正解：控制"差分轨迹的位移方向"跟踪段方向，而不是控制 yaw。
        //   延迟对方向量几乎无影响（直线段 τ 秒前走向 = 现在走向），固定偏差角靠停稳自学习。
        double legTrackKp;            // 走向闭环增益（默认 0.3，小增益不怕延迟）
        double legTrackMaxTurnRate;   // 走向闭环角速度上限 rad/s（默认 0.17 ≈ 10°/s）
        double legTrackDeadzoneRad;   // 走向偏差死区（默认 8°）
        double legTrackMinStepM;      // 启用走向闭环的最小累计位移（默认 0.3m，起步不算）
        double legTrackBiasAlpha;     // 安装偏差角学习率（默认 0.4）
        double legTrackBiasMaxRad;    // 安装偏差角上限（默认 60°）
        // 偏差角初值（rad）。现场跑一次、从 "[Leg] 偏差角学习" 收敛值抄进 ini，
        // 下次启动就带着补偿起跑，避免"第一段一定歪"的已知代价。
        double headingBiasInitRad;    // 默认 0

        // ---- 摇杆输出限幅 / 单一控制（默认关闭，多轴并行）----
        // 单轴输出上限：1.00 = 不限幅；小于 1.0 才启用（如 0.70 回到旧口径）
        double joyMaxOut;             // 默认 0.75（单轴输出上限，<0.999 才启用限幅）
        // 单一控制：true 时转向量越大、前进量压得越低；默认 false（多轴并行）
        bool   joySingleControl;      // 默认 false

        Params()
            : speedMode(SpeedMode_Cruise)
            , headingToleranceRad(20.0 * 3.14159265358979323846 / 180.0)
            , reAlignThresholdRad(30.0 * 3.14159265358979323846 / 180.0)
            , kpAlign(1.5)
            , kdAlign(0.4)
            , alignSlowBandRad(25.0 * 3.14159265358979323846 / 180.0)
            , alignSlowMaxTurnRate(0.4)
            , kpHoldYaw(1.0)
            , kpDist(0.6)
            , kpVel(0.2)
            , maxTurnRate(1.2)
            , maxLinearSpeed(0.8)
            , joyLinearScale(1.0)
            , joyCmdIsMps(true)
            , fullStickMps(1.4)
            , joyTurnScale(1.5)
            , allowBackward(true)
            , alignCreepSpeed(0.25)
            , alignPureRotate(true)
            , spinDampK(0.6)
            , rotateStopLeadSec(0.30)
            , minAxisOut(0.22)
                    , minAxisOutTurn(0.06)
            , rotateCreepFwd(0.25)
            , rotateToleranceMaxDeg(5.0)
            , rotateKickJoy(0.55)
            , rotateKickBandDeg(4.0)
            , rotateTurnScale(0.80)
            , rotateCreepHoldFwd(0.22)
            , alignStartToleranceDeg(8.0)
            , alignStartTimeoutMs(6000)
        , startupIgnoreMs(5000)
            , stopArriveRadiusMul(1.5)
            , minCreepSpeed(0.25)
            , stopBodyVxDeadzone(0.05)
            , holdYawOutDeadzoneRad(5.0 * 3.14159265358979323846 / 180.0)
            , arriveRadiusDefault(0.40)
            , arriveRadiusMax(0.50)
            , softArriveRadiusMul(0.25)
        , arriveLeadSec(1.0)
            , maxAccel(1.0)
            , maxDecel(2.0)
            , steeringMode(Steering_PurePursuit)
            , ppLookaheadMin(1.5)
            , ppLookaheadMax(2.4)
            , ppYawDamp(0.0)
            , ppTurnRateMax(0.35)
            , legYawHoldMaxTurnRate(0.35)
            , joyTurnRateLimit(0.10)
            , yawLpfTau(0.20)
            , ppLookaheadK(0.70)
            , kCte(0.35)
            , cteMaxM(1.0)
            , ppStuckSec(4.0)
            , ppStuckTurnMin(0.30)
            , ppStuckFwdMin(0.25)
            , ppStuckVxMax(0.08)
            , ppStuckExitDeg(25.0)
            , joyGainAdaptEnable(true)
            , joyGainMin(0.3)
            , joyGainMax(3.0)
            , joyGainTau(0.05)
            , debugLog(false)
            , pathPassRadius(0.30)
            , pathTurnStopRad(45.0 * 3.14159265358979323846 / 180.0)
            , pathLegMode(true)
            , legAlignTolRad(3.0 * 3.14159265358979323846 / 180.0)
            , legCteGain(0.5)
            , legCteMaxRad(15.0 * 3.14159265358979323846 / 180.0)
            , legNearSlowM(2.0)
            , legNearSpeedMps(0.5)
            , legChunkM(3.0)
            , legSettleMs(2800)
            , legTrackKp(0.3)
            , legTrackMaxTurnRate(0.17)
            , legTrackDeadzoneRad(8.0 * 3.14159265358979323846 / 180.0)
            , legTrackMinStepM(0.3)
            , legTrackBiasAlpha(0.4)
            , legTrackBiasMaxRad(60.0 * 3.14159265358979323846 / 180.0)
            , headingBiasInitRad(0.0)
            , joyMaxOut(0.75)
            , joySingleControl(false) {}
    };

    explicit Navigator(QObject *parent = nullptr);

    // 偏差角初值只在"还没学到任何样本"时生效：一旦本进程学过，
    // 以现场学到的值为准，不被重复 setParams 覆盖。
    void setParams(const Params &p)
    {
        _params = p;
        if (_headingBiasSamples == 0)
            _headingBias = p.headingBiasInitRad;
    }
    const Params &params() const { return _params; }

    // 启动导航任务（目标为狗局部坐标）
    void start(quint32 taskId, double localX, double localY,
               double maxSpeed, double arriveRadius, qint64 timeoutMs);
    // 启动整段路径任务（航点为狗局部坐标）：终端自己逐点推进，
    // 中间点过点不停车，末点用 arriveRadius 判到达。
    void startPath(quint32 taskId, const QVector<QPointF> &localPoints,
                   double maxSpeed, double arriveRadius, double passRadius,
                   qint64 timeoutMs);
    // 启动原地旋转：absolute=false 时 angleRad 为相对增量（正左负右），
    // absolute=true 时 angleRad 为狗局部坐标系的目标 yaw。
    void startRotate(quint32 taskId, double currentYaw, double angleRad, bool absolute,
                     double maxTurnRate, double toleranceRad, qint64 timeoutMs);
    void cancel();  // 取消当前任务（发 MR_FAILED + stopRequested，硬停车）
    bool isActive() const { return _phase != Phase_Idle; }
    bool isRotationActive() const { return _phase == Phase_Rotate; }
    // 软到达：已发过一次 MR_ARRIVED，仍在前进等下一个任务。
    // 抢占这种任务时不再补发 MR_CANCELLED，避免同一任务出现两次结束事件。
    bool isSoftArrived() const { return _phase == Phase_SoftArrived; }
    // 是否处在"原地对准/原地旋转"阶段：此时狗基本不前进，位置误差不累积，
    // 差分短暂断流不必停车（否则一次对准会被切碎成"转一下就停"）。
    bool isAligning() const { return _phase == Phase_Align || _phase == Phase_Rotate; }
    bool isMovePhase() const { return _phase == Phase_Move || _phase == Phase_Settle; }
    // 停稳校核阶段：extBias 可以在这里安全校准（狗静止，差分是真值）
    bool isSettlePhase() const { return _phase == Phase_Settle; }
    quint32 taskId() const { return _taskId; }
    // 到当前航段终点的剩余距离（每拍 update 刷新）。StopCmd 决策要用它：
    // 服务端判到达的口径比终端宽（实测它在剩 0.6~0.9m 就发 stop），
    // 直接照 stop 执行会让狗在终点前 0.5m 处被硬停。
    double remainingDist() const { return _remainingDist; }
    // 同目标续接时把任务号换到最新一版：目标与阶段都不动（不重启对准），
    // 但到达/结束时上报的必须是新 taskId，否则新任务永远没有结束事件，
    // 服务端 anyTaskPending 会一直判"在忙"。
    void setTaskId(quint32 id) { _taskId = id; }
    // 当前任务的局部坐标目标（到点复核要用它反算地图残差）
    double targetLocalX() const { return _targetX; }
    double targetLocalY() const { return _targetY; }

    // 整段路径的终点（局部坐标）；非路径任务时返回当前目标
    double pathFinalLocalX() const { return _path.isEmpty() ? _targetX : _path.last().x(); }
    double pathFinalLocalY() const { return _path.isEmpty() ? _targetY : _path.last().y(); }
    bool pathMode() const { return _pathMode; }
    QVector<QPointF> getPath();

public slots:
    // 由主控制器按狗状态更新周期调用（局部坐标）
    // localYaw 直接采用原始 imu.rpy[2]；yawRate 仅作转向闭环阻尼项。
    // odomSpeed：过去 1 秒的里程计位移量（m/s），用于到点前瞻。
    //   localX/localY 来自差分，滞后 1~1.5s；而里程计是当下真值，用它量出
    //   "这段时间实际走了多远"，比用 dist 帧间差估速度可靠得多。
    //   传 0 表示没有里程计，退回 dist 差分估计。
    void update(double localX, double localY, double localYaw,
                double bodyVx, double yawRate, double odomSpeed = 0.0);

signals:
    // 遥控量输出（joystick 归一化值）
    void remoteCommand(double forwardJoy, double turnJoy);
    // 请求停车（零速遥控）
    void stopRequested();
    // 任务结束（含到达/超时；取消与失败由外部处理）
    void finished(quint32 taskId, DogProtocol::MoveResult result,
                  double remainingDist, const QString &message);

private:
    enum Phase
    {
        Phase_Idle,
        Phase_Rotate,       // 原地旋转到相对/绝对航向
        Phase_Align,        // 转向对准
        Phase_Move,         // 直行巡航
        Phase_Settle,       // 分段直线：走到 chunk 边界后停车，等差分停稳校核位姿
        Phase_SoftArrived   // 已发 MR_ARRIVED feedback，继续前进等下一个任务抢占
                            // （等待新任务抢占 start() 把 phase 重置）
    };

    double clamp(double v, double lo, double hi) const;
    double applyAxisDeadzone(double v) const;
    double applyAxisDeadzoneTurn(double v) const;
    // 原地旋转闭环：只根据原始 yaw 计算任务误差，不修改测量值。
    void updateRotation(double localYaw, double yawRate, qint64 now);
    // Pure Pursuit：由目标向量直接算出连续 (速度, 角速度) 指令。
    // ω = 2·v·sin(α)/Ld，并用可达曲率 ωmax 反解线速度上限，
    // 保证"转不过来时先减速"而不是满速画大圈。
    void computePurePursuit(double dx, double dy, double yaw,
                            double dist, double bodyVx, double &vDesRaw, double &turnRate,
                            double yawRate);
    // 收油衰减：进入 stopArriveRadiusMul × arriveRadius 后线性降速，
    // 保留符号（倒车时也是往 0 收），并保证不低于 minCreepSpeed。
    void applyArriveDecay(double &vDes, double dist) const;
    // 统一的速度平滑出口：两种速度模式走这里做最终 vDes 处理
    // Cruise 模式：直接返回 vDesRaw（硬切，不加减速约束）
    // Profile 模式：用 maxAccel/maxDecel * dt 限制每帧变化量
    double smoothVDes(double vDesRaw, qint64 now);
    // 硬到达：Phase_Idle + emit stopRequested + emit finished（触发停车链路）
    void finishHard(DogProtocol::MoveResult result, const QString &message);
    // 软到达：保持 Phase_SoftArrived、继续前进、只 emit finished（仅发 feedback）
    void finishSoft(DogProtocol::MoveResult result, const QString &message);

    Params _params;
    Phase _phase;
    quint32 _taskId;
    double _targetX;
    double _targetY;
    double _maxSpeed;
    double _arriveRadius;
    qint64 _timeoutMs;
    qint64 _startMs;
    double _remainingDist;

    // ---- 到点前瞻用的接近速度（由 dist 的帧间变化率估计，20Hz 平滑）----
    // 不用 bodyVx：状态包 1Hz + 300ms 时效后大部分时间是 0，前瞻会失效。
    // 位姿本身是连续推进的（DrPose 每拍增量），所以 dist 的变化率可用。
    double _closeV = 0.0;          // m/s，靠近为正（dist 帧间差估出的接近速度）
    double _leadSpeed = 0.0;       // m/s，本拍用于前瞻的速度源（优先 odomSpeed）
    // 横向偏差（Stanley 项入参）：当前位置到「上一航点→当前目标」这段的有符号
    // 垂距，路径左侧为正。每拍在 update 里刷新，computePurePursuit 直接读。
    double _cteM = 0.0;
    bool   _cteValid = false;
    qint64 _alignKickMs = 0;       // 对准段"起转脉冲"计时（纯原地转模式下用）
    // 对准段"完全不动"计时：既没转也没走超过 1.5s 就把脉冲 creep 改成持续 creep，
    // 否则腿足静摩擦破不开，对准必然超时（现场整段 30s 零位移）
    qint64 _alignNoMoveMs = 0;
    // 满舵无响应检测（只告警，不自动改动作）：舵量饱和但狗体不转持续多久
    qint64 _alignStallMs = 0;
    qint64 _alignStallLogMs = 0;
    double _prevDistRaw = 0.0;
    qint64 _prevDistMs = 0;
    bool   _prevDistValid = false;

    // ---- 整段路径模式 ----
    // _pathMode=false 时行为与原来的点对点导航完全一致。
    QVector<QPointF> _path;      // 整条路径（局部坐标）
    int _pathIdx = 0;            // 当前正在前往的航点下标
    bool _pathMode = false;
    double _passRadius = 0.30;   // 中间航点过点判据
    // 换点大转角后的强制对准窗口：置位期间用 creep 速度原地转正，
    // 航向误差回到 headingToleranceRad 内（或超过 8s）即释放，交还常规控制。
    bool _pathTurnAlign = false;
    qint64 _pathTurnAlignMs = 0;
    // 起步/换点原地对准的诊断日志去重标记（只在状态切换时打一行，不刷屏）
    bool _alignStartLogged = false;
    bool _alignDoneLogged = false;
    // 原地对准期间：前进量只有 rotateCreepFwd，前进轴死区不能抬到 0.22
    bool _alignCreepActive = false;
    // 路径任务刚建立时，上游给的 path[0] 常常是"狗已经走过的点"（服务端整条
    // 下发、狗又领先于推演位），不裁掉会先倒着走一段。首帧收到真实局部位姿后
    // 立刻裁掉已越过的前导点，只保留前方航点。
    bool _pathTrimPending = false;
    // 路径剩余里程（当前点 + 后续各段），用于 feedback 与时序判断
    double pathRemainingDist(double localX, double localY) const;
    // 若当前航点已“过点”（距离够近或已越过），前移下标；
    // 返回是否发生了切换（供日志与阶段重置使用）
    bool advancePath(double localX, double localY, double localYaw, bool &turned);

    // ---- 分段直线模式（PathLegMode=1）----
    // 进入新的一段：用"当时的位姿→目标点"把段方向锁一次，之后不再用位置算方向
    // （位置是延迟真值，段内反复用它算方向就是 Pure Pursuit 的错误来源）。
    void beginLeg(double localX, double localY, double yaw);
    // 段内控制：对准（陀螺 P+D）→ 直行（开环速度 + 横距慢修正）
    void updateLeg(double localX, double localY, double yaw, double yawRate,
                   double dist, double &vDes, double &turnRate, qint64 now);
    double _legHeading = 0.0;      // 本段方向（局部系，进入段时锁定）
    double _legStartX = 0.0;       // 本段起点（局部系，进入段时的位姿）
    double _legStartY = 0.0;
    bool   _legInit = false;       // 段方向是否已锁定（换点/首帧后置假）
    bool   _legNeedAlign = false;  // 本段还没对准
    qint64 _legAlignMs = 0;        // 对准开始时刻（日志用）
    bool   _legAlignLogged = false;
    qint64 _legDbgMs = 0;          // 段内诊断日志限流（5Hz）
    // ---- 对准段抗抖（2026-12-01）----
    // 现场：对准时航向估计单拍跳 35°（1s 跳 110°），turnJoy 从 +1 翻 -1 再翻回，
    // 狗原地来回摆 12s 转不过去。以下四项专门治这个：
    double _legCtlYaw = 0.0;       // 限速后的反馈航向（单拍最多 12°）
    bool   _legCtlYawValid = false;
    double _legYawRateEst = 0.0;   // 逐拍航向差分（新鲜），替代 1Hz 的 yawRate 做阻尼
    qint64 _legYawPrevMs = 0;
    int    _legAlignSign = 0;      // 对准方向锁：+1 / -1，反号需持续且够大才换向
    int    _legSignHoldN = 0;      // 反号持续拍数
    // ---- 走—停—校 ----
    double _legDistAccum = 0.0;    // 本 chunk 已走距离（只累计合理步长，跳变不计）
    double _legPrevX = 0.0;
    double _legPrevY = 0.0;
    bool   _legPrevValid = false;
    qint64 _legSettleStartMs = 0;  // 停车校核开始时刻（0=未在校核）
    int    _legSettleCount = 0;    // 本段已校核次数（日志用）
    double _legSettleX0 = 0.0;     // 停车时的位姿，用于统计"校核清掉了多少误差"
    double _legSettleY0 = 0.0;

    // ---- 安装偏差角自学习（2026-12-02）----
    // 差分 yaw（天线相位中心）≠ 狗体实际前进方向，存在固定偏差角。
    // 每次停稳校核时用"段方向 vs 停稳差分算出的实际走向"更新这个偏差角，
    // 下一段对准时直接补偿，几段后收敛，开环就能走直。
    double _headingBias = 0.0;        // 学习到的固定偏差角（rad，局部系）
    int    _headingBiasSamples = 0;   // 学习样本计数
    // ---- 走向估计（从差分位置历史算 atan2 位移方向）----
    // 延迟对方向量几乎无影响（直线段 τ 秒前走向 = 现在走向）。
    double _legTrackStartX = 0.0;     // 本 chunk 走向估计起点（进入 chunk 时的位置）
    double _legTrackStartY = 0.0;
    bool   _legTrackStartValid = false;
    double _legTrackHeading = 0.0;    // 最近一次估计出的实际走向（rad）
    bool   _legTrackHeadingValid = false;
    double _legChunkWalked = 0.0;     // 本 chunk 内累计位移（启用闭环的最小位移判据）

    // 原地旋转任务状态：相对模式累计原始 yaw 的帧间最短差，支持跨 ±π 和多圈旋转。
    bool _rotateAbsolute = false;
    double _rotateTargetYaw = 0.0;
    double _rotateDelta = 0.0;
    double _rotateAccum = 0.0;
    double _rotatePrevRawYaw = 0.0;
    // 旋转日志用的上一帧 rawYaw（只为"指令方向 vs 实际转向"自检，不参与控制）
    double _rotDbgPrevYaw = 0.0;
    // 旋转期航向跳变抑制：差分航向单帧会跳 20~48°（物理不可能），
    // 这一帧不采用其绝对值，改用上一帧可信值 + 陀螺增量预测。只作用于旋转。
    double _rotSmoothYaw = 0.0;
    bool   _rotSmoothValid = false;
    qint64 _rotLastMs = 0;
    // 绝对旋转方向锁：±180° 附近 radStd(target-yaw) 会翻符号，
    // 锁定初始转向方向并把剩余角连续展开，转到 |剩余|<90° 后解除。
    int    _rotDirLock = 0;
    double _rotateMaxTurnRate = 0.0;
    double _rotateTolerance = 0.0;

    // 防跑飞：起始距离 + 持续计时（方向判反时无此保护会满速跑出几十米）
    double _startDist = 0.0;
    qint64 _escapeSinceMs = 0;
    bool _softArrivedReported = false;  // 防止软到达后穿出/再穿入重复发 feedback

    // Profile 模式专用：加速度/减速度限制状态
    double _vDesPrev = 0.0;
    qint64 _lastUpdateMs = 0;

    // 摇杆增益自适应状态：_joyGain = 归一化 1.0 摇杆实际对应的 m/s
    double _joyGain = 1.0;
    bool _joyGainInit = false;   // 首次启动时用 JoyLinearScale 作初值
    double _lastFwdJoy = 0.0;  // 上一帧实际下发的归一化前进量（用于反算）
    qint64 _satWarnMs = 0;     // 速度饱和告警限流（ms）
    // 转向指令斜率限制状态：上一帧下发的转向量。用于抑制指令阶跃导致的极限环。
    double _lastTurnJoy = 0.0;
    bool _lastTurnJoyValid = false;

    // 诊断日志限流（5Hz）：定位"目标在前方却转向"时打印坐标/航向基准
    qint64 _dbgLastMs = 0;
    // 大角度掉头方向锁：±1=锁定的转向方向，0=未锁定。
    // yawErr 在 ±π 处翻符号会让 P 控制来回反向，锁定后误差连续展开
    int _turnDirLock = 0;

    // 实测地速（局部位置历史，约 0.4s 窗口）：曲率律必须用"实际在走的速度"，
    // 不能用下发速度 —— 下发 2.0 实际只走 0.6 时，每米转角被放大 3.3 倍，
    // 狗会以 v/ω 半径打圈（日志 17:26/17:28 段的实际表现）。
    double _vMeasMps = 0.0;
    double _vSampleX = 0.0;
    double _vSampleY = 0.0;
    qint64 _vSampleMs = 0;
    bool   _vSampleValid = false;

    // 直行/对准阶段的航向跳变抑制（与旋转同一口径：不丢帧，
    // 单帧跳变超过物理可能时改用上一帧可信 yaw + 陀螺增量预测）
    double _navYawSmooth = 0.0;
    bool   _navYawValid = false;
    qint64 _navYawLastMs = 0;

    // 上一帧局部位置：用于"两点连线是否穿过到达圆"的过点判定。
    // 差分位置单帧可跳 1m 以上，只查当前点径向距离会漏掉整个到达圆。
    double _prevX = 0.0;
    double _prevY = 0.0;
    bool   _prevPosValid = false;

    // 原地空转脱困：空转计时 + 是否处于"强制对准"段 + 已打印过提示
    qint64 _stuckSinceMs = 0;
    qint64 _stuckAlignSinceMs = 0;
    bool   _stuckAlign = false;
};

#endif  // NAVIGATOR_H
