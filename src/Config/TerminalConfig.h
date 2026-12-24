#ifndef TERMINAL_CONFIG_H
#define TERMINAL_CONFIG_H

#include <QString>
#include <QStringList>
#include "Control/Navigator.h"
#include "Convert/MapTransform.h"

// ============================================================
// 终端配置：从 INI 文件加载（QSettings）
// 每个终端一份配置（terminalId 不同、狗 IP 不同），
// 支持多终端部署：一份程序 + 多份 INI。
// ============================================================
struct TerminalConfig
{
    // ---- 终端标识 ----
    quint32 terminalId;          // 终端ID（唯一，路由键用）
    // 取得 SDK 控制权后自动下发的速度档位：0=慢速 1=中速 2=快速
    // 遥控器有三档而 SDK 默认停在慢速档，摇杆满量程只有 ~1.2m/s，
    // 服务端下发 2.0 也追不上去。默认 fast。
    int     dogSpeedLevel;       // [Dog] SpeedLevel=slow|normal|fast

    // ---- 日志（文件始终按 LogLevel 记录；控制台由 LogConsole 单独控制）----
    // Level：debug|info|warn|error|off，低于该级别的日志不写文件（默认 debug=全写）
    // Console：debug|info|warn|error|off，低于该级别的日志不打印到终端（默认 warn，
    //          即终端只看告警/错误，1Hz 状态行与每帧差分行只留在 .log 里）
    QString logFile;             // 落盘路径，相对路径按应用目录解析；空=只输出控制台
    int     logMaxMb;            // 单个文件上限 MB（0=不滚动，默认 20）
    int     logKeep;             // 滚动保留份数（默认 3，即 .1/.2/.3）
    QString logLevel;
    QString logConsole;

    // ---- RabbitMQ 北向 ----
    QString mqHost;              // 服务器地址
    quint16 mqPort;              // 默认 5672
    QString mqVhost;
    QString mqUser;
    QString mqPassword;
    QString mqExchange;          // Topic 交换机名
    int mqRetryMs;               // 断线重试周期

    // ---- 状态上报 ----
    int stateRateHz;             // 状态上报频率（默认10Hz）
    int heartbeatSec;            // 终端心跳周期（秒，默认1）
    int serverLinkTimeoutSec;    // 服务器失联判定（秒，默认5）
    int velocityTimeoutMs;       // 速度直控死手保护（ms，默认500）

    // ---- 机器狗南向 ----
    QString dogDriver;           // udp（默认）/ sdk（仅 Linux 构建）/ matrix（MATRiX 仿真）
    QString dogIp;
    quint16 dogSendPort;         // 控制口：udp/sdk=8081，matrix=7447
    quint16 dogRecvPort;         // 状态口：udp/sdk=8080，matrix=Zenoh 监听口(默认7447)
    QString dogRole;
    // 心跳里声明的角色；空串沿用 dogRole（推荐）。
    // 实测结论：设为 remote 时，20 Hz 心跳与 1 Hz 的 sdk 遥控帧互抢控制权，
    // 狗在 sdk/remote 间反复切模式，表现为"走两步就停"+状态包成片丢失。
    QString dogHeartbeatRole;
    // 启动时申请 SDK 控制权后，重试次数（0=只申请一次，不再周期重复）
    int acquireRetryCount;
    int acquireRetryMs;          // 控制权申请重试周期 ms
    int dogHeartbeatMs;          // 默认50
    int dogTimeoutMs;            // 默认5000
    // 上行降载：控制流（remote）在跑时，周期心跳降到"最小间隔 ms"。
    // 现状 heartbeat 50ms + remote 50ms 两条并行 → 运动时 40pps；
    // 200 → 运动中 remote 20Hz + 心跳 5Hz = 25pps；1000 → 21pps；0 → 关闭（回到 40pps）。
    // 之所以不彻底停发心跳：不知道狗端判离线的心跳超时阈值，留低频保活最稳。
    // 现场若发现"狗端判终端离线/控制权被回收"，先把它调大或设 0 一键回退。
    int dogHeartbeatYieldMs;     // 默认200
    bool autoAcquireControl;     // 连接后自动申请SDK控制权
    int dogAutoRecoverMs;        // 链路自愈周期 ms（0=关闭）：状态包中断后重发申请控制权
    int dogAutoRecoverMax;       // 链路自愈最多尝试次数（0=不限）
    int dogStatePrintHz;         // 本地控制台状态打印频率（0=关闭，默认1）

    // ---- MATRiX 仿真专属（Driver=matrix 时生效）----
    QString matrixZenohEndpoint; // Zenoh 端点：tcp/<ip>:7447（默认 tcp/127.0.0.1:7447）
    QString matrixZenohMode;     // Zenoh 模式：client / router
    QString matrixTopicPrefix;   // 话题前缀（默认 rt）
    QString matrixImuTopic;      // IMU 话题（默认 /imu）
    QString matrixOdomTopic;     // 里程计话题（默认 /odom/mujoco_odom）

    // ---- 地图坐标（局部 ↔ 本地地图）----
    MapTransform::Params mapParams;
    // [Map] RequireReference（默认 true）：地图坐标模式下，参考未建立时拒绝任务。
    // 服务端下发的是地图坐标，而 toLocal 在 isActive()==false 时是"直接返回原值"
    // （MapTransform.cpp L160），等于把地图坐标当局部坐标用：位置差一个原点平移、
    // 绝对旋转的"地图 yaw"被当"局部 yaw"。现场 14:20:43 那次旋转正是踩在这里
    // ——地图参考未建立，服务端 0° 被当成局部 0°，而当时狗实际朝向 −168°，
    // 要转 168°，满舵 20s 只转了 26° 后原地打滑停住，控制器还在按自漂的航向
    // 算 remaining，永远收敛不了。
    // 置 false 可退回"不检查"的老行为（差分坏掉、只想用纯里程计兜底时）。
    bool mapRequireReference = true;

    // [Map] ServerCoord=geo（2026-12-09 起默认）：服务端下发的任务点就是经纬度，
    // x=经度、y=纬度，进终端后用 Rtk/CenterLat/CenterLon 换算成地图米制再给导航。
    // true  ：geo，下行点 = (经度, 纬度)   —— 当前现场口径
    // false ：下行点按米制处理（legacy）。map = 地图米制（x 东 y 南），
    //         local = 狗 odom 局部米制（mapParams.serverLocalCoord=true）。
    // 保留这个开关只为一件事：内置 simulator / 老服务端仍是米制时能一键回退，
    // 回退不需要改代码。
    bool mapServerCoordGeo = true;

    // ---- 位姿质量（yaw 稳定化）----
    bool yawStabilize;          // yaw 零偏在线估计 + 跳变抑制
    double staticLockSec;       // 静止多少秒后冻结 yaw（0=不冻结）
    double yawJumpDeg;          // 单帧 yaw 跳变判定阈值（度）
    double poseMaxGapSec;       // 单帧最大有效时间间隔（s），超过视为断线重锚
    bool   poseDispAssist;      // 位移方向辅助航向校验/重建
    // 差分真值接管航向（2026-11-16 现场口径）：差分坐标/标定后角度均为绝对真值，
    // 运行期不再用位移方向重建航向、不做 raw yaw 重锚、不做可疑裁决。
    // 绝对朝向由差分帧经 YawStabilizer::forceReference() 每帧钉入，
    // 帧间只靠陀螺积分桥接；标定只在开机做一次，运行期不重标定。
    bool   poseExternalYawRef;
    // 差分航向残差"持续性"判据：单帧超门限按野值丢弃，但连续 N 帧同号超限
    // 就不是野值而是陀螺链真漂了，必须按 1.5°/帧慢慢拉回，否则导航航向
    // 与实际差几十度、headingErr 算出来≈0，狗满速自转也没人管（16:35 段）。
    // 0 = 关闭（回到"超门限一律丢弃"的旧行为）。
    int    poseExtRejectPersistN = 6;   // [Pose] ExtRejectPersistN（默认 6 帧 ≈ 1.6s）
    // 【raw yaw 单帧物理上限 · 2026-12-04】差分升到 10Hz 后，raw 航向仍会偶发
    // 单帧跳 50~170°（当晚 8 分钟 10 次，且陀螺同期只转 1~8°、"同号=否"）。
    // 这种帧原来只告警、照旧推进，等于把整条航向链平移 170°，导航立刻满舵乱走
    // （18:07 那跑"跑飞"就是它）。true = 超过物理上限的这一帧丢掉、沿用陀螺推进，
    // 连续 3 帧同号超限则认作真实转向放行。
    bool   poseRawYawHold = true;       // [Pose] RawYawHoldOnJump（默认 true）
    double poseDispMinDist;     // 直线位移窗口长度（m）
    double poseDispMinSpeed;    // 进入窗口的最小速度（m/s）
    double poseDispCorrectDeg;  // 轻度修正门限（度）
    double poseDispReanchorDeg; // 直接重建门限（度）
    // 原始模式：位姿/朝向一律直接用狗体上报值，不锁、不抑制、不补偿。
    // 现场怀疑"补偿逻辑本身带偏"时用它跑一轮对照；断链/遥控接管导致的
    // yaw 台阶会原样进地图（这是预期行为，不是 bug）。
    bool   poseRawOdom;         // [Pose] RawOdom
    // ---- 位置源（抗跳变死推算）----
    // 狗端 odom.position 会整体重置：run9 实测 8 次单帧跳变 0.63~3.12m，
    // 而包间隔只有 8~11ms（物理上最多 9mm）。跳变直接进导航 → Pure Pursuit
    // 的方位角 α 瞬变几十度 → 原地画圈。开启后只积分"合理步长"，
    // 跳变帧整帧丢弃，位姿连续；地图换算仍由 MapTransform 统一做。
    bool   posePosSourceDr;     // [Pose] PosSource=dr（false=odom，原始直通）
    double poseDrJumpK;         // [Pose] DrJumpK：允许步长 = K×|vBody|×dt + 下限
    double poseDrJumpMinM;      // [Pose] DrJumpMinM：允许步长下限 m

    // ---- 导航参数 ----
    Navigator::Params navParams;

    // ---- 控制节拍（与状态包解耦）----
    // 旧实现：导航推进与遥控下发都只挂在"状态包到达"这一事件上，
    // 于是控制刷新率 = 状态包到达率（名义 1 Hz，空洞时 3~4 s 一拍），
    // 狗每拍收到一帧摇杆量后随即失去刷新 → 走走停停。
    // 新增独立控制节拍，按固定周期用最近一次状态推进导航并续发遥控量。
    int navCtrlTickMs;           // 控制节拍周期 ms（默认 50 = 20 Hz）
    int navCtrlStaleStopMs;      // 状态包中断超过该值(ms)则判"降级"：不再用狗端速度量（默认 3000）
    // 降级之后还能盲走多久：现场实测狗端 SDK 状态推流会被 20Hz 遥控流挤掉 3~7s，
    // 而这段时间差分（MQ 通道）一直正常、导航位姿完全可信，停一次就报废整个任务。
    // 所以只要差分还在，就继续走；只有"差分也断流"或"连续这么久没有任何狗包"才停输出。
    int navDogSilenceLostMs;     // 状态包停推的硬失联容差 ms（默认 8000，0=只按差分断流判）

    // ---- 差分(RTK)绝对位姿（服务器约 200ms 下发一次）----
    // 第一阶段只做"接收 → 换算 → 比对 → 打印"，不参与导航与上报，
    // 因此 Enabled=true 时也不改变现有位姿来源；后续阶段再由 Rtk/Mode 决定是否接管。
    bool   rtkEnabled;           // 是否接收差分位姿并做观测（默认 false）
    QString rtkRoutingKey;       // 差分定位 MQ 路由键（默认 la）
    qint32 rtkDiffId;            // 只接受该差分 ID 的帧，0=不校验（多狗共用 la 时必填）

    // ---- 差分数据来源（2026-12-07 新增）----
    // mq     ：老路子。MQ(la) 上直接收已换算好的 x/y/z/yaw（本地平面、x东 y南）
    // serial ：串口读 NMEA($GNGNSH + $KSXT)，用本节的中心点经纬高自己换算成同一口径。
    // 两条路最终都进 RtkPoseTracker，后面融合/导航/上报完全一致。
    QString rtkSource;           // [Rtk] Source=mq|serial（默认 mq）
    double rtkCenterLat;         // [Rtk] CenterLat 地图中心点纬度 度
    double rtkCenterLon;         // [Rtk] CenterLon 地图中心点经度 度
    // 中心点高程。只参与 z=h-h0 的相对高差，绝对值准不准不影响平面与高度差，
    // 但必须与报文用的是同一基准（椭球高/大地高别混）。
    double rtkCenterAlt;         // [Rtk] CenterAlt 中心点高程 m
    QString rtkSerialPort;       // [Rtk] Port 串口设备（建议 udev 固定名，如 /dev/rtk_nmea）
    int    rtkSerialBaud;        // [Rtk] Baud 波特率（默认 115200）
    int    rtkSerialDataBits;    // [Rtk] DataBits 5~8（默认 8）
    int    rtkSerialStopBits;    // [Rtk] StopBits 1|2（默认 1）
    int    rtkSerialParity;      // [Rtk] Parity 0=无 1=奇 2=偶（默认 0）
    int    rtkSerialReopenMs;    // [Rtk] ReopenMs 打不开/断线后的重试周期 ms（默认 2000）
    // KSXT 航向零点口径：接收机惯例是"0=正北、顺时针"，而终端地图系是"0=正东、
    // 顺时针"，两者差 90°。true=按北零点自动转 (90-heading)；false=报文已经是东零点。
    bool   rtkNmeaHeadingNorth;  // [Rtk] NmeaHeadingNorth（默认 true）
    // 串口通道专用的附加安装角（度，顺时针为正）。与 [Rtk] YawOffsetDeg 是两码事：
    // YawOffsetDeg 在 RtkPoseTracker 里对所有来源统一生效，串口通道一般应置 0。
    double rtkNmeaHeadingOffsetDeg; // [Rtk] NmeaHeadingOffsetDeg（默认 0）
    // 串口通道下的 Y 轴极性：1=北正（地图 y 轴指向北，y=+n，默认），-1=南正（y=-n）。
    // 现场口径（2026-12-08 二次确认）：地图是"x 东 / y 北"，NMEA 换算出的 n 要取反，
    // 否则整条轨迹沿 Y 轴镜像，故默认 1。
    int    rtkNmeaYSign;         // [Rtk] NmeaYSign（默认 1）：1 = y 取 +n（南正，与 toMap 一致）；-1 = 取 −n（北正）
    // 串口原始帧日志：0=关，1=只记 $KSXT（10Hz，位置/航向主解），2=$KSXT+$GNSH 都记。
    // 每帧一行 CSV 化的 [NmeaF] 记录（含 UTC 时间、本机收帧时刻、帧间隔 dt、
    // 经纬高、ENU、解状态、卫星数、HDOP、lag），用于离线算频率/精度/延迟。
    int    rtkNmeaLog;           // [Rtk] NmeaLog（默认 1）
    // 原始 NMEA 整句回显周期（秒）：0=只打启动那 3 句，>0 每 N 秒打一条完整原文。
    // [NmeaF] 是 CSV 化的字段视图，看不出"第 11/12 位到底是不是解状态"，
    // 现场核对接收机字段布局时就要看整句（含校验和）。
    int    rtkRawLogSec;         // [Rtk] RawLogSec（默认 10）
    // RTCM 播发通道：UIEDC 从 TCP 拿 RTCM → MQ(本键) → 终端原样写串口 → 接收机差分。
    // 空字符串 = 不订阅（只用 MQ 的 la 直接收坐标，或串口不需要外部 RTCM）。
    QString rtkRtcmKey;          // [Rtk] RtcmKey（默认 rtcm）
    // RTCM 下行字节体检（只读）：逐帧算 CRC24Q，只统计不干预——不改一个字节、
    // 不缓存转发内容、不影响写串口时序。
    // 【2026-12-18 现场】接收机侧报"CRC 过不去"。必须能分清两种完全不同的故障：
    //   体检结果"坏帧>0"        → 坏在我们收到/写出的字节，接收机无责；
    //   体检结果"坏帧=0"        → 我们的字节是好的，问题在写串口之后（第二个写者/
    //                             pty 桥/接线/接收机输入口配置）。
    // 每 200 条打一行：好帧/坏帧/帧外字节/混入的 NMEA 句子数；坏帧另打前 32 字节 hex。
    // 5 帧/秒、每帧百余字节，CRC 开销可忽略。0=关。
    int    rtkRtcmAudit;         // [Rtk] RtcmAudit（默认 1）
    int    rtkStaleMs;           // 超过该值无新帧即判为断流 ms（默认 600）
    // 移动类任务（移动/整段路径/旋转/速度）允许执行的最低"定位解状态"：
    //   KSXT 定位解 0 未定位 / 1 单点 / 2 RTK 浮点 / 3 RTK 固定。
    //   3=只允许固定解（默认，最严格）；2=浮点也放行；0=关闭这项检查。
    // 注意双天线"定向解"与"定位解"是两套：航向可以已固定而位置仍是单点
    // （RTCM 没喂进来时），这里只认定位解。
    int    rtkFixMinState;       // [Rtk] FixMinState（默认 3）
    // 建参考/重锚（把差分写进地图基准的动作）对"定向解"的最低要求：
    // 2=浮点及以上（默认）/ 3=仅固定 / 0~1=不看定向。
    // 定向是双天线自己的一套解，和定位解独立：日志里常见 posFix=3 / headFix=0
    // 的"航向无效"帧，这种帧的 yaw=0.00，拿去建参考会把整张地图转一个常量。
    int    rtkRefHeadFixMin;     // [Rtk] RefHeadFixMin（默认 2）
    // 运行中掉固定的停车延迟 ms：[Rtk] LossStopMs，默认 500。
    // 定位解在"固定↔浮点"之间偶尔抖一帧（多路径、卫星掉一颗），那是正常现象，
    // 单帧就停会把任务反复打断；连续不达标超过这个时长才认"真的掉了"。
    // 0 = 只要一拍不达标立刻停。
    int    rtkLossStopMs;        // [Rtk] LossStopMs（默认 500）
    // 掉固定后"停车等解恢复"最多等多久 ms：[Rtk] LossAbortMs，默认 180000（3 分钟）。
    // 【2026-12-17】掉固定不再立刻判任务失败：与"断流"统一——就地停车等，
    // 解回到固定后原地把位姿钉到差分、从停下这一点继续跑同一条路径（剩余距离保留）。
    // 只有停了这么久还回不来才 FAILED（那时现场基本只能人工介入）。
    // 0 = 永不自动中止（不建议，狗会一直站在那儿等）。
    int    rtkLossAbortMs;       // [Rtk] LossAbortMs（默认 180000）
    // 断流重锚时"绝对值对账"的门限 m：[Rtk] ReanchorSnapM，默认 1.0。
    // 重锚的老口径是"位姿不动、基准前移"，前提是断流那几秒的位移由里程计承担得住。
    // 里程计一旦跑飞（2026-12-17：按最后一帧差分速度 1.45m/s 积出 6.4m 幻影位移），
    // 一重锚就把错位永久固化——之后每帧 err 只有 0.05m，差分跟随永远回不去，
    // 服务端重发的任务全被"首点 >3m"拒掉。
    // 所以：差分固定解 + 狗确实停着 + 偏差 > 本值 → 直接把位姿钉到差分。
    // 0 = 关闭对账（退回老口径）。
    double rtkReanchorSnapM;     // [Rtk] ReanchorSnapM（默认 1.0）

    double rtkMaxJumpM;          // 相邻帧位置跳变上限 m（默认 1.5）
    double rtkMaxJumpDeg;        // 相邻帧航向跳变上限 度（默认 30）
    // 【2026-11-30】链路延迟直接给定（秒），>0 时不再靠里程计拟合 τ。
    // 现场实测：狗走了 1 秒多，差分才报出刚才的坐标；而打滑 40~85% 时里程计
    // 位移只是差分位移的一个比例缩放，任何 τ 都拟合得上、最优解随机落在 0~0.3，
    // 采信条件（残差 <0.15m 且优于 τ=0 的 60%）永不成立 —— 补偿实际等于关闭。
    double rtkFixedDelaySec;     // 定值延迟 s（默认 0=仍用在线拟合；现场建议 1.2）
    int    rtkZeroRebaseMax;     // 一次会话内允许"差分模块重启→重取航向零位"的次数上限
                                 //（默认 2。链路断一次就把航向顶 40~70°，无上限时航向基准
                                 //  会被反复改写，旋转任务"到位"其实是错朝向；-1=不限）
    double rtkAntennaX;          // 天线相位中心相对狗体中心的前向偏置 m（前为正）
    double rtkAntennaY;          // 天线相位中心相对狗体中心的左向偏置 m（左为正）
    double rtkYawOffsetDeg;      // 天线基线方向与狗体纵轴的固定夹角 度（装反/装偏用）
    bool   rtkAutoYawOffset;     // 启动静止窗口自动解该夹角（默认 true；此时忽略上面的手填值）
    // 建参考时是否要求"狗朝东、航向≈0"（只影响那条自检告警）。
    // 【2026-12-04】取消启动标定后默认 false：差分航向本身就是狗体真值，
    // 开机朝哪都不影响，不该再拿"应≈0"去判它。
    bool   rtkCheckEastAtBoot = false;   // [Rtk] CheckEastAtBoot
    // ---- 融合与在线标定（第二阶段） ----
    bool   rtkUseForPose;        // 融合位姿是否用于导航与上报（默认 true）
    bool   rtkAutoCalib;         // 是否在线自动解尺度与转角（默认 true）
    int    rtkCalibMinSamples;   // 解算所需最少"静止锚点"个数（默认 4，需分散在不同位置）
    double rtkCalibMinPathM;     // 解算所需最少里程 m（默认 0.8）
    double rtkCalibMaxRmsM;      // 解算允许的最大残差 RMS m（默认 0.12）
    int    rtkCalibStaticHoldMs; // 持续静止多久才算一个静止锚点 ms（默认 1500）
    double rtkCalibPointGapM;    // 两个静止锚点最小间距 m（默认 0.35，原地重复停不算新点）
    int    rtkCalibStaticAvgFrames; // 锚点取"静止窗口 N 帧中值"（默认 9；1=单帧旧行为）
    double rtkCalibStaticSpreadM;   // 窗口内差分散布上限 m（默认 0.25，超限丢弃该锚点；0=不判）
    bool   rtkSyncOnlyOnTask;       // 只在任务开始/结束时同步差分（默认 true；false=旧行为，静止持续重锚）
    double rtkOffsetTauSec;      // 兼容旧配置；慢速微调改由 OffsetSlowTauSec 控制
    int    rtkHoldMs;            // 差分断流后保持偏移外推的时长 ms（默认 2000）
    bool   rtkYawFromRtk;        // 是否用差分航向做绝对朝向（服务端航向恒 0 时置 false）
    // 差分 5Hz / 里程计 20Hz：差分帧滞后 0.2~0.5s，只有"确实没在动"才把它当锚点
    double rtkOffStaticSpeed;    // 低于该速度视为静止，可快速重锚 m/s（默认 0.03）
    double rtkOffSlowSpeed;      // 低于该速度允许慢速微调 m/s（默认 0.2）
    double rtkOffSlowYawRateDeg; // 角速度低于该值才允许微调航向 度/s（默认 5）
    double rtkOffStaticTauSec;   // 静止时偏移低通时间常数 s（默认 0.3）
    double rtkOffSlowTauSec;     // 慢速时偏移低通时间常数 s（默认 2.0）
    // ---- 差分航向零位与停点标定判据 ----
    bool   rtkAutoZero;          // 建参考后自动取差分零位 b（默认 true）
    int    rtkZeroHoldMs;        // 静止持续多久开始取零位 ms（默认 800）
    int    rtkZeroMinFrames;     // 取多少帧做圆周均值（默认 3）
    double rtkCalibKMin;         // 停点标定 k 下限（默认 0.95）
    double rtkCalibKMax;         // 停点标定 k 上限（默认 1.05）
    double rtkCalibAlphaMaxDeg;  // 停点标定 |α| 上限 度（默认 5）
    // ---- 直线反算零位 ----
    bool   rtkZeroFromLine;      // 用停点间差分位移方向反算 b（默认 true）
    double rtkZeroLineSegM;      // 单段最小位移 m（默认 0.6）
    double rtkZeroLineMinM;      // 累计直线长度门槛 m（默认 2.5）
    double rtkZeroLineSpreadDeg; // 各段 b 观测允许的最大散布 度（默认 2.0）
    // ---- 航向一致性监视（α 松动告警）----
    // 差分航向与里程计地图航向的常值偏差长期贴近 0 才正常；持续超过该阈值
    // 说明标定用的安装角 α 与实物不符（松动/被撞偏/换过安装位置）。
    double rtkYawBiasWarnDeg;    // 常值偏差告警阈值 度（默认 3.0，0=关闭告警）

    // ---- 静置锚点（AnchorMode=rest）----
    // 差分只做"停稳时把位置锚定一次"，不做位姿流、不参与 k 标定。
    // 位置精度靠窗口中值突破 0.61×0.42m 格点；段内由 DrPose 推进。
    bool   rtkAnchorRest;        // [Rtk] AnchorMode=rest（off=不产锚点）
    int    rtkAnchorWindow;      // 静止窗口取中值的帧数（默认 15）
    double rtkAnchorMaxSpreadM;  // 窗口内允许的最大散布 m（默认 0.30，超限弃窗）
    int    rtkAnchorMinStillMs;  // 停稳持续多久才开始取窗 ms（默认 1200）
    double rtkAnchorMinApplyM;   // 修正量小于该值不动位姿 m（默认 0.12，防抖）
    // ---- 差分位置跟随（PosFollow）----
    // 现场口径：位置以差分为准。差分坐标是绝对真值、不漂，只是上报间隔不确定；
    // 里程计的价值只是"差分没更新时在格点内推进"。true 时差分每来一个新值就
    // 把位姿钉到"基准 + 差分位移"。
    bool   rtkPosFollow = true;  // [Rtk] PosFollow（默认 true；只装 RTK 且位姿走 dr 时生效）
    // 差分航向跟随（2026-11-16 现场口径）：标定后差分角度即地图朝向，
    // 每个差分帧都把局部 yaw 钉到差分地图角（mapYawToLocalYaw），帧间陀螺桥接。
    // 与 PosFollow 独立：位置同格冻结时角度仍照常钉。
    bool   rtkYawFollow = true;  // [Rtk] YawFollow

    // ---- 差分异常先停车（Guard）----
    // 现场实测：差分在相邻格点间来回跳，单帧出现过 2.0~3.2m 整段跳；断流 1.5~3.0s
    // 多次。此时位姿只能靠里程计推，继续走就是把误差走成实位移。命中判据就零速
    // 停在原地、任务不取消，差分恢复（连续 N 帧落在同一格）后一次性落地并继续。
    // 2026-11-23 断流阈值 3000 → 8000：现场 4 次断流全部在 3.00~3.05s，卡在阈值上
    // 被停车，直接导致"走走停停"。差分源本身在抖（188 那台），3s 太紧。
    bool   rtkGuardStop = true;       // [Rtk] GuardStop（默认 true）
    int    rtkGuardStaleMs = 8000;    // 多久没新差分帧算断流（默认 8000ms；对准阶段×3）
    double rtkGuardJumpM = 0.8;       // 单帧差分跳多少米算"坐标跳动"（默认 0.8m）
    int    rtkGuardRecoverFrames = 3; // 连续多少拍值不变算恢复（默认 3）
    // 【主动停车等差分】走几米 → "差分真值 vs 导航位姿"偏差攒到 rtkHoldOnLagM
    // → 停车，等差分连续稳定 N 帧后原地钉一次、接着走。0 = 关闭（默认）。
    // 现场 11-26 提议：差分滞后 1~2s，运动中永远追不平，不如分段停车把位姿摆正。
    // 代价：每停一次约 1.5~3s（等 GuardRecoverFrames 帧稳定）。
    double rtkHoldOnLagM = 0.0;       // [Rtk] HoldOnLagM（默认 0，建议现场试 1.2~1.5）
    int    rtkHoldOnLagGapMs = 5000;  // [Rtk] HoldOnLagGapMs 两次主动停车的最小间隔

    // ---- 到点复核修正段 ----
    // 到点先等一次差分结算把位姿钉准，再按残差决定补一小段。
    // 差分单点精度只有 ±0.2~0.3m，只靠到达半径判定经常落点差 0.4m 以上。
    bool   navArriveVerify = false;   // [Nav] ArriveVerify（默认 false，现场验证后再开）
    double navArriveResidualM = 0.15; // 残差门限 m（默认 0.15）
    int    navArriveMaxFix = 2;       // 最多补几段（默认 2）
    int    navArriveWaitMs = 4000;    // 等锚点的超时 ms（默认 4000）
    double navArriveFixRadiusM = 0.10; // 修正段的到达半径 m（默认 0.10）

    // ---- 目标检测（YOLO26 检测结果 UDP → MQ 转发）----
    // 188 的检测服务把每帧推理结果（完整 JSON 或 base64 分片）发到本机端口，
    // 终端重组后原样转发到 MQ 路由键 detection.<terminalId>，服务端按同一份
    // UDP 协议文档解析。不改写字段，也不改变现有位姿/上报链路。
    bool    detEnabled;          // 是否开启 UDP 接收（默认 false，缺段即关闭）
    QString detBind;             // 监听地址，0.0.0.0 = 所有网卡
    quint16 detPort;             // 监听端口（默认 5006，与 188 网页设置一致）
    QString detRoutingKey;       // 转发路由键；空 = detection.<terminalId>
    int     detMaxHz;            // 转发限流 Hz（0=不限，默认 10，与推理上限一致）
    bool    detSkipEmpty;        // 无目标帧是否跳过（默认 true，省带宽）
    bool    detVerbose;          // 每帧打印一行（默认 false，只打 5s 统计）

    TerminalConfig();

    // 从 INI 文件加载，返回 false 表示文件缺失或关键字段缺失
    bool load(const QString &iniPath);
    // 加载后的检查（terminalId>0、dogIp 非空等）
    bool validate(QString *errMsg) const;

    // ---- 生效参数摘要（现场排查用）----
    // summaryText：单行紧凑摘要，启动时打印一条，便于和服务器/现场记录对照
    QString summaryText() const;
    // dumpParams：逐行完整键值（含各段默认值与生效值），供 --dump-params 输出
    QStringList dumpParams() const;
};

#endif  // TERMINAL_CONFIG_H
