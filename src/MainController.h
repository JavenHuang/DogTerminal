#ifndef MAIN_CONTROLLER_H
#define MAIN_CONTROLLER_H

#include <QObject>
#include <QTimer>
#include "Config/TerminalConfig.h"
#include "Protocol/DogProtocol.h"
#include "ServerLink/MqLink.h"
#include "DogLink/DogClientBase.h"
#include "Control/Navigator.h"
#include "Control/AttitudeExecutor.h"
#include "Convert/MapTransform.h"
#include "Convert/DrPose.h"
#include "Convert/RtkFusion.h"
#include "Convert/RtkPoseTracker.h"
#include "Control/MotionState.h"
#include "Control/YawStabilizer.h"
#include "Command/CommandRouter.h"
#include "Control/NavBridge.h"
#include "Report/ReportService.h"
#include "Report/StatePrinter.h"

class DetectionLink;
class CalibPanel;
class NmeaRtkSource;

// ============================================================
// 主控制器：装配北向(RabbitMQ)/南向(UDP)链路与控制逻辑
//
// 数据流：
//   狗(UDP JSON) → UdpDogClient → 原始局部位置/姿态
//                → MapTransform(可选) → StateReport → MQ state.{id}
//   MQ cmd.{id} → 消息分发 → 姿态/导航/旋转/速度/标定
//                → MapTransform(反变换) → Navigator/AttitudeExecutor → UdpDogClient
//
// 地图坐标（[Map] Enabled=true）：
//   +x 正东 +y 正南，朝向角 0=正东、顺时针为正（0~360）；
//   状态上报与任务下发均使用地图坐标。
//   参考以终端启动后首个有效位姿为准（与狗开机时刻无关）：
//   该点=地图(0,0)、该朝向=0°正东；可随时由 MC_RESET 重建。
//
// 职责边界：本类只做装配、链路收发、消息分发、状态上报与生命周期。
//   差分位姿 → Convert/RtkPoseTracker；姿态快照 → Control/MotionState。
//
// 保护逻辑（已确认）：
//   - MQ断连 或 执行任务时服务器消息超时 → 取消任务 + 狗零速停车
//   - 速度直控指令 500ms 无刷新 → 自动零速（死手保护）
//   - 狗连接后自动申请SDK控制权，成功(反馈functionMode==sdk)后进入移动模式
// ============================================================
class MainController : public QObject, public CommandHost
{
    Q_OBJECT
public:
    explicit MainController(QObject *parent = nullptr);
    ~MainController() override;

    bool init(const TerminalConfig &cfg, QString *errMsg);
    void start();
    void stop();

private slots:
    // ---- 北向 ----
    void onMqConnected();
    void onMqDisconnected();
    void onMqMessage(const QString &routingKey, const QByteArray &payload);
    void onMqError(const QString &what);
    void onServerWatchdog();   // 服务器消息超时看门狗（仅任务执行期间生效）
    // 目标检测帧（UDP 重组后）→ 北向转发到 MQ
    void onDetectionFrame(const QByteArray &payload, int detectionCount, const QString &peer);

    // ---- 南向 ----
    void onDogConnectedChanged(bool connected);
    void onDogStateData();
    void onControlAcquireTick();  // 控制权申请重试

    // ---- 导航 ----
    void onNavRemote(double forwardJoy, double turnJoy);
    void onNavStop();
    void onNavFinished(quint32 taskId, DogProtocol::MoveResult result,
                       double remainingDist, const QString &message);

    // ---- 定时器 ----
    void onStateReportTick();  // 状态上报
    void onHeartbeatTick();    // 终端心跳
    void onVelocityTimeout();  // 速度直控死手保护
    void onControlTick();      // 控制节拍（20Hz）：推进导航并续发遥控量，与状态包解耦

private:
    // 装配四段（实现见 MainControllerSetup.cpp），由 init() 顺序调用
    void initLinks();      // MQ/驱动/导航/姿态/稳定器/上报/检测
    void initChannels();   // 标定面板、狗与导航/地图参数、差分融合参数
    void initSignals();    // 信号连接与 5 个定时器
    void initEngines();    // NavBridge 驱动节拍 + CommandRouter 下行路由

    void updateNavigatorFromCache();

    void dispatchMessage(quint16 msgType, const QByteArray &body);

    void cancelActiveTask(DogProtocol::MoveResult result, const QString &reason) override;
    // 运行中掉固定解：硬停车 + 一条带原因的 MR_FAILED + 打日志（结果由 Navigator 的
    // finished 信号统一上报，这里不重复发反馈）。
    void abortTaskForRtkLoss(const QString &reason);
    void enterVelocityMode() override;
    void exitVelocityMode(bool sendZero) override;
    void beginControlAcquire() override;

    TerminalConfig _cfg;
    MqLink *_mq;
    DetectionLink *_det;   // 目标检测 UDP 接收（[Detection] Enabled=true 时创建）
    QString _detRoutingKey;
    quint64 _detForwarded;
    quint64 _detMqDropped;
    quint64 _rtcmMsgs;     // MQ(rtcm) 收到的 RTCM 条数
    quint64 _rtcmBytes;    // 累计写进串口的字节数
    quint64 _rtcmFail;     // 写串口失败次数（串口没开/缓冲满）

    // ---- RTCM 下行字节体检（只读，[Rtk] RtcmAudit=1）----
    // 目的唯一：回答"我们收到并写给接收机的字节，本身是不是好的"。
    // 不参与任何决策，不缓存转发内容，不改变写串口时序（先写，后体检）。
    QByteArray _rtcmAuditBuf;  // 跨 MQ 消息接帧用：一帧可能被拆到两条消息里
    quint64 _rtcmFrameGood = 0;    // CRC24Q 通过的帧
    quint64 _rtcmFrameBad = 0;     // CRC24Q 不通过的帧（真出问题才不为 0）
    quint64 _rtcmJunkBytes = 0;    // 帧外字节：历元分隔符、混进来的 NMEA 等
    quint64 _rtcmNmeaSent = 0;     // 帧外字节中以 '$' 开头的句子数（源混 NMEA 的证据）
    quint64 _rtcmBadShown = 0;     // 已打印过 hex 的坏帧条数（节流）
    qint64  _rtcmBadLogMs = 0;     // 上一次"坏帧告警"的时刻（节流）
    void auditRtcm(const QByteArray &data);
    CalibPanel *_panel;    // 差分/标定状态面板（[Rtk] Enabled=true 时创建）
    QString _panelKey;
    DogClientBase *_dog;   // 具体实现由 [Dog] Driver 决定（udp / sdk）
    Navigator *_navigator;
    AttitudeExecutor *_attitude;
    YawStabilizer *_yaw;     // 航向稳定 + 位移方向校验 + 直线尺度
    RtkPoseTracker *_rtk;    // 差分位姿跟踪（收帧/校验/融合/标定）
    NmeaRtkSource *_nmea;    // 串口 NMEA 差分源（[Rtk] Source=serial 时创建，否则空）
    ReportService *_report;  // 上行上报（状态/心跳/反馈）
    StatePrinter *_printer;  // 控制台诊断打印
    CommandRouter *_cmd;     // 下行指令处理（姿态/移动/旋转/标定/速度/停止/档位）
    NavBridge *_nav;         // 驱动节拍：控制权申请 / 直控续发 / 导航推进
    MotionState _st;         // 姿态快照：差分、导航、上报三方共用的唯一来源
    MapTransform _map;     // 局部坐标 ↔ 本地地图坐标
    RtkFusion _fusion;     // 差分锚点 + 里程计增量 的位姿融合与在线标定
    // 抗跳变局部位置：只积分"合理步长"，跳变帧整帧丢弃。
    // 狗端 odom 会整体重置（run9 实测 8 次 0.63~3.12m 单帧跳变），
    // 原始位置直接进导航会让 Pure Pursuit 的方位角瞬变几十度 → 原地画圈。
    DrPose _dr;

    // ---- 差分基准 ----
    // 差分位置已经是地图坐标（正东 0°、顺时针、x 东正、y 南正），与本地图同向同号。
    // 唯一未知量是"差分原点 vs 地图原点"的平移，记一次基准后只做位移差：
    //   平移 → 记一次基准（差分位置 + 当时地图位姿），之后用它做位移差，
    //          基准不逐站前移（前移会把每站的量化误差累积成随机游走）。
    // 旋转不需要运行期估计：航向由 mapreset 零位 + 每帧钉入决定，运行期不重标定。
    bool   _rkBaseValid = false;
    double _rkBaseRtkX = 0.0;
    double _rkBaseRtkY = 0.0;
    double _rkBaseMapX = 0.0;
    double _rkBaseMapY = 0.0;
    int    _rkAnchorN = 0;      // 本参考下已消费的锚点次数（日志用）
    int    _anchorSeq = 0;      // 每消费一次差分结算 +1（到点复核用它判"结算到了"）
    // 消费一个静置锚点：更新基准、按需修正 _dr 位姿
    void applyRtkAnchor(double ax, double ay, double mapX, double mapY, int frames, double spread);

    // ---- 差分位置跟随（[Rtk] PosFollow=true）----
    // 现场口径：位置以差分为准。差分坐标是绝对真值、不漂，只是上报间隔不确定；
    // 里程计只有"差分没更新时在格点内推进"的价值。所以差分每来一个新值，位姿
    // 就钉到"基准 + 差分位移"，数值没变时让 DrPose 正常在格点内积分。
    bool   _rkFollowValid = false;   // 已记录过一帧差分（用于判"值变没变"）
    double _rkFollowX = 0.0;
    double _rkFollowY = 0.0;
    qint64 _rkFollowLogMs = 0;       // 跟随日志限流
    // mapreset 时把当前差分 yaw 读数记为零位：之后差分报的角度都减这个零位，
    // 等于"mapreset 那一刻的差分朝向 = 地图 0°"。开机标定一次，运行期不再改。
    double _rtkYawZero = 0.0;
    // 差分航向的"自身角速度"：用来判这份真值是不是在描述一次快速转动。
    // 不能拿 _st.yawRate 判——状态包 1Hz + 300ms 时效后大部分时间是 0，
    // 快转时反而被判成"慢速"，于是强校，正是要避免的情形。
    double _yfPrevYaw = 0.0;
    qint64 _yfPrevMs = 0;
    bool   _yfSeen = false;
    qint64 _rkYawAlignLogMs = 0;     // 航向延迟对齐诊断日志限流
    // 位置跟随的偏移速率限用"上次修正时刻"算 dt（差分帧周期不恒定）
    qint64 _rkCorrMs = 0;

    // ---- 差分延时 τ 在线估计 ----
    // 差分帧描述的是 t-τ 时刻的真值（实测 τ 1~2s，帧周期 0.26~0.37s 还会漂）。
    // 拿"过去的位移"当"此刻的位移"，会把 v·τ 的滞后永久写进位姿：
    // 2m/s × 1.3s ≈ 2.6m，导航据此判"还没到"，于是一路冲过终点再回头。
    // 估计方法：把差分相邻两帧的位移，和里程计在 τ 窗口内的位移对齐，
    // 扫 τ∈[0,3]s 取残差平方和最小者；只有明显优于 τ=0 才采信。
    // 12-04 差分升到 10Hz 后，滞后只剩一帧量级，初值从 0.80s 收到 0.20s。
    double _rtkDelaySec = 0.20;
    qint64 _rkPrevFixMs = 0;
    double _rkPrevFixX = 0.0;
    double _rkPrevFixY = 0.0;
    qint64 _rtkDelayLogMs = 0;
    void updateRtkDelay(double ax, double ay, qint64 fixMs);

    // ---- 同一差分帧去重（syncRtkFollow 的入口守卫）----
    // 串口通道 10Hz、MQ 通道按到达节拍都会调 syncRtkFollow；同一帧被调两次
    // 等于每拍把位姿拽回同一个格点，外推量被反复吞掉 → 位姿"粘住不动"。
    // 记下最后一次真正处理过的帧（坐标+时刻），完全相同的帧直接跳过。
    qint64 _rkSyncedFixMs = 0;
    double _rkSyncedFixX = 1e9;
    double _rkSyncedFixY = 1e9;
    // 【2026-12-21 差分直钉】判重必须把航向一起算：原地转正时位置几乎不动
    // （固定解常常整拍吐出同一格坐标），但航向在变；只按位置判重会把
    // "原地转正期间唯一的航向真值"整段跳过 → 对准环拿旧航向满舵转。
    double _rkSyncedFixYaw = 1e9;   // 初值 1e9 = 首帧一定不等、一定处理

    // 【断流重锚】差分断流超过阈值时，下一帧带回的是"整段累积位移"而不是漂移。
    // 实测本机日志：最大间隔 1558ms，随后单帧 1.82m / 2.85m（1.5×1.9m/s）。
    // 若按漂移去拉，位姿瞬移一两米 → 导航剩余距离突然反向 → "跑过终点又转回来"。
    // 这段位移其实已经由 odom 走掉了，所以把基准前移到当前差分值、位姿不动、
    // 误差归零，之后继续按 odom 增量跟随。
    bool _rkReanchorPending = false;
    qint64 _rtkDelayLastAcceptMs = 0;   // 上一次 τ 被采信的时刻（长期不采信要衰减）

    // 【里程计尺度】差分帧间隔内：差分位移 / 里程计位移。
    // 现场实测（11-26 15:50 段）：差分 1.9m/s、狗体 vx 1.4m/s、里程计地图只积出
    // 0.8m/s —— 三个数互不相同，差分比里程计快约 27%。位姿用 odom 增量跟随差分，
    // 每秒就少走 0.4m，误差累积到 6m 触发硬对齐，而硬对齐每帧只拉 0.39m，永远
    // 追不上 → 位姿与差分长期差 3~6m，导航按这个位姿判距离，狗一路跑偏。
    // 用差分/里程计的位移比把 odom 增量缩放到差分尺度上（慢平滑、钳 0.8~1.3）。
    double _odomScale = 1.0;
    qint64 _rkHardLogMs = 0;   // 硬对齐告警节流（每 2s 一条，否则每帧刷屏）

    // ============================================================
    // 【差分速度外推 2026-11-30】差分帧描述的是 t-τ 时刻。
    // 原来 τ 补偿量取"里程计在 (t-τ, t) 窗口的位移"，可 odom.position 是
    // 1Hz 成块刷新、尺度只有真值的 1/3（现场 1.4m/s 只积出 0.45m/s），
    // 于是补偿量小 3 倍，位姿每秒落后约 1m，再由差分跟随一秒拽回一次：
    // 日志里 local x 出现单拍 +1.27m / +1.23m 的阶跃，dist 7.38→5.91→5.05
    // 跳着变，PP 的方位角跟着抖，狗走成弧线。
    // 改为用差分自身相邻帧的位移估速度 v，补偿 v·τ：与真值同源同尺度，
    // 不再受里程计尺度影响，也不依赖里程计的刷新节拍。
    // ============================================================
    double _rkVelX = 0.0;      // 差分速度（地图坐标 m/s）
    double _rkVelY = 0.0;
    qint64 _rkVelMs = 0;       // 上次有效更新时刻
    bool   _rkVelValid = false;
    qint64 _rkHoldSinceMs = 0; // 差分格点值上次变化的时刻（格内按 v 继续外推）

    // 【位姿=差分速度积分】_rkVel 是地图系速度（m/s），积出来的位置在**局部系**，
    // 每个差分帧由 applyRtkFollowTo 钉回差分真值并同步这里的基准。
    double _vIntX = 0.0;
    double _vIntY = 0.0;
    qint64 _vIntMs = 0;
    bool   _vIntValid = false;

    // ---- 差分异常 → 先停车（[Rtk] GuardStop=true）----
    // 现场实测（11-16 两份日志）：差分位置会在相邻格点间来回跳（同一段行走 x 在
    // 0.40/1.02/1.63/2.24/2.85 之间反复），单帧还出现过 2.12/3.03/3.21/3.14/2.75/2.02m
    // 的整段跳；断流 1.5~3.0s 出现 8 次。此时位姿只能靠里程计猜，继续走就是拿
    // 0.4m/s 把猜出来的误差走成实位移。所以判据命中就零速停在原地，等差分恢复
    // （连续 N 帧稳定落在同一格）再继续同一个任务。
    bool   _rtkHold = false;         // 正在因差分异常停车等数据（NavBridge 读它）
    QString _rtkHoldWhy;             // 停车原因（日志/恢复时用）
    double _rkGuardLastX = 0.0;      // 上一次见到的差分值（判"跳了几格"）
    double _rkGuardLastY = 0.0;
    qint64 _rkGuardLastChangeMs = 0; // 差分值上次变化的时刻（算物理允许步长）
    int    _rkGuardGoodN = 0;        // 恢复判据：连续稳定帧数
    // 恢复时"等狗体速度确认停稳"的起点（0=没在等）。偏差米级时要先确认狗真停稳
    // 才能把位姿钉回差分；状态包 1Hz，停稳最多晚 1s 到。防卡死：最多等 3s。
    qint64 _rkReleaseWaitMs = 0;
    qint64 _rkLagHoldMs = 0;         // 上次"偏差主动停车"的时刻（防连环停）
    qint64 _rkHoldLogMs = 0;         // 停车/恢复日志限流
    bool   _rkGuardSeen = false;
    // 每拍调用（20Hz）：断流 / 单帧跳格 → 停车；连续稳定 → 恢复
    void updateRtkGuard();
    // 把位姿钉到差分推算位置（基准 + 转角换算），返回是否真的修正了位姿。
    // odomDx/odomDy：从 t-τ 到 t 的里程计位移，用来把"延迟的真值"接回此刻
    // （pose(t) = RTK(t-τ) + [odom(t) - odom(t-τ)]）。τ 未知/为 0 时传 0，
    // 行为与旧版一致。
    bool applyRtkFollowTo(double ax, double ay, double odomDx = 0.0, double odomDy = 0.0);
    // 【绝对值对账 2026-12-17】把位姿一步钉到差分真值（不是 0.35m/帧慢慢拖）。
    // 只在"差分固定解 + 狗确实停着 + 偏差 > ReanchorSnapM"时用：
    // 断流重锚、掉固定/断流恢复这两个时刻。狗在走时绝不调用（会把真实位移抹掉）。
    bool pinPoseToRtk(double ax, double ay);
    // 判"狗确实停着"：用狗体 vx + yawRate，**不用 _st.speed** ——
    // 现场状态包里的 speed 会停在掉解前那一帧（实测停了还是 1.45m/s）。
    bool dogStoppedForRtk() const;
    // 每收到一帧差分（已被跳变门控接受）调用一次
    void syncRtkFollow();
    // 取消某任务"待发布的到点复核结果"：新任务抢占时调用，
    // 保证旧任务不会在新任务开跑之后才冒出一条迟到的 ARRIVED。
    bool cancelPendingArrive(quint32 taskId, const QString &why) override;

    // ---- 到点复核 + 修正段（[Nav] ArriveVerify）----
    // 到点不立刻上报：先等一个静置锚点把位姿钉准，再用"地图目标 vs 锚后位姿"
    // 的残差判断要不要补一小段。差分单点只有 ±0.2~0.3m，只靠到达半径判定，
    // 实际落点经常差 0.4m 以上。
    bool   _avHold = false;              // 正在等锚点：结果暂不发布
    quint32 _avTaskId = 0;
    DogProtocol::MoveResult _avResult = DogProtocol::MR_ARRIVED;
    double _avRemain = 0.0;
    QString _avMsg;
    int    _avFixLeft = 0;               // 本次任务还剩几段修正
    int    _avAnchorSeq = -1;            // 到点时刻的锚点序号
    qint64 _avDeadlineMs = 0;
    // 每拍调用：到点且锚点已到（或超时）时算残差、决定补段或发布
    void maybeFinishArriveVerify(qint64 nowMs);
    void publishHeldArrive();

    QTimer *_stateTimer;      // 状态上报
    QTimer *_hbTimer;         // 终端心跳
    QTimer *_watchdogTimer;   // 服务器消息看门狗
    QTimer *_velocityTimer;   // 速度直控死手
    QTimer *_acquireTimer;    // 控制权申请重试
    QTimer *_ctrlTimer;       // 控制节拍（20Hz，与状态包到达率无关）

    qint64 _lastServerMsgMs;      // 最近收到服务器消息时刻
    bool _serverHeartbeatSeen;    // 是否收到过服务器下行心跳（决定看门狗是否启用）

    bool _running;
    bool _controlAcquired;    // 已取得SDK控制权
    bool _velCtrlActive;      // 速度直控进行中
    // 狗状态包停推的起点（0=未停推）。
    // 现场口径：状态包停推 3~7s 是狗端 SDK 推流被遥控流挤掉，差分（MQ）一直正常，
    // 位姿完全可信 → 不停任务、不丢控制权；只有超过 Nav/DogSilenceLostMs 或差分也断流
    // 才认"硬失联"，那时才取消任务并零速。见 MainControllerNav::onControlTick。
    qint64 _linkLostSinceMs = 0;
    DogProtocol::TerminalStatus _status;

    // 最近一拍"定位解是否达到可移动门槛"（控制节拍 20Hz 刷新）。
    // 两个用途：① 上报 DogState.calibrated（与固定解绑定，服务端据此决定要不要下发任务）；
    //         ② 运行中掉固定的判定，不需要每拍再查一遍差分帧。
    bool _rtkFixedNow = false;
    // 连续不达标的起点（0=当前达标）。用于 [Rtk] LossStopMs 去抖：
    // 固定↔浮点单帧抖动不停车，连续掉超过该时长才停。
    qint64 _rtkUnfixedSinceMs = 0;
    // 掉固定后"停车等解恢复"的起点（0=没在等）。超过 [Rtk] LossAbortMs 才判 FAILED。
    // 【2026-12-17】掉固定不再立刻中止任务：停车等，解回到固定后原地钉位姿续跑。
    qint64 _rtkLossHoldMs = 0;

    // 里程计坐标系跳变检测：狗端 odom 重置（遥控接管/模式切换）时平移地图参考保持连续
    void compensateOdomJump(const DogOdom &odom);
    // 重建地图参考（尺度从 YawStabilizer 取，参考变更后仍沿用）
    // 差分启用时必须"差分帧新鲜"才建得成，否则返回 false 且不改任何状态
    bool resetMapReference(double localX, double localY, double localYaw) override;
    // 标定只做一次：成功即 _autoCalibDone=true，之后 Router 拒收一切重标定
    bool mapReferenceLocked() const override { return _autoCalibDone; }
    bool rtkFixFresh(qint64 *ageMs) const override;
    // 定位解是否达到"可移动"门槛（KSXT 定位解状态 ≥ [Rtk] FixMinState，默认只认固定解）
    bool rtkPosFixed(qint64 *ageMs) const override;
    // 差分"能不能当基准用"（比 rtkPosFixed 更严）：定位解固定 + 双天线定向有效。
    // 建地图参考、静止期判"接收机重解"、跳变门限 3 帧放行 这三处都必须过它 ——
    // 单点解的位置误差 1~4m，一旦被当基准写进地图，服务端按经纬度下发的点整体偏。
    bool rtkAnchorFixOk(qint64 *ageMs) const;
    // 启动自动标定：等差分"停稳且不漂"再建参考，替代人工 mapreset。
    // 返回 true 表示本次调用完成了标定（调用方据此打一条日志）。
    bool tryAutoMapReset(double localX, double localY);
    // 地图标定结果 → 融合标定（现场"只标方向、不打 4 个停点"的入口）
    void applyMapCalibToFusion() override;
    // 直线标定行程监控（mapreset → mapline 期间，现场看"我到底走了多少米"）
    void beginLineTrace() override;
    void endLineTrace(double targetMapX, double targetMapY) override;
    bool lineTraceDisplacement(double *vLocalX, double *vLocalY) const override;

    // 里程计跳变检测：上一次有效原始位姿（用于识别 odom 坐标系重置）
    bool _lastOdomValid = false;
    double _lastOdomX = 0.0;
    double _lastOdomY = 0.0;
    qint64 _lastOdomMs = 0;
    qint64 _lastNavDiagMs = 0;    // 导航闭环阻断诊断打印节流

    // ---- 重复状态包不重复算导航（2026-11-29）----
    // 状态包路径实测 ~113Hz 就命中一次 NavBridge::stepFromCache，
    // 而位置实际只有 1Hz 量级在变：同一份位姿被反复喂进 Navigator。
    // 位置/速度指纹与上一拍逐位相同 -> 跳过本拍重算，由 20Hz 控制节拍
    // （Nav/CtrlTickMs=50）兜底。发帧频率不受影响（死手 30Hz 持续发）。
    bool   _navFpInit = false;
    double _navFpX = 0.0;
    double _navFpY = 0.0;
    double _navFpVx = 0.0;
    qint64 _navFpLogMs = 0;
    int    _navFpDupCount = 0;

    // 链路体检（10s 一行）：用于区分"狗端不推"与"网络成串丢包"
    qint64 _linkLastRxMs = 0;
    qint64 _linkReportMs = 0;
    int _linkRxCount = 0;
    int _linkHoleCount = 0;
    int _linkMaxGapMs = 0;

    // 直线标定行程监控：mapreset 记起点，之后每秒报"里程计走了多少米"，
    // mapline 落点跟你实测的米数对比，直接给出 k 偏大/偏小。
    bool _traceActive = false;    double _traceStartX = 0.0;
    double _traceStartY = 0.0;
    double _traceLastX = 0.0;
    double _traceLastY = 0.0;
    double _tracePath = 0.0;      // 累计路径长度（含左右摆动，用来判断"走不直"）
    // 跳变免疫的累计位移：每帧只累加"合理步长"，被判定为跳变的帧整帧丢弃。
    // 狗端 odom 会在行走中整体跳 0.6~3m（run9 实测），若直接用"终点-起点"，
    // 标定 k 会被跳变污染（实测算出过 1.445）。
    double _traceAccX = 0.0;
    double _traceAccY = 0.0;
    qint64 _traceLastMs = 0;
    qint64 _traceLastChangeMs = 0; // 上一次 odom.position 真的变了的时刻（门限 dtEf 用）
    int    _traceJumpN = 0;        // 标定行程中被丢弃的跳变帧数
    double _traceJumpM = 0.0;      // 被丢弃的跳变累计米数
    qint64 _traceStartMs = 0;
    qint64 _tracePrintMs = 0;
    double _traceLastPrintDisp = 0.0;  // 上次打印时的位移：静止时降频用（<0.03m 每 5s 一条）
    int _tracePkts = 0;
    // 每次有效状态包调用：累计路径 + 1s 一行行程打印
    void traceTick(const DogOdom &odom);

    // ============================================================
    // 启动自动标定（替代人工 mapreset）
    // 原来"启动首个有效位姿就建参考"：差分开机头几帧 yaw 还在漂，拿那一刻的
    // 读数记零位等于把整张地图转一个常量 —— 现场 refYaw 从 -120.6° 漂到
    // -171.2°，正是驱动用户去开仿真器只发一条 mapreset 的原因。
    // 这里改成一个滑动稳定窗：窗口内航向/位置极差都够小才建。
    // ============================================================
    bool   _autoCalibDone = false;      // 已建参考（本次启动只做一次）
    quint32 _autoCalibLastFrames = 0;   // 上次采样时的差分帧号（新帧才采样）
    int    _autoCalibN = 0;             // 窗口内样本数
    qint64 _autoCalibStartMs = 0;
    double _autoCalibYawBase = 0.0;     // 窗口首个样本的 yaw（±180 跨越基准）
    double _autoCalibYawMin = 0.0;      // 相对 base 的极值（rad）
    double _autoCalibYawMax = 0.0;
    double _autoCalibXMin = 0.0;
    double _autoCalibXMax = 0.0;
    double _autoCalibYMin = 0.0;
    double _autoCalibYMax = 0.0;
    qint64 _autoCalibWarnMs = 0;        // 等待超时告警节流

};

#endif  // MAIN_CONTROLLER_H
