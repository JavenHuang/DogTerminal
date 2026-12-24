#include "TerminalConfig.h"

#include <QSettings>
#include <QFileInfo>
#include <QHostAddress>

TerminalConfig::TerminalConfig()
    : terminalId(0)
    , dogSpeedLevel(2)
    , logMaxMb(20)
    , logKeep(3)
    , logLevel(QStringLiteral("debug"))
    , logConsole(QStringLiteral("warn"))
    , mqPort(5672)
    , mqRetryMs(5000)
    , stateRateHz(10)
    , heartbeatSec(1)
    , serverLinkTimeoutSec(5)
    , velocityTimeoutMs(500)
    , dogSendPort(8081)
    , dogRecvPort(8080)
    , acquireRetryCount(0)
    , acquireRetryMs(500)
    , dogHeartbeatMs(50)
    , dogTimeoutMs(5000)
    , dogHeartbeatYieldMs(200)
    , autoAcquireControl(true)
    , dogStatePrintHz(1)
    , matrixZenohEndpoint(QStringLiteral("tcp/127.0.0.1:7447"))
    , matrixZenohMode(QStringLiteral("client"))
    , matrixTopicPrefix(QStringLiteral("rt"))
    , matrixImuTopic(QStringLiteral("/imu"))
    , matrixOdomTopic(QStringLiteral("/odom"))
    , navCtrlTickMs(50)
    , navCtrlStaleStopMs(3000)
    , navDogSilenceLostMs(8000)
    , rtkEnabled(false)
    , rtkRoutingKey(QStringLiteral("la"))
    , rtkDiffId(0)
    , rtkSource(QStringLiteral("mq"))
    , rtkCenterLat(0.0)
    , rtkCenterLon(0.0)
    , rtkCenterAlt(0.0)
    , rtkSerialPort(QStringLiteral("/dev/rtk_nmea"))
    , rtkSerialBaud(115200)
    , rtkSerialDataBits(8)
    , rtkSerialStopBits(1)
    , rtkSerialParity(0)
    , rtkSerialReopenMs(2000)
    , rtkNmeaHeadingNorth(true)
    , rtkNmeaHeadingOffsetDeg(0.0)
    , rtkNmeaYSign(1)
    , rtkNmeaLog(1)
    , rtkRawLogSec(10)
    , rtkRtcmKey(QStringLiteral("rtcm"))
    , rtkRtcmAudit(1)
    , rtkStaleMs(600)
    , rtkFixMinState(3)
    , rtkRefHeadFixMin(2)
    , rtkLossStopMs(500)
    , rtkLossAbortMs(180000)
    , rtkReanchorSnapM(1.0)
    , rtkMaxJumpM(3.5)
    , rtkMaxJumpDeg(70.0)
    , rtkFixedDelaySec(0.0)
    , rtkZeroRebaseMax(2)
    , rtkAntennaX(0.0)
    , rtkAntennaY(0.0)
    , rtkYawOffsetDeg(0.0)
    , rtkAutoYawOffset(true)
    , rtkUseForPose(true)
    , rtkAutoCalib(true)
    , rtkCalibMinSamples(4)
    , rtkCalibMinPathM(0.8)
    , rtkCalibMaxRmsM(0.30)
    , rtkCalibStaticHoldMs(1500)
    , rtkCalibPointGapM(0.35)
    , rtkCalibStaticAvgFrames(9)
    , rtkCalibStaticSpreadM(0.25)
    , rtkSyncOnlyOnTask(true)
    , rtkOffsetTauSec(0.5)
    , rtkHoldMs(2000)
    , rtkYawFromRtk(true)
    , rtkOffStaticSpeed(0.03)
    , rtkOffSlowSpeed(0.2)
    , rtkOffSlowYawRateDeg(5.0)
    , rtkOffStaticTauSec(0.3)
    , rtkOffSlowTauSec(2.0)
    , rtkAutoZero(true)
    , rtkZeroHoldMs(800)
    , rtkZeroMinFrames(3)
    , rtkCalibKMin(0.90)
    , rtkCalibKMax(1.10)
    , rtkCalibAlphaMaxDeg(15.0)
    , rtkZeroFromLine(true)
    , rtkZeroLineSegM(0.6)
    , rtkZeroLineMinM(2.5)
    , rtkZeroLineSpreadDeg(2.0)
    , rtkYawBiasWarnDeg(3.0)
    , detEnabled(false)
    , detBind(QStringLiteral("0.0.0.0"))
    , detPort(5006)
    , detMaxHz(10)
    , detSkipEmpty(true)
    , detVerbose(false)
{
}

bool TerminalConfig::load(const QString &iniPath)
{
    if (!QFileInfo::exists(iniPath))
        return false;

    QSettings s(iniPath, QSettings::IniFormat);

    terminalId = static_cast<quint32>(s.value("Terminal/Id", 0).toUInt());

    // 速度档位：取得 SDK 控制权后自动下发。遥控器三档，SDK 默认停在慢速。
    {
        const QString lv = s.value("Dog/SpeedLevel", "fast").toString().trimmed().toLower();
        if (lv == QStringLiteral("slow"))
            dogSpeedLevel = 0;
        else if (lv == QStringLiteral("normal") || lv == QStringLiteral("mid"))
            dogSpeedLevel = 1;
        else if (lv == QStringLiteral("fast"))
            dogSpeedLevel = 2;
        else
        {
            const int n = lv.toInt();
            dogSpeedLevel = (n < 0) ? 0 : (n > 2 ? 2 : n);
        }
    }

    logFile    = s.value("Terminal/LogFile").toString().trimmed();
    // 多终端共用同一部署目录时，日志必须按终端号分开写：ini 里写 %id% 占位，
    // 这里替换成 Terminal/Id，避免多个进程写同一文件、滚动时互相 rename/remove。
    if (!logFile.isEmpty())
        logFile.replace(QStringLiteral("%id%"), QString::number(terminalId));
    logMaxMb   = s.value("Terminal/LogMaxMB", 20).toInt();
    logKeep    = s.value("Terminal/LogKeep", 3).toInt();
    logLevel   = s.value("Terminal/LogLevel", QStringLiteral("debug")).toString().trimmed().toLower();
    logConsole = s.value("Terminal/LogConsole", QStringLiteral("warn")).toString().trimmed().toLower();

    mqHost     = s.value("RabbitMq/Host").toString();
    mqPort     = static_cast<quint16>(s.value("RabbitMq/Port", 5672).toUInt());
    mqVhost    = s.value("RabbitMq/Vhost", "/").toString();
    mqUser     = s.value("RabbitMq/User", "guest").toString();
    mqPassword = s.value("RabbitMq/Password", "guest").toString();
    mqExchange = s.value("RabbitMq/Exchange", "kdiss.dog").toString();
    mqRetryMs  = s.value("RabbitMq/RetryMs", 5000).toInt();

    stateRateHz          = s.value("Report/StateRateHz", 10).toInt();
    heartbeatSec         = s.value("Report/HeartbeatSec", 1).toInt();
    serverLinkTimeoutSec = s.value("Report/ServerLinkTimeoutSec", 5).toInt();
    velocityTimeoutMs    = s.value("Report/VelocityTimeoutMs", 500).toInt();

    // 南向驱动选择：udp=自实现 UDP+JSON；sdk=官方 libzsibot；matrix=MATRiX 仿真（Zenoh）
    dogDriver          = s.value("Dog/Driver", "udp").toString().trimmed().toLower();
    dogIp              = s.value("Dog/Ip").toString();
    // matrix 驱动默认端口与 udp/sdk 不同，这里按 Driver 给合理默认
    if (dogDriver == QStringLiteral("matrix")) {
        dogSendPort    = static_cast<quint16>(s.value("Dog/SendPort", 7447).toUInt());
        dogRecvPort    = static_cast<quint16>(s.value("Dog/RecvPort", 7447).toUInt());
    } else {
        dogSendPort    = static_cast<quint16>(s.value("Dog/SendPort", 8081).toUInt());
        dogRecvPort    = static_cast<quint16>(s.value("Dog/RecvPort", 8080).toUInt());
    }
    dogRole            = s.value("Dog/Role", "sdk").toString();
    // 心跳角色：留空=沿用 Role；设为 remote 后心跳不再周期声明 sdk 身份
    dogHeartbeatRole   = s.value("Dog/HeartbeatRole", "").toString().trimmed();
    dogHeartbeatMs     = s.value("Dog/HeartbeatMs", 50).toInt();
    dogTimeoutMs       = s.value("Dog/TimeoutMs", 5000).toInt();
    dogHeartbeatYieldMs = qBound(0, s.value("Dog/HeartbeatYieldMs", 200).toInt(), 2000);
    autoAcquireControl = s.value("Dog/AutoAcquireControl", true).toBool();
    // 启动时申请一次控制权；RetryCount=0 表示之后不再重复申请
    acquireRetryCount  = qBound(0, s.value("Dog/AcquireRetryCount", 0).toInt(), 1000);
    acquireRetryMs     = qBound(50, s.value("Dog/AcquireRetryMs", 500).toInt(), 60000);
    // 链路自愈：状态包中断（狗端 stop pushing）时按该周期重发申请控制权。
    // 0 = 关闭。狗端只向"会话持有者"推状态，遥控器接管/狗端看门狗重置后
    // 终端必须重新握手才能恢复状态流，这就是"遥控器点一下就好使"的原因。
    dogAutoRecoverMs  = qBound(0, s.value("Dog/AutoRecoverMs", 0).toInt(), 60000);
    dogAutoRecoverMax = qBound(0, s.value("Dog/AutoRecoverMax", 20).toInt(), 1000);
    // 真狗联调时用于在终端控制台观察姿态与方向，默认1Hz；设为0可关闭
    dogStatePrintHz    = qBound(0, s.value("Dog/PrintStateHz", 1).toInt(), 20);

    // MATRiX 仿真专属
    matrixZenohEndpoint = s.value("Matrix/ZenohEndpoint", "tcp/127.0.0.1:7447").toString();
    matrixZenohMode     = s.value("Matrix/ZenohMode", "client").toString();
    matrixTopicPrefix   = s.value("Matrix/TopicPrefix", "rt").toString();
    matrixImuTopic      = s.value("Matrix/ImuTopic", "/imu").toString();
    matrixOdomTopic     = s.value("Matrix/OdomTopic", "/odom").toString();

    // ---- 地图坐标：局部坐标 ↔ 本地地图坐标 ----
    // 地图约定：+x 正东 +y 正南，朝向角 0=正东、顺时针为正
    mapParams.enabled       = s.value("Map/Enabled", false).toBool();
    // 服务端下发坐标口径：
    //   geo（默认，2026-12-09 现场定案）= 经纬度，x=经度 y=纬度，需要 CenterLat/Lon 换算；
    //   map   = 地图米制（x 东 y 南，差分切平面），需要 toLocal 反变换；
    //   local = 与狗 odom 同系，直接给导航、不反变换（仅当 UIEDC 改用局部位姿下发时才设）。
    {
        const QString coord =
            s.value("Map/ServerCoord", QStringLiteral("geo")).toString().trimmed();
        mapServerCoordGeo = (coord.compare(QStringLiteral("geo"), Qt::CaseInsensitive) == 0
                             || coord.compare(QStringLiteral("经纬度"), Qt::CaseInsensitive) == 0
                             || coord.compare(QStringLiteral("geodetic"), Qt::CaseInsensitive) == 0);
        mapParams.serverLocalCoord =
            (coord.compare(QStringLiteral("local"), Qt::CaseInsensitive) == 0);
    }
    mapParams.originX       = s.value("Map/OriginX", 0.0).toDouble();
    mapParams.originY       = s.value("Map/OriginY", 0.0).toDouble();
    mapParams.autoReference = s.value("Map/AutoReference", true).toBool();
    mapParams.jumpCompensate = s.value("Map/JumpCompensate", false).toBool();
    // 参考未建立时是否拒绝任务（默认 true）。见 TerminalConfig.h 的说明。
    mapRequireReference = s.value("Map/RequireReference", true).toBool();
    mapParams.scaleMin      = s.value("Map/ScaleMin", 0.7).toDouble();
    mapParams.scaleMax      = s.value("Map/ScaleMax", 1.3).toDouble();
    mapParams.maxHeadingErrRad = s.value("Map/MaxHeadingErrDeg", 15.0).toDouble()
                                    * 3.14159265358979323846 / 180.0;
    mapParams.coarseHeadingErrRad = s.value("Map/CoarseHeadingErrDeg", 40.0).toDouble()
                                        * 3.14159265358979323846 / 180.0;
    if (mapParams.coarseHeadingErrRad < mapParams.maxHeadingErrRad)
        mapParams.coarseHeadingErrRad = mapParams.maxHeadingErrRad;
    mapParams.minLineDist   = s.value("Map/MinLineDist", 1.0).toDouble();
    if (mapParams.scaleMax < mapParams.scaleMin)
        mapParams.scaleMax = mapParams.scaleMin;
    if (mapParams.scaleMin <= 0.0)
        mapParams.scaleMin = 0.1;
    if (mapParams.minLineDist < 0.1)
        mapParams.minLineDist = 0.1;

    // 位姿质量：yaw 稳定化（零偏在线估计 + 静止锁 + 跳变抑制）
    yawStabilize  = s.value("Pose/YawStabilize", true).toBool();
    staticLockSec = s.value("Pose/StaticLockSec", 2.0).toDouble();
    yawJumpDeg    = s.value("Pose/YawJumpDeg", 15.0).toDouble();
    poseMaxGapSec = s.value("Pose/MaxFrameGapSec", 3.0).toDouble();
    poseDispAssist = s.value("Pose/DispHdgAssist", true).toBool();
    poseExternalYawRef = s.value("Pose/ExternalYawRef", true).toBool();
    poseExtRejectPersistN = qBound(0, s.value("Pose/ExtRejectPersistN", 6).toInt(), 100);
    poseRawYawHold  = s.value("Pose/RawYawHoldOnJump", true).toBool();
    poseDispMinDist = s.value("Pose/DispHdgMinDist", 0.8).toDouble();
    poseDispMinSpeed = s.value("Pose/DispHdgMinSpeed", 0.12).toDouble();
    poseDispCorrectDeg = s.value("Pose/DispHdgCorrectDeg", 15.0).toDouble();
    poseDispReanchorDeg = s.value("Pose/DispHdgReanchorDeg", 45.0).toDouble();
    // 原始模式：位置/朝向全部直通狗体上报值，关闭一切"识别 + 补偿"
    poseRawOdom = s.value("Pose/RawOdom", false).toBool();
    // ---- 位置源：dr = 抗跳变死推算（推荐） / odom = 原始 position 直通 ----
    // 狗端 odom 会整体重置（run9 实测 8 次 0.63~3.12m 单帧跳变，包间隔仅 8~11ms），
    // 跳变进导航会让 Pure Pursuit 的方位角瞬间变几十度 → 原地画圈。
    {
        const QString src = s.value("Pose/PosSource", QStringLiteral("dr"))
                                .toString().trimmed().toLower();
        posePosSourceDr = (src != QStringLiteral("odom"));
        poseDrJumpK    = qBound(1.0, s.value("Pose/DrJumpK", 3.0).toDouble(), 20.0);
        poseDrJumpMinM = qBound(0.02, s.value("Pose/DrJumpMinM", 0.10).toDouble(), 2.0);
        // 原始模式必须同时直通位置，否则"原始"只对朝向生效、位置还走死推算
        if (poseRawOdom)
            posePosSourceDr = false;
    }
    if (staticLockSec < 0.0)
        staticLockSec = 0.0;
    if (yawJumpDeg < 1.0)
        yawJumpDeg = 1.0;
    if (poseMaxGapSec < 0.2)
        poseMaxGapSec = 0.2;
    if (poseDispMinDist < 0.2)
        poseDispMinDist = 0.2;
    if (poseDispMinSpeed < 0.02)
        poseDispMinSpeed = 0.02;
    if (poseDispCorrectDeg < 2.0)
        poseDispCorrectDeg = 2.0;
    if (poseDispReanchorDeg <= poseDispCorrectDeg)
        poseDispReanchorDeg = poseDispCorrectDeg + 5.0;

    // 速度策略：0=Cruise 匀速硬切，1=Profile 三段式（加速度+收油衰减）
    {
        const int mode = s.value("Nav/SpeedMode", 0).toInt();
        navParams.speedMode = (mode == 1)
                                  ? Navigator::SpeedMode_Profile
                                  : Navigator::SpeedMode_Cruise;
    }
    navParams.headingToleranceRad  = s.value("Nav/HeadingToleranceDeg", 20.0).toDouble() * 3.14159265358979323846 / 180.0;
    navParams.reAlignThresholdRad  = s.value("Nav/ReAlignThresholdDeg", 30.0).toDouble() * 3.14159265358979323846 / 180.0;
    navParams.kpAlign              = s.value("Nav/KpAlign", 1.5).toDouble();
    // 转向D项：用 yawRate 阻尼抑制真狗停转惯性过冲
    navParams.kdAlign              = s.value("Nav/KdAlign", 0.4).toDouble();
    // 接近对准容差时的转向减速带
    navParams.alignSlowBandRad     = s.value("Nav/AlignSlowBandDeg", 25.0).toDouble()
                                        * 3.14159265358979323846 / 180.0;
    navParams.alignSlowMaxTurnRate = s.value("Nav/AlignSlowMaxTurnRate", 0.4).toDouble();
    navParams.kpHoldYaw            = s.value("Nav/KpHoldYaw", 1.0).toDouble();
    // 简单版(SteeringMode=2)的航向延迟补偿：控制用 yaw + yawRate×本值。
    // 差分/状态反馈比狗体晚约 1s，对准时 40°/s 会冲过目标 37°（12-04 实测
    // 89.7° 的段方向冲到 127.4°），补偿后控制器能提前收油。
    navParams.ctrlLeadSec          = qBound(0.0, s.value("Nav/CtrlLeadSec", 0.70).toDouble(), 1.5);
    navParams.kpVel                = s.value("Nav/KpVel", 0.2).toDouble();
    navParams.maxTurnRate          = s.value("Nav/MaxTurnRate", 1.2).toDouble();
    // PP 专用转向角速度上限：与 MaxTurnRate 分开。MaxTurnRate 供原地对准/旋转
    // （需要大转向），PP 直线段只要小修正；用大限速会与腿足惯性形成极限环。
    navParams.ppTurnRateMax        = qBound(0.05, s.value("Nav/PpTurnRateMax", 0.35).toDouble(), 2.0);
    // PathLegMode 直行段航向 PD 限速：与 ppTurnRateMax 解耦，固定段方向只纠偏不需要大上限
    navParams.legYawHoldMaxTurnRate = qBound(0.05, s.value("Nav/LegYawHoldMaxTurnRate", 0.35).toDouble(), 2.0);
    // 转向指令每帧最大增量（0=关闭）
    navParams.joyTurnRateLimit     = qBound(0.0, s.value("Nav/JoyTurnRateLimit", 0.10).toDouble(), 1.0);
    navParams.maxLinearSpeed       = s.value("Nav/MaxLinearSpeed", 0.8).toDouble();
    navParams.joyLinearScale       = s.value("Nav/JoyLinearScale", 1.0).toDouble();
    // 下发线速度轴的单位语义：true=m/s（狗端 SetRemote 直接吃速度），false=归一化摇杆
    navParams.joyCmdIsMps          = s.value("Nav/JoyCmdIsMps", true).toBool();
    // 满摇杆对应的实测线速度（m/s）：m/s 指令换算成狗端归一化摇杆量的分母。
    // 必须按"当前档位"填 —— normal≈1.4、fast≈2.0。填错就整条速度链按比例偏。
    navParams.fullStickMps         = s.value("Dog/FullStickMps", 1.4).toDouble();
    if (navParams.fullStickMps < 0.5) navParams.fullStickMps = 1.4;
    if (navParams.fullStickMps > 3.0) navParams.fullStickMps = 3.0;
    navParams.joyTurnScale         = s.value("Nav/JoyTurnScale", 1.5).toDouble();
    // 默认禁止倒退：目标在侧后方时先转向再前进（不允许倒车接近）
    navParams.allowBackward        = s.value("Nav/AllowBackward", false).toBool();
    // MATRiX 下 walk 需 forward≠0 才执行转向，对准阶段的最小前进速度
    navParams.alignCreepSpeed      = s.value("Nav/AlignCreepSpeed", 0.25).toDouble();
    // 对准段是否走"纯原地转"（转起来后 forward 归零，只留起转脉冲）
    navParams.alignPureRotate       = s.value("Nav/AlignPureRotate", true).toBool();
    // 直行自转抑制：指令没让转、狗却在转时按 -k·yawRate 补反舵（0=关闭）
    navParams.spinDampK             = qBound(0.0, s.value("Nav/SpinDampK", 0.6).toDouble(), 5.0);
    // 停转预测提前量（s）：原地旋转 P 项输入用 remaining − yawRate×lead。
    // 0 = 关闭；位姿 1Hz 时可调到 0.8。
    navParams.rotateStopLeadSec     = qBound(0.0, s.value("Nav/RotateStopLeadSec", 0.30).toDouble(), 2.0);
    // MATRiX/UE 摇杆轴死区补偿：|axis| < 0.2 的输入会被仿真器丢弃
    navParams.minAxisOut           = s.value("Nav/MinAxisOut", 0.22).toDouble();
    navParams.minAxisOutTurn       = s.value("Nav/MinAxisOutTurn", 0.06).toDouble();
    if (navParams.minAxisOutTurn > navParams.minAxisOut)
        navParams.minAxisOutTurn = navParams.minAxisOut;
    navParams.rotateCreepFwd       = s.value("Nav/RotateCreepFwd", 0.25).toDouble();
    if (navParams.rotateCreepFwd < 0.0)
        navParams.rotateCreepFwd = 0.0;
    navParams.rotateToleranceMaxDeg = s.value("Nav/RotateToleranceMaxDeg", 3.0).toDouble();
    if (navParams.rotateToleranceMaxDeg <= 0.0)
        navParams.rotateToleranceMaxDeg = 0.0;
    // 原地转向"起转舵量下限"：腿足静止摩擦大，0.06 舵量实测原地不动，
    // 剩余角还大、狗又没转起来时抬到这个量级（0=关闭该补偿）
    navParams.rotateKickJoy = qBound(0.0,
        s.value("Nav/RotateKickJoy", 0.55).toDouble(), 1.0);
    navParams.rotateKickBandDeg = qBound(0.0,
        s.value("Nav/RotateKickBandDeg", 4.0).toDouble(), 30.0);
    // 旋转专用换算系数：服务端 RotateCmd 常给 maxTurnRate=0.8，用全局 joyTurnScale
    // 换算只有 0.727 舵量，比遥控器满舵小一档 → 现场"原地不动只有狗头扭动"
    navParams.rotateTurnScale = qBound(0.3,
        s.value("Nav/RotateTurnScale", 0.80).toDouble(), 2.0);
    // 转起来之后的维持前进量，必须高于 SetRemote 的 0.2 丢弃门限
    navParams.rotateCreepHoldFwd = qBound(0.0,
        s.value("Nav/RotateCreepHoldFwd", 0.22).toDouble(), 1.0);
    // 起步转正：任务开始时朝向偏差超过该角度先原地转正，再交给 Pure Pursuit。
    // 服务端逐点下发（每段 2 点），不转正就会每段斜着冲出去，整条路线画弓。
    navParams.alignStartToleranceDeg = s.value("Nav/AlignStartToleranceDeg", 8.0).toDouble();
    if (navParams.alignStartToleranceDeg < 0.0)
        navParams.alignStartToleranceDeg = 0.0;
    navParams.alignStartTimeoutMs = s.value("Nav/AlignStartTimeoutMs", 6000).toLongLong();
    if (navParams.alignStartTimeoutMs < 0)
        navParams.alignStartTimeoutMs = 0;
    navParams.startupIgnoreMs      = s.value("Nav/StartupIgnoreMs", 5000).toLongLong();
    if (navParams.startupIgnoreMs < 0)
        navParams.startupIgnoreMs = 0;
    // 收油段 + 抗振荡（两种速度模式都强制启用收油衰减，防快速巡航过冲）
    navParams.minCreepSpeed        = s.value("Nav/MinCreepSpeed", 0.25).toDouble();
    navParams.stopBodyVxDeadzone   = s.value("Nav/StopBodyVxDeadzone", 0.05).toDouble();
    navParams.arriveRadiusDefault  = s.value("Nav/ArriveRadiusDefault", 0.40).toDouble();
    navParams.arriveRadiusMax      = s.value("Nav/ArriveRadiusMax", 0.50).toDouble();
    if (navParams.arriveRadiusMax > 0.0
        && navParams.arriveRadiusMax < navParams.arriveRadiusDefault)
        navParams.arriveRadiusMax = navParams.arriveRadiusDefault;
    navParams.arriveLeadSec        = s.value("Nav/ArriveLeadSec", 1.0).toDouble();
    if (navParams.arriveLeadSec < 0.0)
        navParams.arriveLeadSec = 0.0;
    navParams.holdYawOutDeadzoneRad = s.value("Nav/HoldYawOutDeadzoneDeg", 5.0).toDouble()
                                        * 3.14159265358979323846 / 180.0;
    // Profile 模式专用（Cruise 模式忽略这两个参数）
    navParams.maxAccel             = s.value("Nav/MaxAccel", 1.0).toDouble();
    navParams.maxDecel             = s.value("Nav/MaxDecel", 2.0).toDouble();

    // ---- 转向律：2=SimpleLeg（段首转正→直走，简单版）1=PurePursuit 0=AlignThenGo ----
    {
        const int sm = s.value("Nav/SteeringMode", 2).toInt();
        navParams.steeringMode = (sm == 2) ? Navigator::Steering_SimpleLeg
                               : (sm == 1) ? Navigator::Steering_PurePursuit
                                           : Navigator::Steering_AlignThenGo;
    }
    navParams.ppLookaheadMin = s.value("Nav/PpLookaheadMin", 1.5).toDouble();
    navParams.ppLookaheadMax = s.value("Nav/PpLookaheadMax", 2.4).toDouble();
    navParams.ppLookaheadK   = s.value("Nav/PpLookaheadK", 0.70).toDouble();
    navParams.yawLpfTau      = s.value("Nav/YawLpfTau", 0.20).toDouble();
    if (navParams.yawLpfTau < 0.0)
        navParams.yawLpfTau = 0.0;
    navParams.ppYawDamp      = s.value("Nav/PpYawDamp", 0.0).toDouble();
    if (navParams.ppYawDamp < 0.0) navParams.ppYawDamp = 0.0;

    // 横向偏差项（Stanley）：0 = 关闭 Pure Pursuit 的横距纠偏
    navParams.kCte           = qBound(0.0, s.value("Nav/KCte", 0.35).toDouble(), 3.0);
    navParams.cteMaxM        = qBound(0.2, s.value("Nav/CteMaxM", 1.0).toDouble(), 5.0);
    // 换点停车转正阈值：两段路径夹角超过该值（接近掉头）才停一次转正再继续；
    // 低于该值不停车直接切。默认 120°——矩形直角 90° 不停车。
    navParams.pathTurnStopRad = s.value("Nav/PathTurnStopDeg", 45.0).toDouble()
                                  * 3.14159265358979323846 / 180.0;
    if (navParams.pathTurnStopRad < 0.0)
        navParams.pathTurnStopRad = 0.0;

    // ---- 分段直线模式（整段路径专用，2026-12-01）----
    // 每段：段首原地用陀螺对准 → 开环速度直行 → 差分位置只做横距慢修正
    navParams.pathLegMode    = s.value("Nav/PathLegMode", 1).toInt() != 0;
    navParams.legAlignTolRad = qBound(0.5, s.value("Nav/LegAlignTolDeg", 3.0).toDouble(),
                                      179.0) * 3.14159265358979323846 / 180.0;
    // ---- 边走边转（2026-12-04）----
    // 两道"停车转正"的闸：LegAlignTolDeg（段首）与 MoveTurnStopDeg（直行中）。
    // 都放到 >90° 就是"过弯不站住、走弧线转过去"；180°掉头建议仍留一道闸。
    navParams.moveTurnStopRad = qBound(10.0, s.value("Nav/MoveTurnStopDeg", 35.0).toDouble(),
                                       179.0) * 3.14159265358979323846 / 180.0;
    navParams.moveTurnCapRad  = qBound(0.05, s.value("Nav/MoveTurnCapRad", 0.35).toDouble(), 1.20);
    // 拐角限速：离当前航点 CornerSlowDist 内、且下一步要拐 > CornerSlowDeg，
    // 速度压到 CornerSlowSpeed。不压速就会以大半径切角（v/ω：1.4m/s÷0.7rad/s=2m）。
    navParams.cornerSlowRad   = qBound(0.0, s.value("Nav/CornerSlowDeg", 180.0).toDouble(),
                                       180.0) * 3.14159265358979323846 / 180.0;
    navParams.cornerSlowMps   = qBound(0.0, s.value("Nav/CornerSlowSpeed", 0.45).toDouble(), 2.0);
    navParams.cornerSlowDistM = qBound(0.2, s.value("Nav/CornerSlowDist", 1.2).toDouble(), 6.0);
    navParams.legCteGain     = qBound(0.0, s.value("Nav/LegCteGain", 0.5).toDouble(), 3.0);
    navParams.legCteMaxRad   = qBound(0.0, s.value("Nav/LegCteMaxDeg", 5.0).toDouble(),
                                      45.0) * 3.14159265358979323846 / 180.0;
    navParams.legCteKi       = qBound(0.0, s.value("Nav/LegCteKi", 0.08).toDouble(), 1.0);
    navParams.legCteIntMaxRad = qBound(0.0, s.value("Nav/LegCteIntMaxDeg", 2.0).toDouble(),
                                       20.0) * 3.14159265358979323846 / 180.0;
    // 偏航角补偿：β = 实测航迹角 − 体轴航向。不补偿时"体轴对准了但只发前进
    // 会斜着走/绕圈"；补偿后体轴故意偏 −β，让实际前进方向对准路径。
    navParams.legCrabComp    = s.value("Nav/LegCrabComp", true).toBool();
    navParams.legCrabMaxRad  = qBound(0.0, s.value("Nav/LegCrabMaxDeg", 20.0).toDouble(),
                                      40.0) * 3.14159265358979323846 / 180.0;
    // 【2026-12-22】直行用航迹角反馈（默认开）：不再追被步态摆动带跑的体轴航向
    navParams.straightUseCourse = s.value("Nav/StraightUseCourse", true).toBool();
    navParams.alignMaxDriftM    = qBound(0.0, s.value("Nav/AlignMaxDriftM", 0.35).toDouble(),
                                         2.0);
    navParams.legNearSlowM   = qBound(0.0, s.value("Nav/LegNearSlowM", 2.0).toDouble(), 20.0);
    navParams.legNearSpeedMps = qBound(0.0, s.value("Nav/LegNearSpeedMps", 0.5).toDouble(),
                                       5.0);

    // 原地空转脱困（Pure Pursuit 专用）：检测到"在转但在走"却没有实际位移时，
    // 前进量归零、先原地把朝向拧过来，避免原地画圈
    navParams.ppStuckSec     = s.value("Nav/PpStuckSec", 4.0).toDouble();
    navParams.ppStuckTurnMin = s.value("Nav/PpStuckTurnMin", 0.30).toDouble();
    navParams.ppStuckFwdMin  = s.value("Nav/PpStuckFwdMin", 0.25).toDouble();
    navParams.ppStuckVxMax   = s.value("Nav/PpStuckVxMax", 0.08).toDouble();
    navParams.ppStuckExitDeg = s.value("Nav/PpStuckExitDeg", 25.0).toDouble();
    // 前视距离必须 > 到达半径，否则接近目标时曲率计算病态（原地打摆）
    if (navParams.ppLookaheadMin < 0.2) navParams.ppLookaheadMin = 0.2;
    if (navParams.ppLookaheadMax < navParams.ppLookaheadMin)
        navParams.ppLookaheadMax = navParams.ppLookaheadMin;

    // ---- 速度闭环：摇杆归一化值 → 实际 m/s 的自适应增益 ----
    navParams.joyGainAdaptEnable = s.value("Nav/JoyGainAdaptEnable", true).toBool();
    navParams.joyGainMin         = s.value("Nav/JoyGainMin", 0.3).toDouble();
    navParams.joyGainMax         = s.value("Nav/JoyGainMax", 3.0).toDouble();
    navParams.joyGainTau         = s.value("Nav/JoyGainTau", 0.05).toDouble();
    if (navParams.joyGainMax < navParams.joyGainMin)
        navParams.joyGainMax = navParams.joyGainMin;

    // 输出限幅 / 单一控制（默认关闭：允许前后与转向同时输出）
    // JoyMaxOut=0.75 单轴输出上限（默认）；1.00 → 不限幅
    navParams.joyMaxOut        = s.value("Nav/JoyMaxOut", 0.75).toDouble();
    navParams.joySingleControl = s.value("Nav/JoySingleControl", false).toBool();
    if (navParams.joyMaxOut < 0.10) navParams.joyMaxOut = 0.10;
    if (navParams.joyMaxOut > 1.00) navParams.joyMaxOut = 1.00;

    // 诊断日志：5Hz 的 [NvDbg]/[NvRot] 行，默认关闭（排查航向时置 true）
    navParams.debugLog = s.value("Nav/DebugLog", false).toBool();

    // ---- 控制节拍：与状态包到达率解耦（默认 20 Hz）----
    // 下限 10ms(100Hz) 防止误配拖垮 UDP 下发；上限 200ms 仍远快于狗端死手
    navCtrlTickMs      = qBound(10, s.value("Nav/CtrlTickMs", 50).toInt(), 200);
    // 状态包中断超过该值即判"降级"：不再采信狗端速度量，但导航本身继续（0=不限制）
    navCtrlStaleStopMs = qBound(0, s.value("Nav/CtrlStaleStopMs", 3000).toInt(), 30000);
    // 降级后还允许盲走多久才算硬失联（0=只要差分还在就一直走）
    navDogSilenceLostMs = qBound(0, s.value("Nav/DogSilenceLostMs", 8000).toInt(), 60000);

    // ---- 差分(RTK)绝对位姿：第一阶段只观测，不接管控制 ----
    // 服务器约 200ms 下发一帧本地 ENU 位置与真航向，终端只做换算与比对。
    rtkEnabled      = s.value("Rtk/Enabled", false).toBool();
    rtkRoutingKey   = s.value("Rtk/RoutingKey", QStringLiteral("la")).toString().trimmed();
    if (rtkRoutingKey.isEmpty())
        rtkRoutingKey = QStringLiteral("la");
    rtkDiffId       = static_cast<qint32>(s.value("Rtk/DiffId", 0).toInt());
    // ---- 来源与中心点（2026-12-07）----
    // 只认 mq/serial 两个值；写错按 mq 处理并告警，避免现场一个拼写错误变成"完全收不到差分"。
    rtkSource = s.value("Rtk/Source", QStringLiteral("mq")).toString().trimmed().toLower();
    if (rtkSource != QStringLiteral("serial"))
    {
        if (!rtkSource.isEmpty() && rtkSource != QStringLiteral("mq"))
            qWarning().noquote() << QStringLiteral("[Rtk] Source=%1 无法识别，按 mq 处理").arg(rtkSource);
        rtkSource = QStringLiteral("mq");
    }
    rtkCenterLat = qBound(-89.9, s.value("Rtk/CenterLat", 0.0).toDouble(), 89.9);
    rtkCenterLon = qBound(-180.0, s.value("Rtk/CenterLon", 0.0).toDouble(), 180.0);
    rtkCenterAlt = s.value("Rtk/CenterAlt", 0.0).toDouble();
    rtkSerialPort = s.value("Rtk/Port", QStringLiteral("/dev/rtk_nmea")).toString().trimmed();
    rtkSerialBaud = qBound(1200, s.value("Rtk/Baud", 115200).toInt(), 4000000);
    rtkSerialDataBits = qBound(5, s.value("Rtk/DataBits", 8).toInt(), 8);
    rtkSerialStopBits = (s.value("Rtk/StopBits", 1).toInt() == 2) ? 2 : 1;
    rtkSerialParity = qBound(0, s.value("Rtk/Parity", 0).toInt(), 2);
    rtkSerialReopenMs = qBound(200, s.value("Rtk/ReopenMs", 2000).toInt(), 60000);
    rtkNmeaHeadingNorth = s.value("Rtk/NmeaHeadingNorth", true).toBool();
    rtkNmeaHeadingOffsetDeg = qBound(-180.0, s.value("Rtk/NmeaHeadingOffsetDeg", 0.0).toDouble(), 180.0);
    // Y 轴极性：只认 ±1，其它值一律按北正处理（现场口径：地图 y 朝北，n 取反）
    rtkNmeaYSign = (s.value("Rtk/NmeaYSign", 1).toInt() < 0) ? -1 : 1;
    // 原始帧日志：none/ksxt/all/raw 或 0/1/2/3，未知值按 ksxt 处理
    //   raw(3) = 每帧原样打完整 NMEA 整句（含校验和），**不打** [NmeaF] 字段视图。
    //   这条是给人自己看/自己拿脚本解析用的：不加工、不节流、不改字段顺序。
    {
        const QString v = s.value("Rtk/NmeaLog", QStringLiteral("ksxt")).toString().trimmed().toLower();
        if (v == QStringLiteral("none") || v == QStringLiteral("0"))
            rtkNmeaLog = 0;
        else if (v == QStringLiteral("all") || v == QStringLiteral("2"))
            rtkNmeaLog = 2;
        else if (v == QStringLiteral("raw") || v == QStringLiteral("3"))
            rtkNmeaLog = 3;
        else
            rtkNmeaLog = 1;
    }
    rtkRtcmKey = s.value("Rtk/RtcmKey", QStringLiteral("rtcm")).toString().trimmed();
    // 空串表示明确不要；“None” 也当不要，避免 ini 里写 None 被当成路由键去绑定
    if (rtkRtcmKey.compare(QStringLiteral("none"), Qt::CaseInsensitive) == 0)
        rtkRtcmKey.clear();
    // RTCM 下行字节体检：默认开（只读，不改字节）。
    // 2026-12-18：接收机报 CRC 过不去，先让终端自己出证据，再决定往哪一头查。
    rtkRtcmAudit    = (s.value("Rtk/RtcmAudit", 1).toInt() != 0) ? 1 : 0;
    // 5 帧(1s)内无新帧即判为断流；下限 200ms，避免误配置成"每帧都判断"
    rtkStaleMs      = qBound(200, s.value("Rtk/StaleMs", 600).toInt(), 5000);
    // 移动类任务的定位解门槛：0 关闭 / 2 浮点及以上 / 3 仅固定（默认最严格）
    rtkFixMinState  = qBound(0, s.value("Rtk/FixMinState", 3).toInt(), 3);
    // 建参考/重锚时对"定向解"的最低要求：2 浮点及以上 / 3 仅固定（默认 2）/
    // 0 或 1 = 不看定向（只要定位解达标）。定向是双天线自己的一套解，
    // 现场若长期停在 1（单点定向），可以放宽到 0 先跑起来，但航向会偏。
    rtkRefHeadFixMin = qBound(0, s.value("Rtk/RefHeadFixMin", 2).toInt(), 3);
    rtkLossStopMs   = qBound(0, s.value("Rtk/LossStopMs", 500).toInt(), 5000);
    // 掉固定停车等待的上限：默认 3 分钟，最长 30 分钟，0 = 不自动中止
    {
        const int v = s.value("Rtk/LossAbortMs", 180000).toInt();
        rtkLossAbortMs = (v <= 0) ? 0 : qBound(5000, v, 1800000);
    }
    // 断流重锚时"位姿 vs 差分"差多少就强制钉回真值（默认 1.0m，0 = 关闭）
    rtkReanchorSnapM = qBound(0.0, s.value("Rtk/ReanchorSnapM", 1.0).toDouble(), 20.0);
    // 原始整句回显周期：0=只打启动 3 句，上限 60s（再长就失去"看变化过程"的意义）
    rtkRawLogSec    = qBound(0, s.value("Rtk/RawLogSec", 10).toInt(), 60);
    rtkMaxJumpM     = qBound(0.2, s.value("Rtk/MaxJumpM", 3.5).toDouble(), 20.0);
    rtkMaxJumpDeg   = qBound(5.0, s.value("Rtk/MaxJumpDeg", 70.0).toDouble(), 179.0);
    rtkFixedDelaySec = qBound(0.0, s.value("Rtk/DelaySec", 0.0).toDouble(), 5.0);
    rtkZeroRebaseMax = qBound(-1, s.value("Rtk/ZeroRebaseMax", 2).toInt(), 100);
    rtkAntennaX     = qBound(-2.0, s.value("Rtk/AntennaOffsetX", 0.0).toDouble(), 2.0);
    rtkAntennaY     = qBound(-2.0, s.value("Rtk/AntennaOffsetY", 0.0).toDouble(), 2.0);
    rtkYawOffsetDeg = qBound(-180.0, s.value("Rtk/YawOffsetDeg", 0.0).toDouble(), 180.0);
    // 默认开：启动静止窗口自动解"狗朝东时差分报多少"，把 YawOffsetDeg 算出来，
    // 现场只需把狗摆朝东，不用再手改 ini（安装角变了也能自己跟上）。
    rtkAutoYawOffset = s.value("Rtk/AutoYawOffset", true).toBool();
    rtkCheckEastAtBoot = s.value("Rtk/CheckEastAtBoot", rtkAutoYawOffset).toBool();

    // ---- 融合位姿源与在线标定（第二阶段）----
    rtkUseForPose    = s.value("Rtk/UseForPose", true).toBool();
    rtkAutoCalib     = s.value("Rtk/AutoCalib", true).toBool();
    // 标定只用"静止锚点"：狗停稳一次算一个点，需要 4 个分散在不同位置的点
    // 才解 k 与 α（原地重复停不算新点）。旧键 CalibMinSamples 兼容读取。
    rtkCalibMinSamples = qBound(3, s.value("Rtk/CalibMinPoints",
                                           s.value("Rtk/CalibMinSamples", 4)).toInt(), 200);
    rtkCalibMinPathM = qBound(0.2, s.value("Rtk/CalibMinPathM", 0.8).toDouble(), 50.0);
    // 差分量化下限：格点约 0.61×0.42m，单点量化 RMS 下限 √((0.61²+0.42²)/12)≈0.21m，
    // 所以 0.12 的旧默认在数学上不可能达到，解永远被拒。放宽到 0.30。
    rtkCalibMaxRmsM  = qBound(0.02, s.value("Rtk/CalibMaxRmsM", 0.30).toDouble(), 1.0);
    rtkCalibStaticHoldMs = qBound(300, s.value("Rtk/CalibStaticHoldMs", 1500).toInt(), 20000);
    rtkCalibPointGapM = qBound(0.05, s.value("Rtk/CalibPointGapM", 0.35).toDouble(), 5.0);
    rtkCalibStaticAvgFrames = qBound(1, s.value("Rtk/CalibStaticAvgFrames", 9).toInt(), 61);
    rtkCalibStaticSpreadM = qBound(0.0, s.value("Rtk/CalibStaticSpreadM", 0.25).toDouble(), 2.0);
    rtkSyncOnlyOnTask = s.value("Rtk/SyncOnlyOnTask", true).toBool();
    rtkOffsetTauSec  = qBound(0.05, s.value("Rtk/OffsetTauSec", 0.5).toDouble(), 5.0);
    rtkHoldMs        = qBound(200, s.value("Rtk/HoldMs", 2000).toInt(), 30000);
    // 服务端只给位置、航向恒为 0 时置 false：朝向只走里程计 + 位置标定转角
    rtkYawFromRtk     = s.value("Rtk/YawFromRtk", true).toBool();
    // 静止门控：差分 5Hz、滞后 0.2~0.5s，运动中一律不信（冻结 offset）
    rtkOffStaticSpeed    = qBound(0.0, s.value("Rtk/OffStaticSpeed", 0.03).toDouble(), 1.0);
    rtkOffSlowSpeed      = qBound(0.0, s.value("Rtk/OffSlowSpeed", 0.2).toDouble(), 2.0);
    rtkOffSlowYawRateDeg = qBound(0.5, s.value("Rtk/OffSlowYawRateDeg", 5.0).toDouble(), 180.0);
    rtkOffStaticTauSec   = qBound(0.05, s.value("Rtk/OffStaticTauSec", 0.3).toDouble(), 5.0);
    rtkOffSlowTauSec     = qBound(0.2, s.value("Rtk/OffSlowTauSec", 2.0).toDouble(), 20.0);

    // 差分航向零位 b：会话量，每次"建参考"重取；只存内存，不进 ini
    rtkAutoZero        = s.value("Rtk/ZeroAuto", true).toBool();
    rtkZeroHoldMs      = qBound(100, s.value("Rtk/ZeroHoldMs", 800).toInt(), 10000);
    rtkZeroMinFrames   = qBound(1, s.value("Rtk/ZeroMinFrames", 3).toInt(), 50);
    // 停点标定的合理性判据：k 应≈1、α 应≈0，越界不采用（提示回查 mapcalib）
    rtkCalibKMin       = qBound(0.50, s.value("Rtk/CalibKMin", 0.90).toDouble(), 2.0);
    rtkCalibKMax       = qBound(rtkCalibKMin + 1e-3,
                                s.value("Rtk/CalibKMax", 1.10).toDouble(), 2.0);
    rtkCalibAlphaMaxDeg = qBound(0.5, s.value("Rtk/CalibAlphaMaxDeg", 15.0).toDouble(), 180.0);
    // 直线反算零位：建参考先取读数当初始值，随后用"停点间差分位移方向"把 b 归到地图东
    rtkZeroFromLine    = s.value("Rtk/ZeroFromLine", true).toBool();
    rtkZeroLineSegM    = qBound(0.2, s.value("Rtk/ZeroLineSegM", 0.6).toDouble(), 5.0);
    rtkZeroLineMinM    = qBound(1.0, s.value("Rtk/ZeroLineMinM", 2.5).toDouble(), 20.0);
    rtkZeroLineSpreadDeg = qBound(0.2, s.value("Rtk/ZeroLineSpreadDeg", 2.0).toDouble(), 20.0);
    // α 松动告警阈值：常值偏差持续超过它才报（0=关闭）
    rtkYawBiasWarnDeg = qBound(0.0, s.value("Rtk/YawBiasWarnDeg", 3.0).toDouble(), 180.0);

    // ---- 静置锚点：差分只做"停稳时锚定一次"，不做位姿流、不参与 k 标定 ----
    // 实测：位置量化在 0.61×0.42m 格点，静止时输出"冻在同一格"（同一格点可连续
    // 67 帧≈17.6s 不变），不是零均值抖动——所以窗口取中值拿不回格内细节，
    // 单次锚点精度就是 ±0.2~0.3m。它的价值是消掉里程计的累积漂移，不是提高单点精度。
    {
        const QString mode = s.value("Rtk/AnchorMode", QStringLiteral("rest"))
                                 .toString().trimmed().toLower();
        rtkAnchorRest        = (mode != QStringLiteral("off"));
        rtkAnchorWindow      = qBound(3, s.value("Rtk/AnchorWindow", 15).toInt(), 61);
        rtkAnchorMaxSpreadM  = qBound(0.0, s.value("Rtk/AnchorMaxSpreadM", 0.30).toDouble(), 5.0);
        rtkAnchorMinStillMs  = qBound(200, s.value("Rtk/AnchorMinStillMs", 1200).toInt(), 20000);
        rtkAnchorMinApplyM   = qBound(0.0, s.value("Rtk/AnchorMinApplyM", 0.12).toDouble(), 5.0);
        // 位置跟随差分：和锚点一样，要不没有差分、要不位置必须走死推算
        rtkPosFollow = s.value("Rtk/PosFollow", true).toBool();
        rtkYawFollow = s.value("Rtk/YawFollow", true).toBool();
        // 差分异常先停车：断流/坐标跳动时零速等数据，恢复后继续同一个任务
        rtkGuardStop = s.value("Rtk/GuardStop", true).toBool();
        rtkGuardStaleMs = qBound(300, s.value("Rtk/GuardStaleMs", 8000).toInt(), 20000);
        rtkGuardJumpM = qBound(0.2, s.value("Rtk/GuardJumpM", 3.50).toDouble(), 10.0);
        rtkGuardRecoverFrames = qBound(1, s.value("Rtk/GuardRecoverFrames", 3).toInt(), 50);
        // 主动停车等差分（0 = 关）
        rtkHoldOnLagM = qBound(0.0, s.value("Rtk/HoldOnLagM", 0.0).toDouble(), 10.0);
        rtkHoldOnLagGapMs = qBound(1000, s.value("Rtk/HoldOnLagGapMs", 5000).toInt(), 60000);
        // 没有收到差分就谈不上锚定
        if (!rtkEnabled)
            rtkAnchorRest = false;
        // 位置不走死推算时，"钉位姿"无处可钉（原始模式只对齐 raw 基准）
        if (!posePosSourceDr)
            rtkAnchorRest = false;
        if (!rtkEnabled || !posePosSourceDr)
        {
            rtkPosFollow = false;
            rtkGuardStop = false;
        }
        // 不跟随差分就没有"坐标跳动"可言，只剩断流；断流停车仍然有意义
        if (!rtkPosFollow && !rtkEnabled)
            rtkGuardStop = false;
    }

    // ---- 到点复核修正段 ----
    navArriveVerify     = s.value("Nav/ArriveVerify", false).toBool();
    navArriveResidualM  = qBound(0.03, s.value("Nav/ArriveResidualM", 0.15).toDouble(), 1.0);
    navArriveMaxFix     = qBound(0, s.value("Nav/ArriveMaxFix", 2).toInt(), 5);
    navArriveWaitMs     = qBound(500, s.value("Nav/ArriveVerifyWaitMs", 4000).toInt(), 20000);
    navArriveFixRadiusM = qBound(0.03, s.value("Nav/ArriveFixRadiusM", 0.10).toDouble(), 2.0);
    // 到点复核依赖"差分结算"：没有差分或位置不走死推算时直接关掉
    if (!rtkEnabled || !posePosSourceDr)
    {
        navArriveVerify = false;
    }

    // ---- 目标检测（YOLO26 检测结果 UDP → MQ 转发）----
    // 只做"收包、重组、原样转发"，不参与位姿与控制；缺段时保持关闭。
    detEnabled    = s.value("Detection/Enabled", false).toBool();
    detBind       = s.value("Detection/Bind", QStringLiteral("0.0.0.0")).toString().trimmed();
    if (detBind.isEmpty())
        detBind = QStringLiteral("0.0.0.0");
    detPort       = static_cast<quint16>(qBound(1, s.value("Detection/Port", 5006).toInt(), 65535));
    detRoutingKey = s.value("Detection/RoutingKey", QString()).toString().trimmed();
    // 188 推理上限 10FPS；限流只防"上游改大后把 MQ 打满"
    detMaxHz      = qBound(0, s.value("Detection/MaxHz", 10).toInt(), 50);
    detSkipEmpty  = s.value("Detection/SkipEmpty", true).toBool();
    detVerbose    = s.value("Detection/VerboseLog", false).toBool();

    return true;
}

bool TerminalConfig::validate(QString *errMsg) const
{
    if (terminalId == 0)
    {
        if (errMsg) *errMsg = QStringLiteral("Terminal/Id 必须为大于0的整数");
        return false;
    }
    if (mqHost.trimmed().isEmpty())
    {
        if (errMsg) *errMsg = QStringLiteral("RabbitMq/Host 不能为空");
        return false;
    }
    if (dogIp.trimmed().isEmpty() || !QHostAddress().setAddress(dogIp.trimmed()))
    {
        if (errMsg) *errMsg = QStringLiteral("Dog/Ip 无效: %1").arg(dogIp);
        return false;
    }
    if (stateRateHz <= 0 || stateRateHz > 100)
    {
        if (errMsg) *errMsg = QStringLiteral("Report/StateRateHz 取值应为 1~100");
        return false;
    }
    if (dogHeartbeatMs <= 0 || dogTimeoutMs <= dogHeartbeatMs)
    {
        if (errMsg) *errMsg = QStringLiteral("Dog/TimeoutMs 必须大于 Dog/HeartbeatMs");
        return false;
    }
    if (rtkEnabled && rtkSource == QStringLiteral("serial"))
    {
        if (rtkSerialPort.trimmed().isEmpty())
        {
            if (errMsg) *errMsg = QStringLiteral("Rtk/Source=serial 时 Rtk/Port 不能为空");
            return false;
        }
        // 中心点没填会算出"几内亚湾"附近的坐标：起点差 10000km 量级，
        // 导航直接满杆往一个方向跑。这种情况宁可不启动。
        if (rtkCenterLat == 0.0 && rtkCenterLon == 0.0)
        {
            if (errMsg) *errMsg = QStringLiteral(
                "Rtk/Source=serial 时必须填 Rtk/CenterLat 与 Rtk/CenterLon（地图中心点经纬度）");
            return false;
        }
    }
    // 【经纬度口径 2026-12-09】下行任务点是经纬度，没有中心点就没法投影成米制，
    // 换算出来会是几内亚湾附近的坐标（偏 10000km）。这种情况宁可不启动。
    if (mapServerCoordGeo && mapParams.enabled
        && rtkCenterLat == 0.0 && rtkCenterLon == 0.0)
    {
        if (errMsg) *errMsg = QStringLiteral(
            "Map/ServerCoord=geo 时必须填 Rtk/CenterLat 与 Rtk/CenterLon"
            "（经纬度→米制的投影原点）");
        return false;
    }
    if (detEnabled)
    {
        if (detPort == dogRecvPort)
        {
            if (errMsg) *errMsg = QStringLiteral("Detection/Port 不能与 Dog/RecvPort 相同（%1），两个接收端会抢同一个端口").arg(detPort);
            return false;
        }
        if (detPort == dogSendPort)
        {
            if (errMsg) *errMsg = QStringLiteral("Detection/Port 不能与 Dog/SendPort 相同（%1），发给狗的报文会打进本机检测监听口").arg(detPort);
            return false;
        }
        if (detBind != QStringLiteral("0.0.0.0") && !QHostAddress().setAddress(detBind))
        {
            if (errMsg) *errMsg = QStringLiteral("Detection/Bind 无效: %1").arg(detBind);
            return false;
        }
    }
    // 日志级别只允许这几档，写错了直接报出来，避免"以为开了 debug 实际没开"
    if (logLevel != QStringLiteral("debug") && logLevel != QStringLiteral("info")
        && logLevel != QStringLiteral("warn") && logLevel != QStringLiteral("error")
        && logLevel != QStringLiteral("off"))
    {
        if (errMsg) *errMsg = QStringLiteral("Terminal/LogLevel 取值应为 debug|info|warn|error|off，当前为 %1").arg(logLevel);
        return false;
    }
    if (logMaxMb < 0 || logKeep < 1)
    {
        if (errMsg) *errMsg = QStringLiteral("Terminal/LogMaxMB 应>=0，LogKeep 应>=1");
        return false;
    }
    return true;
}

// ============================================================
// 生效参数摘要
//
// 现场调参最常见的坑是"改了 ini 但没生效"或"两份 ini 记混了"，
// 因此启动时固定打一条单行摘要，需要逐项核对时再用 --dump-params 打全量。
// 只读成员，无副作用。
// ============================================================
QString TerminalConfig::summaryText() const
{
    const QString mapState = mapParams.enabled
        ? QStringLiteral("on(%1,%2,%3)").arg(mapParams.originX, 0, 'f', 2)
                                       .arg(mapParams.originY, 0, 'f', 2)
                                       .arg(mapServerCoordGeo
                                                ? QStringLiteral("srv=geo(经纬度)")
                                                : (mapParams.serverLocalCoord
                                                       ? QStringLiteral("srv=local")
                                                       : QStringLiteral("srv=map")))
        : QStringLiteral("off");
    const QString rtkState = rtkEnabled
        ? QStringLiteral("on(yaw=%1,fixmin=%2,loss=%3ms,rlog=%4s)")
              .arg(rtkYawFromRtk ? QStringLiteral("rtk") : QStringLiteral("odom"))
              .arg(rtkFixMinState).arg(rtkLossStopMs).arg(rtkRawLogSec)
        : QStringLiteral("off");
    const QString detState = detEnabled
        ? QStringLiteral("on(%1:%2,%3Hz)").arg(detBind).arg(detPort).arg(detMaxHz)
        : QStringLiteral("off");
    const QString navSpeed = (navParams.speedMode == Navigator::SpeedMode_Profile)
        ? QStringLiteral("profile") : QStringLiteral("cruise");

    return QStringLiteral("id=%1 driver=%2 dog=%3:%4/%5 mq=%6:%7 state=%8Hz hb=%9s link=%10s ctrl=%11ms map=%12 rtk=%13 det=%14 nav=%15 v=%16 arrive=%17 log=%18")
        .arg(terminalId)
        .arg(dogDriver)
        .arg(dogIp).arg(dogSendPort).arg(dogRecvPort)
        .arg(mqHost).arg(mqPort)
        .arg(stateRateHz)
        .arg(heartbeatSec)
        .arg(serverLinkTimeoutSec)
        .arg(navCtrlTickMs)
        .arg(mapState)
        .arg(rtkState)
        .arg(detState)
        .arg(navSpeed)
        .arg(navParams.maxLinearSpeed, 0, 'f', 2)
        .arg(navParams.arriveRadiusDefault, 0, 'f', 2)
        .arg(logLevel);
}

QStringList TerminalConfig::dumpParams() const
{
    QStringList out;
    out << QStringLiteral("[Terminal] id=%1 logFile=%2 logLevel=%3 logMaxMB=%4 logKeep=%5")
           .arg(terminalId)
           .arg(logFile.isEmpty() ? QStringLiteral("(仅控制台)") : logFile)
           .arg(logLevel)
           .arg(logMaxMb)
           .arg(logKeep);
    out << QStringLiteral("[RabbitMq] host=%1 port=%2 vhost=%3 user=%4 exchange=%5 retryms=%6")
           .arg(mqHost).arg(mqPort).arg(mqVhost).arg(mqUser).arg(mqExchange).arg(mqRetryMs);
    out << QStringLiteral("[Report] stateratehz=%1 heartbeatsec=%2 serverlinktimeoutsec=%3 velocitytimeoutms=%4")
           .arg(stateRateHz).arg(heartbeatSec).arg(serverLinkTimeoutSec).arg(velocityTimeoutMs);
    out << QStringLiteral("[Dog] driver=%1 ip=%2 sendport=%3 recvport=%4 role=%5 heartbeatrole=%6 heartbeatms=%7 timeoutms=%8 autoacquirecontrol=%9 acquireretrycount=%10 acquireretryms=%11 printstatehz=%12 heartbeatyieldms=%13")
           .arg(dogDriver).arg(dogIp).arg(dogSendPort).arg(dogRecvPort)
           .arg(dogRole).arg(dogHeartbeatRole)
           .arg(dogHeartbeatMs).arg(dogTimeoutMs)
           .arg(autoAcquireControl ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(acquireRetryCount).arg(acquireRetryMs).arg(dogStatePrintHz)
           .arg(dogHeartbeatYieldMs);
    out << QStringLiteral("[Map] enabled=%1 originx=%2 originy=%3 autoreference=%4 jumpcompensate=%5 scalemin=%6 scalemax=%7 maxheadingerrdeg=%8 coarseheadingerrdeg=%9 minlinedist=%10")
           .arg(mapParams.enabled ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(mapParams.originX, 0, 'f', 3).arg(mapParams.originY, 0, 'f', 3)
           .arg(mapParams.autoReference ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(mapParams.jumpCompensate ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(mapParams.scaleMin, 0, 'f', 3).arg(mapParams.scaleMax, 0, 'f', 3)
           .arg(mapParams.maxHeadingErrRad * 57.29577951308232, 0, 'f', 2)
           .arg(mapParams.coarseHeadingErrRad * 57.29577951308232, 0, 'f', 2)
           .arg(mapParams.minLineDist, 0, 'f', 2);
    out << QStringLiteral("[Pose] yawstabilize=%1 staticlocksec=%2 yawjumpdeg=%3 maxframegapsec=%4 rawodom=%5 posource=%6 drjumpk=%7 drjumpminm=%8")
           .arg(yawStabilize ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(staticLockSec, 0, 'f', 2).arg(yawJumpDeg, 0, 'f', 2)
           .arg(poseMaxGapSec, 0, 'f', 2)
           .arg(poseRawOdom ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(posePosSourceDr ? QStringLiteral("dr") : QStringLiteral("odom"))
           .arg(poseDrJumpK, 0, 'f', 1)
           .arg(poseDrJumpMinM, 0, 'f', 2);
    out << QStringLiteral("[Nav] speedmode=%1 steering=%2 maxturnrate=%3 maxlinearspeed=%4 arriveradiusdefault=%5 maxaccel=%6 maxdecel=%7 postol=%8 debuglog=%9 ctrltickms=%10 staleStopms=%11 dogsilencelostms=%12 turnstopdeg=%13 joymax=%14 yawdamp=%15 ldmin=%16 ldmax=%17 ldk=%18")
           .arg(navParams.speedMode == Navigator::SpeedMode_Profile
                    ? QStringLiteral("profile") : QStringLiteral("cruise"))
           .arg(navParams.steeringMode == Navigator::Steering_PurePursuit
                    ? QStringLiteral("purepursuit")
                    : (navParams.steeringMode == Navigator::Steering_SimpleLeg
                           ? QStringLiteral("simpleleg") : QStringLiteral("alignthengo")))
           .arg(navParams.maxTurnRate, 0, 'f', 2)
           .arg(navParams.maxLinearSpeed, 0, 'f', 2)
           .arg(navParams.arriveRadiusDefault, 0, 'f', 2)
           .arg(navParams.maxAccel, 0, 'f', 2)
           .arg(navParams.maxDecel, 0, 'f', 2)
           .arg(navParams.headingToleranceRad * 57.29577951308232, 0, 'f', 1)
           .arg(navParams.debugLog ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(navCtrlTickMs).arg(navCtrlStaleStopMs).arg(navDogSilenceLostMs)
           .arg(navParams.pathTurnStopRad * 57.29577951308232, 0, 'f', 1)
           .arg(navParams.joyMaxOut, 0, 'f', 2)
           .arg(navParams.ppYawDamp, 0, 'f', 2)
           .arg(navParams.ppLookaheadMin, 0, 'f', 2)
           .arg(navParams.ppLookaheadMax, 0, 'f', 2)
           .arg(navParams.ppLookaheadK, 0, 'f', 2);
    out << QStringLiteral("[Rtk] enabled=%1 routingkey=%2 diffid=%3 stale=%4 yawfromrtk=%5 useforpose=%6 autocalib=%7 autozero=%8 zerofromline=%9 holdms=%10 yawbiaswarn=%11 anchormode=%12 anchorwin=%13 anchorspread=%14 anchorstillms=%15 anchorapplym=%16 posfollow=%17 guard=%18/%19ms/%20m/%21f fixmin=%22 lossstop=%23ms")
           .arg(rtkEnabled ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(rtkRoutingKey).arg(rtkDiffId).arg(rtkStaleMs)
           .arg(rtkYawFromRtk ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(rtkUseForPose ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(rtkAutoCalib ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(rtkAutoZero ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(rtkZeroFromLine ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(rtkHoldMs)
           .arg(rtkYawBiasWarnDeg, 0, 'f', 1)
           .arg(rtkAnchorRest ? QStringLiteral("rest") : QStringLiteral("off"))
           .arg(rtkAnchorWindow)
           .arg(rtkAnchorMaxSpreadM, 0, 'f', 2)
           .arg(rtkAnchorMinStillMs)
           .arg(rtkAnchorMinApplyM, 0, 'f', 2)
           .arg(rtkPosFollow ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(rtkGuardStop ? QStringLiteral("on") : QStringLiteral("off"))
           .arg(rtkGuardStaleMs)
           .arg(rtkGuardJumpM, 0, 'f', 2)
           .arg(rtkGuardRecoverFrames)
           .arg(rtkFixMinState)
           .arg(rtkLossStopMs);
    out << QStringLiteral("[Nav] arriveverify=%1 residual=%2 maxfix=%3 waitms=%4 fixradius=%5")
           .arg(navArriveVerify ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(navArriveResidualM, 0, 'f', 2)
           .arg(navArriveMaxFix)
           .arg(navArriveWaitMs)
           .arg(navArriveFixRadiusM, 0, 'f', 2);
    out << QStringLiteral("[Detection] enabled=%1 bind=%2 port=%3 routingkey=%4 maxhz=%5 skipempty=%6 verboselog=%7")
           .arg(detEnabled ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(detBind).arg(detPort)
           .arg(detRoutingKey.isEmpty() ? QStringLiteral("(detection.<id>)") : detRoutingKey)
           .arg(detMaxHz)
           .arg(detSkipEmpty ? QStringLiteral("true") : QStringLiteral("false"))
           .arg(detVerbose ? QStringLiteral("true") : QStringLiteral("false"));
    return out;
}

