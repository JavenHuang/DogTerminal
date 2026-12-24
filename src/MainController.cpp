// ============================================================
// MainController 核心：生命周期、MQ 收发、状态/心跳/看门狗
// 同一类的实现按职责分在多个编译单元：
//   MainController.cpp        装配入口、生命周期、北向收发、消息分发
//   MainControllerSetup.cpp   装配四段（链路/旁路通道/信号/运行时对象）
//   MainControllerNav.cpp     导航槽（纯转调 NavBridge / CommandRouter 逻辑）
//   MainControllerPose.cpp    南向位姿：状态缓存、地图参考、跳变补偿
// 声明见 MainController.h（只放对外接口、槽与少量状态）。
// ============================================================

#include "MainController.h"

#include <QDateTime>
#include <QDataStream>
#include <QDebug>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QJsonParseError>
#include <QSet>
#include <QStringList>
#include <QSettings>
#include <QCoreApplication>
#include <cmath>
#include "Common/DogText.h"
#include "DogLink/ZsibotDefs.h"
#include "DogLink/UdpDogClient.h"
#ifdef DOGTERMINAL_HAS_SDK
#include "DogLink/SdkDogClient.h"
#endif
#ifdef DOGTERMINAL_HAS_MATRIX
#include "DogLink/MatrixDogClient.h"
#endif
#include "ServerLink/DetectionLink.h"
#include "ServerLink/CalibPanel.h"
#include "Convert/NmeaRtkSource.h"

namespace {
// RTCM3 的 CRC-24Q：多项式 0x1864CFB、初值 0、不反转、无终值异或，
// 覆盖范围是"帧头(0xD3) + 长度 + 载荷"共 3+len 字节，与 3 字节校验域比对。
// 只给 auditRtcm 用：读，不写。
quint32 rtcmCrc24q(const uchar *p, int n)
{
    quint32 crc = 0;
    for (int i = 0; i < n; ++i)
    {
        crc ^= static_cast<quint32>(p[i]) << 16;
        for (int b = 0; b < 8; ++b)
        {
            crc <<= 1;
            if (crc & 0x1000000u)
                crc ^= 0x1864CFBu;
        }
    }
    return crc & 0xFFFFFFu;
}
} // namespace

MainController::MainController(QObject *parent)
    : QObject(parent)
    , _mq(nullptr)
    , _det(nullptr)
    , _detForwarded(0)
    , _detMqDropped(0)
    , _rtcmMsgs(0)
    , _rtcmBytes(0)
    , _rtcmFail(0)
    , _panel(nullptr)
    , _dog(nullptr)
    , _navigator(nullptr)
    , _attitude(nullptr)
    , _yaw(nullptr)
    , _rtk(nullptr)
    , _nmea(nullptr)
    , _report(nullptr)
    , _printer(nullptr)
    , _cmd(nullptr)
    , _nav(nullptr)
    , _lastServerMsgMs(0)
    , _serverHeartbeatSeen(false)
    , _running(false)
    , _controlAcquired(false)
    , _velCtrlActive(false)
    , _status(DogProtocol::TS_INIT)
{
}

MainController::~MainController()
{
    delete _yaw;
    delete _report;
    delete _printer;
    delete _nav;
    delete _cmd;
    delete _rtk;   // 非 QObject，需显式释放（其余子对象由 parent 链回收）
}

bool MainController::init(const TerminalConfig &cfg, QString *errMsg)
{
    if (!cfg.validate(errMsg))
        return false;
    _cfg = cfg;

    // 装配分四段：链路 → 旁路通道 → 信号 → 运行时对象（见 MainControllerSetup.cpp）
    initLinks();
    initChannels();
    initSignals();
    initEngines();
    return true;
}

void MainController::start()
{
    if (_running)
        return;
    _running = true;
    _serverHeartbeatSeen = false;
    _lastServerMsgMs = nowMs();

    _dog->start();
    _mq->start();

    // 目标检测 UDP 接收（与 MQ 独立：MQ 未就绪时仍继续收，转发端丢弃并计数）
    if (_det)
    {
        QString derr;
        if (_det->start(&derr))
            qInfo().noquote() << QStringLiteral("[Det] UDP 监听已开启，转发路由键 %1").arg(_detRoutingKey);
        else
            qWarning().noquote() << "[Det] 启动失败（检测转发不可用，其余功能不受影响）:" << derr;
    }

    _stateTimer->start();
    _hbTimer->start();
    _watchdogTimer->start();
    _ctrlTimer->start();

    qInfo() << "[Main] 终端启动 terminalId =" << _cfg.terminalId;
    // 构建标识：现场核对运行的是否为最新二进制
    // V2 = odom 系与 IMU 同轴，地图角 = refYaw - 局部角（无 90° 偏置）
    // YAW-STAB=2 = 陀螺连续传播 + 一致性校验 + 位移方向校核 + 静止锁
    // CTRL-20HZ = 导航推进/遥控下发改由独立控制节拍驱动（与状态包解耦）
    // RTK-FUSE = 差分绝对位姿做锚点、里程计做增量，融合位姿供导航与上报
    // DET-UDP  = YOLO26 检测结果 UDP 接收 + 分片重组 + MQ 原样转发
    qInfo().noquote() << "[Main] 构建标识: MAP-XFORM=V2(odom同轴) 局部坐标=相对参考位移 "
                         "YAW-STAB=2 CTRL-20HZ=1 RTK-FUSE=1 标定分档=精确/粗+mapcheck DET-UDP=1";
}

void MainController::stop()
{
    if (!_running)
        return;
    _running = false;

    _stateTimer->stop();
    _hbTimer->stop();
    _watchdogTimer->stop();
    _velocityTimer->stop();
    _acquireTimer->stop();
    _ctrlTimer->stop();

    // 退出前尽量让狗停下
    exitVelocityMode(true);
    if (_navigator->isActive())
        _navigator->cancel();
    _dog->sendZeroRemote();

    _mq->stop();
    if (_det)
        _det->stop();
    _dog->stop();
    qInfo() << "[Main] 终端停止";
}

// ============================================================
// 北向：RabbitMQ
// ============================================================

void MainController::onMqConnected()
{
    qInfo() << "[Main] 服务器链路就绪";
}

void MainController::onMqDisconnected()
{
    qWarning() << "[Main] 服务器链路断开：保持当前任务等重连（差分在就继续走）";
    // 【2026-11-23 现场实测】一次运行里 MQ 短时断开 10 次，其中 3 次正好在任务执行中，
    // 旧逻辑每次都 cancelActiveTask → 狗硬停，result=5 且剩余 8~11m；
    // 5 秒后重连、服务端又下发同一目标，净效果就是"任务没做完就停车"。
    // 短时断链期间路线已知、差分定位仍在，继续走完当前段是安全的；
    // 真正的失联保护交给 checkServerLink 的 ServerLinkTimeoutSec 判定。
    _report->update();
}

void MainController::onMqError(const QString &what)
{
    qWarning() << "[Main] MQ错误:" << what;
}

// 目标检测帧（DetectionLink 已完成分片重组与校验）→ 原样转发到 MQ
//
// 为什么原样转发、不套 DogProtocol 头：
//   服务端未做改动，它按 45_YOLO26 文档的 robotdog.detection 字段消费；
//   再套一层二进制头反而要服务端改解析。终端归属由路由键 detection.<Id> 表达。

void MainController::onDetectionFrame(const QByteArray &payload, int detectionCount, const QString &peer)
{
    Q_UNUSED(peer)

    if (!_mq->isConnected())
    {
        ++_detMqDropped;
        // 不积压：链路断了就丢，恢复后从新帧继续（检测是实时流，补发无意义）
        if (_detMqDropped == 1 || (_detMqDropped % 200) == 0)
            qWarning().noquote()
                << QStringLiteral("[Det] 服务器链路未就绪，累计丢弃 %1 帧检测结果（链路恢复后自动继续）")
                       .arg(_detMqDropped);
        return;
    }

    _mq->publish(_detRoutingKey, payload, QStringLiteral("application/json"));
    ++_detForwarded;

    if (_detForwarded == 1 || (_detForwarded % 500) == 0)
        qInfo().noquote()
            << QStringLiteral("[Det] 已转发 %1 帧到 MQ（%2，本帧目标 %3 个，%4B）")
                   .arg(_detForwarded).arg(_detRoutingKey).arg(detectionCount).arg(payload.size());
}

void MainController::onMqMessage(const QString &routingKey, const QByteArray &payload)
{
    // RTCM 播发通道（Source=serial 时的反方向）：服务器把 TCP 上收到的 RTCM 字节流
    // 原样发来，本终端不解码、不缓存，直接写进接收机所在的同一个串口。
    // 放在前面是为了不进入下面的协议头解包 —— RTCM 没有终端协议头。
    if (_cfg.rtkEnabled && _cfg.rtkSource == QStringLiteral("serial")
        && !_cfg.rtkRtcmKey.isEmpty() && routingKey == _cfg.rtkRtcmKey)
    {
        ++_rtcmMsgs;
        _rtcmBytes += static_cast<quint64>(payload.size());
        const bool ok = _nmea && _nmea->writeBytes(payload);
        if (!ok)
            ++_rtcmFail;
        // 体检放在写之后：绝不改变写串口的时序（现场排查期间优先保证转发路径不变）
        if (_cfg.rtkRtcmAudit)
            auditRtcm(payload);
        // 体检开着的时候把节奏从 200 条(≈100s) 提到 50 条(≈25s)：
        // 现场要拿"每一段掉固定时段"和"当时的字节好坏"对齐，100s 太粗。
        const quint64 period = _cfg.rtkRtcmAudit ? 50 : 200;
        if (_rtcmMsgs == 1 || (_rtcmMsgs % period) == 0)
        {
            QString audit;
            if (_cfg.rtkRtcmAudit)
                audit = QStringLiteral(" | 帧 好 %1/坏 %2/帧外 %3B（含 NMEA %4 条）")
                            .arg(_rtcmFrameGood).arg(_rtcmFrameBad)
                            .arg(_rtcmJunkBytes).arg(_rtcmNmeaSent);
            if (ok)
                qInfo().noquote()
                    << QStringLiteral("[Rtk] RTCM %1 条/%2 字节 已写串口 %3（写入失败 %4）%5")
                           .arg(_rtcmMsgs).arg(_rtcmBytes).arg(_cfg.rtkSerialPort)
                           .arg(_rtcmFail).arg(audit);
            else
                qWarning().noquote()
                    << QStringLiteral("[Rtk] RTCM 写串口 %1 失败（%2 字节）：串口未打开或发送缓冲满，"
                                      "累计失败 %3 / 收 %4")
                           .arg(_cfg.rtkSerialPort).arg(payload.size()).arg(_rtcmFail).arg(_rtcmMsgs);
        }
        return;
    }

    // 差分定位通道：独立路由键，载荷是定位服务的原始报文（JSON/自有字段），
    // 不带本终端协议头，也不能计入服务器指令看门狗
    if (_cfg.rtkEnabled && !_cfg.rtkRoutingKey.isEmpty()
        && routingKey == _cfg.rtkRoutingKey)
    {
        _rtk->onFrame(payload);
        // 差分位置跟随：数值一变（跨格点）就把位姿钉回差分，格点内交给死推算
        syncRtkFollow();
        return;
    }

    _lastServerMsgMs = nowMs();

    DogProtocol::MessageHeader header;
    QByteArray body;
    if (!DogProtocol::unpackMessage(payload, header, body))
    {
        qWarning() << "[Main] 消息解包失败，长度:" << payload.size();
        return;
    }

    // 服务器下行心跳：启用看门狗（仅执行任务期间生效）
    if (header.msgType == DogProtocol::MSG_HEARTBEAT)
        _serverHeartbeatSeen = true;

    dispatchMessage(header.msgType, body);
}

// ---- RTCM 下行字节体检（只读）-------------------------------------------
// 【现场 2026-12-18】接收机侧报"RTCM CRC 过不去"，而源端(TCP 8000)与被测字节都是好的。
// 这个函数只回答一个问题：**我们收到并写给接收机的字节，本身是不是好的**。
// 明确不做的事：不改 payload、不参与任何决策、不缓存转发内容、不影响前面那次
// writeBytes 的时序（调用点在写串口之后）。
//
// 判读口径：
//   坏帧 = 0  -> 我们的字节是好的，问题在写串口之后（第二个写者 / pty 桥 / 接线 /
//               接收机输入口配置），可以拿这份日志直接排除终端；
//   坏帧 > 0  -> 坏在到达终端或写出的这一段，往服务端 publish / MQ / 串口查。
//   帧外字节中 NMEA>0 -> 源头在改正数通道里混了 NMEA 句子（12-18 实测：1Hz $GNRMC），
//               它本身无害，但会和接收机的输入解析抢缓冲，值得让源头关掉。
void MainController::auditRtcm(const QByteArray &data)
{
    if (data.isEmpty())
        return;
    _rtcmAuditBuf.append(data);

    int off = 0;
    const int n = _rtcmAuditBuf.size();
    const char *p = _rtcmAuditBuf.constData();
    while (n - off >= 6)
    {
        const uchar *b = reinterpret_cast<const uchar *>(p + off);
        if (b[0] != 0xD3)
        {
            // 帧外字节：历元之间的 \r\n、源头混进来的 NMEA……接收机靠 0xD3 重新找帧头，
            // 这段本身无害，但要计数：它能证明"源头在改正数通道里塞了别的东西"。
            // 注意从 off 本身开始数：NMEA 的 '$' 往往正是这段的第一个字节，
            // 从 off+1 数会把每句的 '$' 漏掉、让 NMEA 计数永远为 0。
            int i = off;
            while (i < n && static_cast<uchar>(p[i]) != 0xD3)
            {
                if (static_cast<uchar>(p[i]) == '$')
                    ++_rtcmNmeaSent;
                ++i;
            }
            _rtcmJunkBytes += static_cast<quint64>(i - off);
            off = i;
            continue;
        }
        if ((b[1] & 0xFC) != 0)
        {
            // RTCM3 帧头的 6 个保留位必须为 0。不是就当杂字节跳 1 字节，
            // 免得把后面的数据当成"长度"读出一个天文数字。
            ++_rtcmJunkBytes;
            ++off;
            continue;
        }
        const int len = ((b[1] & 0x03) << 8) | b[2];
        const int total = 3 + len + 3;
        if (n - off < total)
            break;                          // 这一帧还没收全，等下一批消息补齐
        const quint32 crcRx = (static_cast<quint32>(b[3 + len]) << 16)
                            | (static_cast<quint32>(b[4 + len]) << 8)
                            | static_cast<quint32>(b[5 + len]);
        const quint32 crcCalc = rtcmCrc24q(b, 3 + len);
        if (crcRx == crcCalc)
        {
            ++_rtcmFrameGood;
        }
        else
        {
            ++_rtcmFrameBad;
            const qint64 ms = nowMs();
            if (_rtcmBadShown < 3 || (_rtcmFrameBad % 100) == 0 || (ms - _rtcmBadLogMs) > 5000)
            {
                ++_rtcmBadShown;
                _rtcmBadLogMs = ms;
                qWarning().noquote()
                    << QStringLiteral("[Rtk][体检] 坏帧 累计%1（本帧 长度=%2 收到CRC=%3 算出CRC=%4）"
                                      "前 32 字节：%5")
                           .arg(_rtcmFrameBad).arg(len)
                           .arg(crcRx, 6, 16, QLatin1Char('0'))
                           .arg(crcCalc, 6, 16, QLatin1Char('0'))
                           .arg(QString::fromLatin1(
                                    QByteArray(reinterpret_cast<const char *>(b),
                                               qMin(total, 32)).toHex(' ')));
            }
        }
        off += total;
    }

    if (off > 0)
        _rtcmAuditBuf.remove(0, off);
    // 兜底：一直接不出帧就整体丢掉重来，别把内存吃满（8KB 已远大于任何一帧）
    if (_rtcmAuditBuf.size() > 8192)
        _rtcmAuditBuf.clear();
}

void MainController::dispatchMessage(quint16 msgType, const QByteArray &body)
{
    switch (msgType)
    {
    // 下行心跳在 onMqMessage 中已记录（用于失联看门狗），此处无需再处理
    case DogProtocol::MSG_HEARTBEAT:    break;
    case DogProtocol::MSG_ATTITUDE_CMD:  _cmd->handleAttitudeCmd(body);  break;
    case DogProtocol::MSG_MOVE_CMD:       _cmd->handleMoveCmd(body);            break;
    case DogProtocol::MSG_MOVE_PATH_CMD:  _cmd->handleMovePathCmd(body);        break;
    case DogProtocol::MSG_ROTATE_REL_CMD: _cmd->handleRotateCmd(body, false);   break;
    case DogProtocol::MSG_ROTATE_ABS_CMD: _cmd->handleRotateCmd(body, true);    break;
    case DogProtocol::MSG_MAP_CALIB_CMD:  _cmd->handleMapCalibCmd(body);        break;
    case DogProtocol::MSG_VELOCITY_CMD:   _cmd->handleVelocityCmd(body);        break;
    case DogProtocol::MSG_STOP_CMD:       _cmd->handleStopCmd(body);            break;
    case DogProtocol::MSG_PARAM_CMD:      _cmd->handleParamCmd(body);           break;
    case DogProtocol::MSG_ABS_POSE_CMD:   _rtk->onFrame(body); syncRtkFollow(); break;

    // 保留 ID：旧服务端仍可能下发坐标标定命令，终端已不再处理该语义。
    // 只提示一次，避免每条命令都刷成"未知消息类型"。
    case DogProtocol::MSG_CALIBRATION:
    {
        static bool s_calibWarned = false;
        if (!s_calibWarned)
        {
            s_calibWarned = true;
            qInfo() << "[Main] 收到保留消息 CALIBRATION(0x15)，终端已不再处理坐标标定，后续同类消息静默忽略";
        }
        break;
    }

    default:
    {
        // 未定义类型：每种只告警一次，避免现场日志被刷屏，同时保留发现协议变更的线索
        static QSet<quint16> s_unknownTypes;
        if (!s_unknownTypes.contains(msgType))
        {
            s_unknownTypes.insert(msgType);
            qWarning() << "[Main] 未知消息类型: 0x" << QString::number(msgType, 16);
        }
        break;
    }
    }
}

void MainController::onServerWatchdog()
{
    if (!_running)
        return;
    // 仅当服务器发送过下行心跳时才启用消息级看门狗，
    // 避免对不支持心跳的服务器误判（链路级断连已有 onMqDisconnected 保护）
    if (!_serverHeartbeatSeen)
        return;
    if (!_navigator->isActive() && !_velCtrlActive)
        return;
    if (!_mq->isConnected())
        return;  // 断连场景由 onMqDisconnected 处理

    const qint64 elapsed = nowMs() - _lastServerMsgMs;
    if (elapsed > qint64(_cfg.serverLinkTimeoutSec) * 1000)
    {
        qWarning() << "[Main] 服务器消息超时" << elapsed << "ms，执行失联保护";
        if (_navigator->isActive())
            cancelActiveTask(DogProtocol::MR_FAILED, QStringLiteral("服务器消息超时"));
        exitVelocityMode(true);
        _report->update();
    }
}

// ============================================================
// 消息分发
// ============================================================

void MainController::onStateReportTick()
{
    _report->publishState();
    // 标定面板保活：没有新差分帧时也要刷新"断流多久"，否则服务端会停在上一块面板上
    if (_panel)
        _panel->pollStale(nowMs());
}

void MainController::onHeartbeatTick()
{
    _report->publishHeartbeat();
}
