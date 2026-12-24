// ============================================================
// 上行上报服务 —— 实现
//
// 三条上行链路各自组装报文：状态、心跳、任务反馈。只有状态报文依赖位置/朝向，
// 另两条只带状态机字段，因此不强行共用打包代码。
// 位置来源统一为 YawStabilizer::yaw() 与 RtkPoseTracker 的融合结果，不直接读 imu.rpy。
// ============================================================
#include "Report/ReportService.h"

#include <QDataStream>
#include <QByteArray>
#include <QDateTime>
#include <QIODevice>
#include <QDebug>

#include "Common/DogText.h"
#include "Config/TerminalConfig.h"
#include "Control/Navigator.h"
#include "Control/MotionState.h"
#include "Control/YawStabilizer.h"
#include "Convert/GeoPointTypes.h"
#include "Convert/MapTransform.h"
#include "Convert/RtkPoseTracker.h"
#include "DogLink/DogClientBase.h"
#include "ServerLink/MqLink.h"
#include "Protocol/DogProtocol.h"

ReportService::ReportService(const TerminalConfig &cfg, MqLink *&mq, MapTransform &map,
                             YawStabilizer &yaw, RtkPoseTracker &rtk,
                             DogProtocol::TerminalStatus &status, DogClientBase *&dog,
                             Navigator &navigator, bool &controlAcquired, bool &velCtrlActive,
                             MotionState &state, const bool &rtkFixed)
    : _cfg(cfg), _mq(mq), _map(map), _yaw(yaw), _rtk(rtk), _status(status),
      _dog(dog), _navigator(navigator), _controlAcquired(controlAcquired),
      _velCtrlActive(velCtrlActive), _st(state), _rtkFixed(rtkFixed)
{
}

// 终端状态枚举 → 可读文本（日志用）
static QString terminalStatusText(int s)
{
    switch (s)
    {
    case DogProtocol::TS_INIT:           return QStringLiteral("初始化");
    case DogProtocol::TS_CONNECTING_DOG: return QStringLiteral("连接机器狗中");
    case DogProtocol::TS_DOG_CONNECTED:  return QStringLiteral("已连接机器狗(未取得控制权)");
    case DogProtocol::TS_READY:          return QStringLiteral("就绪");
    case DogProtocol::TS_EXECUTING:      return QStringLiteral("任务执行中");
    case DogProtocol::TS_FAULT:          return QStringLiteral("故障");
    default:                             return QStringLiteral("未知");
    }
}

void ReportService::publishState()
{
    update();
    DogProtocol::StateReport report;
    report.state = buildDogState();

    QByteArray body;
    QDataStream out(&body, QIODevice::WriteOnly);
    out.setVersion(QDataStream::Qt_5_12);
    out << report;

    DogProtocol::MessageHeader header(DogProtocol::MSG_STATE_REPORT, _cfg.terminalId);
    _mq->publish(routingKeyState(_cfg.terminalId), DogProtocol::packMessage(header, body));

    // calibrated 翻转时打一条：现场一眼就能定位"哪一秒差分掉了 / 哪一秒回来的"，
    // 不用在一堆 [NmeaF] 里数时间戳。只在翻转时打，10Hz 不会刷屏。
    // 【2026-12-11】文案改成把两个条件分别打出来：原来一律写"差分已固定 + 地图参考已建立"，
    // 实际是 参考建好但解掉了 / 解好但参考没建 也会翻 true/false，现场会误判是哪一条没到。
    if (!_hasCalibLog || _calibLog != report.state.calibrated)
    {
        _hasCalibLog = true;
        _calibLog = report.state.calibrated;
        const QString whyText = QStringLiteral("定位解达标=%1 · 地图参考已建立=%2")
                                    .arg(_rtkFixed ? QStringLiteral("是") : QStringLiteral("否"))
                                    .arg(_map.isActive() ? QStringLiteral("是") : QStringLiteral("否"));
        if (_calibLog)
            qInfo().noquote() << QStringLiteral(
                "[Report] calibrated=true（%1），服务端可按此下发任务").arg(whyText);
        else
            qWarning().noquote() << QStringLiteral(
                "[Report] calibrated=false（%1），移动类任务会被拒绝").arg(whyText);
    }

    // 每次状态拍顺带尝试补发断链期暂存的任务反馈（10 Hz，链路一恢复最多 100ms 内发出）
    flushPendingFeedback();
}

void ReportService::publishHeartbeat()
{
    DogProtocol::HeartbeatMsg hb;
    hb.status = _status;

    QByteArray body;
    QDataStream out(&body, QIODevice::WriteOnly);
    out.setVersion(QDataStream::Qt_5_12);
    out << hb;

    DogProtocol::MessageHeader header(DogProtocol::MSG_HEARTBEAT, _cfg.terminalId);
    _mq->publish(routingKeyHeartbeat(_cfg.terminalId), DogProtocol::packMessage(header, body));
}

void ReportService::publishFeedback(quint32 taskId, DogProtocol::MoveResult result,
                                     const QString &message)
{
    DogProtocol::TaskFeedback fb;
    fb.taskId = taskId;
    fb.result = result;
    fb.message = message;
    DogProtocol::DogState st = buildDogState();
    fb.currentX = st.x;
    fb.currentY = st.y;

    QByteArray body;
    QDataStream out(&body, QIODevice::WriteOnly);
    out.setVersion(QDataStream::Qt_5_12);
    out << fb;

    DogProtocol::MessageHeader header(DogProtocol::MSG_TASK_FEEDBACK, _cfg.terminalId);
    const QByteArray packet = DogProtocol::packMessage(header, body);
    if (!_mq->publish(routingKeyFeedback(_cfg.terminalId), packet))
        stashPendingFeedback(taskId, packet);
    else
        dropPendingFeedbackFor(taskId);
}

void ReportService::stashPendingFeedback(quint32 taskId, const QByteArray &packet)
{
    // 只保留最后一条：任务终态必须且只发一次，队列里堆多条旧反馈反而会误导服务端
    _fbPendingTaskId = taskId;
    _fbPendingBody = packet;
    _fbPendingMs = QDateTime::currentMSecsSinceEpoch();
    _fbPending = true;
    qWarning().noquote()
        << QStringLiteral("[Report] 任务反馈未发出（MQ 未就绪），已暂存，链路恢复后补发");
}

void ReportService::dropPendingFeedbackFor(quint32 taskId)
{
    if (_fbPending && _fbPendingTaskId == taskId)
    {
        _fbPending = false;
        _fbPendingBody.clear();
    }
}

void ReportService::flushPendingFeedback()
{
    if (!_fbPending)
        return;
    const qint64 now = QDateTime::currentMSecsSinceEpoch();
    // 超过 60s 未送出：服务端手里的任务大概率已判超时/重排，再补一条迟到的
    // ARRIVED 会让平台误判"已到点"，宁可不发，留日志追。
    if (now - _fbPendingMs > 60000)
    {
        _fbPending = false;
        _fbPendingBody.clear();
        qWarning().noquote()
            << QStringLiteral("[Report] 暂存的任务反馈超过 60s 未送出，丢弃（避免服务端按旧任务判到达）");
        return;
    }
    if (!_mq->publish(routingKeyFeedback(_cfg.terminalId), _fbPendingBody))
        return;   // 还没就绪，下一拍继续试
    _fbPending = false;
    _fbPendingBody.clear();
    qInfo().noquote()
        << QStringLiteral("[Report] 链路恢复，已补发暂存的任务反馈（延迟 %1ms）")
               .arg(now - _fbPendingMs);
}

DogProtocol::DogState ReportService::buildDogState() const
{
    DogProtocol::DogState st;
    st.dogConnected = _dog->isConnected();
    st.controlAcquired = _controlAcquired;
    st.status = _status;
    // 地图坐标启用且已建立参考时上报地图坐标，否则上报原始局部坐标。
    // 【2026-12-10】calibrated 与"定位解固定"绑定：服务端只认 status=3 + calibrated=true
    // 才下发任务，把它绑到固定解等于让服务端自己"看不见能动"的狗 —— 比终端回了
    // REJECTED 再让服务端重试更省事，也避免"能连上但一发任务就被拒"的错觉。
    st.calibrated = _map.isActive() && _rtkFixed;

    // ---------- 位姿无效时禁止发"全 0 占位" ----------
    // 两种情况会让下面的位姿填充块跑不到/填不出东西：
    //   1) 狗链路断了（isConnected() 按 Dog/TimeoutMs=5s 收不到状态包就翻假）；
    //   2) 首包还没到，odom/姿态快照都还没成立。
    // 旧实现只在 dogConnected 分支里填位姿，于是这两种情况下整条报文 x/y/z/yaw
    // 全是 0，服务端直接把狗钉到地图原点。这里改为回填最后一帧有效位姿，
    // 并把 dogConnected=false 如实带出去，服务端据此"停住不动"。
    if (!st.dogConnected || !(_st.valid || _dog->odom().valid))
    {
        if (_hasLastGoodState)
        {
            DogProtocol::DogState cached = _lastGoodState;   // 位置/朝向沿用最后一帧有效值
            cached.dogConnected = st.dogConnected;           // 在线标志如实反映当前
            cached.controlAcquired = st.controlAcquired;
            cached.status = st.status;
            cached.calibrated = st.calibrated;
            return cached;
        }
        return st;   // 从来没有过有效位姿：返回全 0，但 dogConnected=false 供服务端识别
    }

    if (st.dogConnected)
    {
        const DogOdom &odom = _dog->odom();
        const DogImu &imu = _dog->imu();
        const DogFeedback &fb = _dog->feedback();
        const DogBattery &bat = _dog->battery();
        const DogBasic &basic = _dog->basic();

        // 位置取姿态快照：它已经是"抗跳变死推算 + 静置锚定修正"之后的值，
        // 与导航、地图显示同一份，避免上报的地图和狗实际位置各说各话。
        const double poseX = _st.valid ? _st.x : static_cast<double>(odom.position[0]);
        const double poseY = _st.valid ? _st.y : static_cast<double>(odom.position[1]);

        if (st.calibrated)
        {
            // 上报坐标与朝向同样取融合位姿（差分锚点 + 里程计增量）；
            // 融合未接管（UseForPose=false，当前默认）时用死推算位姿换地图坐标
            double fmx = 0.0;
            double fmy = 0.0;
            double fmyaw = 0.0;
            int fsrc = RtkFusion::SrcNone;
            if (_rtk.fusedMapPose(&fmx, &fmy, &fmyaw, &fsrc))
            {
                st.x = fmx;
                st.y = fmy;
                st.yaw = fmyaw;
            }
            else
            {
                _map.toMap(poseX, poseY, _yaw.yaw(),
                           &st.x, &st.y, &st.yaw);
            }
            st.z = odom.position[2];
        }
        else
        {
            st.x = poseX;
            st.y = poseY;
            st.z = odom.position[2];
            st.yaw = _yaw.yaw();
        }
        // 原始局部坐标永远上报（服务端用于地图/局部叠加对比）。
        // 已建立参考时上报"相对参考点的局部位移"，与地图 O 点对齐，
        // 服务端两套轨迹才能同框叠加；未建立参考时上报原始值。
        if (_map.isActive())
        {
            st.localX = poseX - _map.refLocalX();
            st.localY = poseY - _map.refLocalY();
        }
        else
        {
            st.localX = poseX;
            st.localY = poseY;
        }
        st.localYaw = _yaw.yaw();
        st.roll = imu.rpy[0];
        st.pitch = imu.rpy[1];

        // 字段名沿用既有协议，数值为狗原始局部参考系速度
        st.vWorldX = odom.vWorld[0];
        st.vWorldY = odom.vWorld[1];
        st.vWorldZ = odom.vWorld[2];
        st.yawRate = odom.omegaWorld[2];
        st.bodyVx = odom.vBody[0];
        st.bodyVy = odom.vBody[1];
        st.bodyVz = odom.vBody[2];

        if (bat.valid)
        {
            st.batteryPercent = bat.power;
            st.batteryVolt = bat.volt;
        }
        else if (basic.valid)
        {
            st.batteryPercent = static_cast<qint32>(basic.power);
        }
        st.temperature = basic.temperature;

        st.functionMode = static_cast<quint8>(qMax(0, fb.functionMode));
        st.controlMode = static_cast<quint8>(qMax(0, fb.controlMode));
        st.speedLevel = static_cast<quint8>(qMax(0, fb.speedLevel));
        st.faultCount = static_cast<quint8>(qMin(255, _dog->faults().size()));
    }

    // ---------- 位置口径：x/y 恒为经纬度，z 恒为 0（2026-12-09 定案）-----
    // 协议不加字段，复用 x/y/z 三个 double：
    //    x = 经度 lon（度）
    //    y = 纬度 lat（度）
    //    z = 0（服务端不参与高度，任何高度值都不要）
    // 不做二次 ENU 换算，服务端拿到什么就是接收机给什么；
    // yaw 是换算后的地图航向（0=东、顺时针，含 -155° 安装角），与位置同轴。
    // 差分断流（>500 ms 没有新帧）时不退回米制，冻在最后一帧经纬度。
    double rlat = 0.0;
    double rlon = 0.0;
    double ralt = 0.0;
    bool haveGeo = false;
    if (_rtk.rawGeodetic(&rlat, &rlon, &ralt)
        && _rtk.seen() && _rtk.lastRecvMs() > 0
        && (QDateTime::currentMSecsSinceEpoch() - _rtk.lastRecvMs()) < 500)
    {
        st.x = rlon;
        st.y = rlat;
        // 差分帧新鲜只说明"有数据"，不说明"解好"：定位解仍可能是单点/浮点。
        // calibrated 跟定位解走，解不达标时服务端不该按这份位置下发任务。
        // 【2026-12-11】geo 分支原来只判固定解、丢掉"地图参考已建立"这一条：
        // 参考没建起来时 calibrated 也可能是 true，而任务会被 [Map] 那道闸拒掉
        // （日志"参考未建立时=拒绝任务"），服务端就看到"说能发、发下去被拒"。
        // 现在三个分支统一：参考已建立 && 解达标，calibrated 才为 true。
        st.calibrated = _map.isActive() && _rtkFixed;
        double ryaw = 0.0;
        if (_rtk.lastFix(nullptr, nullptr, nullptr, &ryaw))
            st.yaw = ryaw;
        haveGeo = true;
    }
    if (haveGeo)
    {
        _lastGeoLon = st.x;
        _lastGeoLat = st.y;
        _hasLastGeo = true;
    }
    else if (_hasLastGeo)
    {
        st.x = _lastGeoLon;
        st.y = _lastGeoLat;
        // 位置是冻结帧：解已经掉了就别让服务端继续任务（重发也只会在闸门被拒）
        // 同上：解达标 且 参考已建立，两者缺一都不算可执行。
        st.calibrated = _map.isActive() && _rtkFixed;
    }
    else if (_map.isActive())
    {
        // 本次会话一帧经纬度都还没收到，但地图参考已由差分建立：
        // 地图米制就是"相对 CenterLat/Lon 的东/南偏移"，可以直接反算出经纬度。
        // 条件用 _map.isActive() 而不是 st.calibrated：后者现在跟固定解绑定，
        // 掉解时仍需要把米制位姿换成经纬度发出去（否则服务端会收到 3.2 这种米数）。
        double lon = 0.0;
        double lat = 0.0;
        mapMetersToGeo(st.x, st.y, 0.0,
                       _cfg.rtkCenterLon, _cfg.rtkCenterLat, _cfg.rtkCenterAlt,
                       &lon, &lat, nullptr);        st.x = lon;
        st.y = lat;
    }
    st.z = 0.0;   // 高度一律发 0

    // 本帧有效：记为最后一帧有效位姿（断连时用来回填）
    _lastGoodState = st;
    _hasLastGoodState = true;
    return st;
}

void ReportService::update()
{
    DogProtocol::TerminalStatus s;
    if (!_dog->isConnected())
        s = DogProtocol::TS_CONNECTING_DOG;
    else if (!_controlAcquired)
        s = DogProtocol::TS_DOG_CONNECTED;
    else if (_navigator.isActive() || _velCtrlActive)
        s = DogProtocol::TS_EXECUTING;
    else
        s = DogProtocol::TS_READY;

    if (s != _status)
    {
        _status = s;
        qInfo() << "[Main] 终端状态:" << terminalStatusText(_status);
    }
}

void ReportService::publishTaskResult(quint32 taskId, DogProtocol::MoveResult result,
                                       double remainingDist, const QString &message)
{
    DogProtocol::TaskFeedback fb;
    fb.taskId = taskId;
    fb.result = result;
    fb.remainingDist = remainingDist;
    fb.message = message;
    DogProtocol::DogState st = buildDogState();
    fb.currentX = st.x;
    fb.currentY = st.y;
    publishState();  // 顺带刷新最新位置

    QByteArray body;
    QDataStream out(&body, QIODevice::WriteOnly);
    out.setVersion(QDataStream::Qt_5_12);
    out << fb;
    DogProtocol::MessageHeader header(DogProtocol::MSG_TASK_FEEDBACK, _cfg.terminalId);
    const QByteArray packet = DogProtocol::packMessage(header, body);
    if (!_mq->publish(routingKeyFeedback(_cfg.terminalId), packet))
        stashPendingFeedback(taskId, packet);
    else
        dropPendingFeedbackFor(taskId);

    update();
}
