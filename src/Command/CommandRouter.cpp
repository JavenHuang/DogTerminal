// ============================================================
// 下行指令处理器 —— 实现
//
// 七类指令共用同一条骨架：解包 → 校验链路/控制权/任务冲突 → 驱动执行器 → 回执。
// 校验顺序刻意保持一致：先"狗是否在线"，再"控制权"，最后"是否与正在执行的任务冲突"，
// 这样回执里的拒绝原因总是最贴近现场的那一条。
// 坐标约定（2026-12-09 定案）：服务端下行任务点是经纬度（x=经度、y=纬度），
// 进入执行器前用 Rtk/CenterLat/CenterLon 投影成地图米制、再反变换为狗局部坐标。
// ============================================================
#include "Command/CommandRouter.h"

#include <cmath>
#include <QDataStream>
#include <QDateTime>
#include <QDebug>

#include "Common/DogText.h"
#include "Config/TerminalConfig.h"
#include "Control/AttitudeExecutor.h"
#include "Control/MotionState.h"
#include "Control/Navigator.h"
#include "Control/YawStabilizer.h"
#include "Convert/GeoPointTypes.h"
#include "Convert/MapTransform.h"
#include "DogLink/DogClientBase.h"
#include "DogLink/ZsibotDefs.h"
#include "Report/ReportService.h"

namespace
{

// 服务器下发点 → 终端内部局部米制（唯一入口，单点与整段路径共用）
//
// 口径由 [Map] ServerCoord 决定：
//   geo  ：(inX, inY) = (经度, 纬度)。用 Rtk/CenterLat/CenterLon 投影成地图米制
//          （x 东、y 南），再按地图参考变换到狗 odom 局部系。
//   map  ：(inX, inY) 已经是地图米制，直接 toLocal。
//   local：(inX, inY) 已是 odom 局部米制，原样返回。
// 返回 false 时 why 写原因（调用方回 MR_REJECTED），绝不"猜一个坐标继续跑"。
bool servPointToLocal(const TerminalConfig &cfg,
                      bool mapActive,
                      const MapTransform &map,
                      double inX, double inY,
                      double *mapX, double *mapY,
                      double *localX, double *localY,
                      QString *why)
{
    double mx = inX;
    double my = inY;
    if (cfg.mapServerCoordGeo)
    {
        // 经纬度必须真的是经纬度：反了 180/90 的、NaN 的，一律拒。
        if (!geoDegValid(inX, inY))
        {
            if (why)
                *why = QStringLiteral("下发点不是合法经纬度（%1, %2）："
                                      "确认服务端已按 ServerCoord=geo 下发")
                           .arg(inX, 0, 'f', 7).arg(inY, 0, 'f', 7);
            return false;
        }
        // 高度一律按中心点取（任务点不带高度，z 不参与平面导航）
        geoToMapMeters(inX, inY, cfg.rtkCenterAlt,
                       cfg.rtkCenterLon, cfg.rtkCenterLat, cfg.rtkCenterAlt,
                       &mx, &my, nullptr);
    }
    if (mapX) *mapX = mx;
    if (mapY) *mapY = my;

    if (mapActive && !map.params().serverLocalCoord)
        map.toLocal(mx, my, 0.0, localX, localY, nullptr);
    else
    {
        if (localX) *localX = mx;
        if (localY) *localY = my;
    }
    return true;
}

// 日志数值格式：经纬度要 7 位小数（1e-7°≈1cm），米制 2 位就够
QString numByCoord(bool geo, double v)
{
    return QString::number(v, 'f', geo ? 7 : 2);
}

}  // namespace

CommandRouter::CommandRouter(const TerminalConfig &cfg, Navigator &navigator,
                             AttitudeExecutor &attitude, MapTransform &map, YawStabilizer &yaw,
                             DogClientBase *&dog, bool &controlAcquired, bool &velCtrlActive,
                             ReportService &report, double &velFwd, double &velTurn,
                             double &velShift, CommandHost &host, MotionState &state)
    : _cfg(cfg), _navigator(navigator), _attitude(attitude), _map(map), _yaw(yaw),
      _dog(dog), _controlAcquired(controlAcquired), _velCtrlActive(velCtrlActive),
      _report(report), _velFwd(velFwd), _velTurn(velTurn), _velShift(velShift), _host(host),
      _st(state)
{
    // 记录构造时刻，作为"启动静默期"的起点
    _bootMs = QDateTime::currentMSecsSinceEpoch();
}

// ============================================================
// 差分定位解门槛：不达 [Rtk] FixMinState（默认只认固定解）就拒绝任务。
//
// 为什么单独一道：现场 KSXT 里"定向已固定、定位还是单点"很常见（RTCM 没
// 喂进来时位置只能单点），此时航向可用、位置却有米级漂移，拿它走路径整段
// 都会偏。帧新鲜（rtkFixFresh）不等于解好，两道闸各管一件事。
// ============================================================
bool CommandRouter::rtkFixGate(const QString &what, quint32 taskId)
{
    qint64 age = -1;
    if (_host.rtkPosFixed(&age))
        return true;

    const QString why = (age < 0)
        ? QStringLiteral("差分定位未就绪（还没收到 KSXT 解状态），不能执行%1").arg(what)
        : QStringLiteral("差分未固定（定位解状态不达标，状态帧 %1ms 前更新），不能执行%2")
              .arg(age).arg(what);
    qWarning().noquote() << QStringLiteral("[Main] 拒绝 task%1：%2").arg(taskId).arg(why);
    _report.publishFeedback(taskId, DogProtocol::MR_REJECTED, why);
    _report.update();
    return false;
}

void CommandRouter::handleAttitudeCmd(const QByteArray &body)
{
    QDataStream in(body);
    in.setVersion(QDataStream::Qt_5_12);
    DogProtocol::AttitudeCmd cmd;
    in >> cmd;
    if (in.status() != QDataStream::Ok)
    {
        qWarning() << "[Main] AttitudeCmd 解析失败";
        return;
    }

    const DogProtocol::AttitudeAction action =
        static_cast<DogProtocol::AttitudeAction>(cmd.action);
    qInfo() << "[Main] 收到姿态命令 action=" << cmd.action;

    // 申请控制权走专用流程
    if (action == DogProtocol::AA_REQUEST_CONTROL)
    {
        _host.beginControlAcquire();
        return;
    }

    // 急停任何时刻都允许
    if (action == DogProtocol::AA_EMERGENCY_STOP)
    {
        if (_navigator.isActive())
            _host.cancelActiveTask(DogProtocol::MR_FAILED, QStringLiteral("急停"));
        _host.exitVelocityMode(false);
        _dog->sendCmd(Zsibot::CMD_EMERGENCY_STOP);
        _report.update();
        return;
    }

    // 任务执行中忽略其余姿态命令，避免相互干扰
    if (_navigator.isActive() || _velCtrlActive)
    {
        const QString reason = QStringLiteral("任务执行中，忽略姿态命令 %1").arg(action);
        qWarning() << "[Main]" << reason;
        _report.publishFeedback(0, DogProtocol::MR_REJECTED, reason);
        return;
    }

    // 【标定配套动作窗口】见 CommandRouter.h：被拒的标定之后，面板还会补发
    // 站立/卧倒与"转到朝东"。这些不是任务，执行它们只会让狗白动一下。
    if (_calibTailUntilMs > 0
        && QDateTime::currentMSecsSinceEpoch() < _calibTailUntilMs)
    {
        qWarning().noquote()
            << QStringLiteral("[Main] 忽略标定配套姿态命令 action=%1（本次启动已标定，"
                              "标定面板配套动作不作执行）").arg(cmd.action);
        _report.publishFeedback(0, DogProtocol::MR_REJECTED,
                                QStringLiteral("本次启动已标定，忽略标定配套姿态命令"));
        return;
    }

    _attitude.execute(action);
}

void CommandRouter::handleMoveCmd(const QByteArray &body)
{
    QDataStream in(body);
    in.setVersion(QDataStream::Qt_5_12);
    DogProtocol::MoveCmd cmd;
    in >> cmd;
    if (in.status() != QDataStream::Ok)
    {
        qWarning() << "[Main] MoveCmd 解析失败";
        return;
    }

    // ---- 启动静默期：丢弃 MQ retained 的旧任务（同 handleMovePathCmd）----
    {
        const qint64 elapsedMs = QDateTime::currentMSecsSinceEpoch() - _bootMs;
        const qint64 ignoreMs = _cfg.navParams.startupIgnoreMs;
        // 【2026-12-08 现场回归】同 handleMovePathCmd：静默期内一律拒。
        if (ignoreMs > 0 && elapsedMs < ignoreMs)
        {
            if (!_startupIgnoreLogged)
            {
                _startupIgnoreLogged = true;
                qWarning().noquote()
                    << QStringLiteral("[Main] 启动静默期 %1ms 内收到单点 task%2（启动后 %3ms）"
                                      "→ 视为上一次会话的残留任务，丢弃不执行")
                           .arg(ignoreMs).arg(cmd.taskId).arg(elapsedMs);
            }
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                    QStringLiteral("启动静默期内不执行（残留任务）"));
            return;
        }
    }

    if (!dogReadyForTask())
    {
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, QStringLiteral("机器狗未连接"));
        return;
    }
    if (!_controlAcquired)
    {
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, QStringLiteral("未取得SDK控制权"));
        return;
    }

    // ---- 地图参考闸门（单点移动）----
    // toLocal 在 isActive()==false 时直接返回原值（MapTransform.cpp L160）：
    // 地图参考未建立 → 服务端的地图坐标会被当局部坐标用，目标点整体偏一个原点平移。
    {
        const bool mapRefRequired = _cfg.mapRequireReference
                                    && _map.params().enabled
                                    && !_map.params().serverLocalCoord;
        if (mapRefRequired && !_map.isActive())
        {
            qWarning().noquote() << QStringLiteral(
                "[Main] 拒绝单点移动 task%1：地图参考未建立（差分自动标定未完成），"
                "服务端目标(%2, %3) 无法换算：等参考建立后请重发")
                .arg(cmd.taskId)
                .arg(cmd.x, 0, 'f', _cfg.mapServerCoordGeo ? 7 : 2)
                .arg(cmd.y, 0, 'f', _cfg.mapServerCoordGeo ? 7 : 2);
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                    QStringLiteral("地图参考未建立（差分自动标定未完成），等参考建立后重发"));
            return;
        }
    }
    // ---- 差分定位解闸门（单点移动）----
    // 位置必须已是 RTK 固定解（[Rtk] FixMinState 可放宽到浮点），否则整段偏。
    if (!rtkFixGate(QStringLiteral("单点移动"), cmd.taskId))
        return;

    // ---- 差分角度口径（不做"朝东校验"）----
    // 差分给的是绝对航向：0=正东、顺时针 0~360（90=南、270=北），与地图系同轴，
    // 因此地图角 = 差分角（零位恒 0，见 MainController::resetMapReference）。
    // 标定只在启动时做一次（差分稳定后自动建参考），运行期不重标定。

    // 速度与到达半径：服务端下发值优先，下发 0（或负值）视为"用终端默认"。
    //
    // 【2026-11-27 口径变更：速度不再被终端上限压】
    // 现场要求"服务端下发多少就执行多少，例如 2m/s"。所以
    //   Nav/MaxLinearSpeed = 0  → 完全不钳，直接采用服务端值；
    //   Nav/MaxLinearSpeed > 0  → 仍作为安全上限钳位（原行为）。
    // 这里保留钳位代码但默认走"不钳"路径，现场想限速只改 ini，不用改代码。
    // 风险提示：满速 walk 步态左右腿不同步时狗会自转（弧半径 v/ω≈1.8m），
    // 表现为"直线走成大圈"；那是步态/机械层面，终端只能靠控制律部分补偿。
    double maxSpeed = (cmd.maxSpeed > 0.0) ? cmd.maxSpeed
                                          : _cfg.navParams.maxLinearSpeed;
    if (maxSpeed <= 0.0)
        maxSpeed = 1.0;                  // 服务端与 ini 都没给：兜底 1.0
    const double capSpeed = _cfg.navParams.maxLinearSpeed;
    if (capSpeed > 0.0 && maxSpeed > capSpeed)
        maxSpeed = capSpeed;
    double arriveRadius = (cmd.arriveRadius > 0.0)
                              ? cmd.arriveRadius
                              : _navigator.params().arriveRadiusDefault;
    // 服务端常下发 1.00m，会把终端默认值盖掉，导致每次停在离末点 1m。
    // 按 Nav/ArriveRadiusMax 钳位（现场配 0.30），服务端要更细可给 0.2~0.3。
    const double arriveMax = _cfg.navParams.arriveRadiusMax;
    // 【2026-12-04 改回钳位】服务端固定下发 1.00m，而位姿还要按链路延迟做
    // v·τ 外推 —— 12-04 17:42 现场：真值离终点还有 2.41m，终端已经报
    // "剩余 0.949m 已到达" 停车，等于每段都差 2m 没走到。
    // 精度预算 ≤1m，半径本身不能吃掉整个预算：按 ArriveRadiusMax(0.5) 钳位，
    // 不改 UIEDC，最多在日志里提示。
    if (arriveMax > 0.0 && arriveRadius > arriveMax)
    {
        // 【2026-12-17】服务端固定发 1.00m、终端按上限 0.30m 执行，这是"更严"，
        // 不是故障：服务端半径只当上限用，落点 0.33~0.40m 在它 1m 口径内还有余量。
        // 原来每发一条任务就 W 一次，把真问题埋掉了 —— 降成 I 级、60s 一次。
        static qint64 s_lastClampLogMs = 0;
        const qint64 tNow = QDateTime::currentMSecsSinceEpoch();
        if ((tNow - s_lastClampLogMs) > 60000)
        {
            s_lastClampLogMs = tNow;
            qInfo().noquote()
                << QStringLiteral("[Nav] 服务端到达半径 %1m，终端按上限 %2m 执行"
                                  "（更严，不影响服务端 1m 口径验收）")
                       .arg(arriveRadius, 0, 'f', 2).arg(arriveMax, 0, 'f', 2);
        }
        arriveRadius = arriveMax;
    }

    // 坐标口径：geo（默认）= 经纬度 → 投影成地图米制 → 参考变换到局部；
    //            map = 地图米制直接反变换；local = 已是局部米制，原样。
    // 单点与整段路径共用 servPointToLocal，两条入口不会各算一套。
    double targetX = cmd.x;
    double targetY = cmd.y;
    double targetMapX = cmd.x;
    double targetMapY = cmd.y;
    {
        QString why;
        if (!servPointToLocal(_cfg, _map.isActive(), _map, cmd.x, cmd.y,
                              &targetMapX, &targetMapY, &targetX, &targetY, &why))
        {
            qWarning().noquote()
                << QStringLiteral("[Nav] 拒绝单点 task%1：%2").arg(cmd.taskId).arg(why);
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, why);
            _report.update();
            return;
        }
    }
    const bool geo = _cfg.mapServerCoordGeo;
    // 【口径自检 2026-12-09】经纬度模式下，若服务端其实还在发米制（-2.25, -11.06 这种
    // 也落在 ±180/±90 内，单看数值分不出来），换算出来会是一个离本机几万公里的点。
    // 现场就在场馆里，任何 >2km 的目标都只可能是口径错，直接拒，别让狗照它跑。
    if (geo && _st.valid)
    {
        const double farM = std::hypot(targetX - _st.x, targetY - _st.y);
        if (farM > 2000.0)
        {
            const QString why = QStringLiteral(
                "目标距本机 %1km：服务端很可能仍在按米制下发，"
                "把 Map/ServerCoord 改回 map 或让服务端改发经纬度").arg(farM / 1000.0, 0, 'f', 1);
            qWarning().noquote()
                << QStringLiteral("[Nav] 拒绝单点 task%1：%2").arg(cmd.taskId).arg(why);
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, why);
            _report.update();
            return;
        }
    }
    // 服务端原值、地图米制、局部值三段分开打，避免把局部坐标误读成"服务端下发值"
    qInfo().noquote()
        << QStringLiteral("[Nav] 下发单点 task%1：服务端%2 → 地图米(%3, %4) → 局部(%5, %6) %7")
              .arg(cmd.taskId)
              .arg(geo ? QStringLiteral("经纬(%1, %2)")
                             .arg(numByCoord(true, cmd.x)).arg(numByCoord(true, cmd.y))
                       : QStringLiteral("(%1, %2)")
                             .arg(numByCoord(false, cmd.x)).arg(numByCoord(false, cmd.y)))
              .arg(targetMapX, 0, 'f', 2).arg(targetMapY, 0, 'f', 2)
              .arg(targetX, 0, 'f', 2).arg(targetY, 0, 'f', 2)
              .arg(geo ? QStringLiteral("[geo→map→local]")
                       : ((_map.isActive() && !_map.params().serverLocalCoord)
                              ? QStringLiteral("[map→local]")
                              : QStringLiteral("[原样]")));

    // wasActive/taskId/softArrived 必须在 start() 之前取，否则拿到的是新任务。
    const bool wasActive = _navigator.isActive();
    const quint32 prevTaskId = _navigator.taskId();
    const bool prevSoftArrived = _navigator.isSoftArrived();

    // 【近目标去重】新任务目标与在途任务目标相距 <1.00m 时，不接受新任务，
    // 继续执行旧任务：不改任务号、不重启导航、不重设阶段。
    // 服务端已按同一口径（目标变化不足 1m 不重复下发）做了拦截，这里是第二道保险，
    // 避免上游偶尔抖动时把在途任务打断、让狗原地再转一遍。
    if (wasActive && prevTaskId != 0 && !prevSoftArrived)
    {
        const double dxSame = targetX - _navigator.targetLocalX();
        const double dySame = targetY - _navigator.targetLocalY();
        const double sameDist = std::sqrt(dxSame * dxSame + dySame * dySame);
        const double sameTol = 1.00;
        if (sameDist < sameTol)
        {
            qInfo().noquote()
                << "[Main] 忽略 task" << cmd.taskId << "：与在途 task"
                << prevTaskId << "目标只差" << QString::number(sameDist, 'f', 2)
                << "m（<" << sameTol << "m）→ 继续执行旧任务";
            return;
        }
    }

    // 停掉速度直控，切导航
    _host.exitVelocityMode(true);

    // 【无缝切目标】Navigator::start() 只重设 phase/target/params，
    // 不 emit stopRequested/finished，不触发停车。
    // 狗 update 下一拍就按新目标算 headingErr → 输出新方向 → 无缝变向继续走。
    // 这样服务器可以在"快到 A 点时"提前下发任务 B，无需等到达判定 + feedback 往返。
    // 旧任务由下面的 MR_CANCELLED 单独结束，不继承 ARRIVED/FAILED 语义。
    _navigator.start(cmd.taskId, targetX, targetY, maxSpeed, arriveRadius, cmd.timeoutMs);

    // 被抢占的旧任务补一条结束事件：狗不停车，所以这条只表示"旧任务不再执行"。
    // 软到达（已发过 MR_ARRIVED）的旧任务不再补发，避免同一任务两次结束。
    // 旧任务若还卡在"等到点锚点再报 ARRIVED"的窗口里，按取消收尾（held=true），
    // 避免新任务已开跑之后才冒出旧任务的迟到到达。
    if (prevTaskId != 0 && prevTaskId != cmd.taskId)
    {
        const QString why = QStringLiteral("被 task %1 抢占").arg(cmd.taskId);
        const bool held = _host.cancelPendingArrive(prevTaskId, why);
        if (wasActive && !prevSoftArrived && !held)
            _report.publishFeedback(prevTaskId, DogProtocol::MR_CANCELLED, why);
    }

    const QString srvX = numByCoord(geo, cmd.x);
    const QString srvY = numByCoord(geo, cmd.y);
    const QString coordTag = geo ? QStringLiteral("经纬") : QStringLiteral("地图");
    _report.publishFeedback(cmd.taskId, DogProtocol::MR_ACCEPTED,
                            QStringLiteral("%1目标(%2, %3)").arg(coordTag).arg(srvX).arg(srvY));
    _report.update();
    qInfo().noquote()
        << QStringLiteral("[Main] 导航启动 task %1%2 %3目标(%4, %5) → 局部(%6, %7)")
               .arg(cmd.taskId)
               .arg(wasActive ? QStringLiteral("(抢占正在执行的任务)") : QString())
               .arg(coordTag)
               .arg(srvX)
               .arg(srvY)
               .arg(targetX, 0, 'f', 2)
               .arg(targetY, 0, 'f', 2);
}

// ============================================================
// 整段路径指令（MSG_MOVE_PATH_CMD）
//
// 与 MoveCmd 的区别：MoveCmd 一次只给一个点，走完就停、等下一拍；
// 本指令一次给整条航迹，终端自己按点推进：
//   - 中间航点：距离 < passRadius 或已越过 → 切下一点，不停车；
//   - 换点转角 > Nav/PathTurnStopDeg → 停一次原地转正（Phase_Align）；
//   - 末点：按 arriveRadius 判到达，到达停车并回 MR_ARRIVED。
// 坐标口径与 MoveCmd 一致：默认 ServerCoord=geo，即下发的 (x, y) 是 (经度, 纬度)。
// ============================================================
void CommandRouter::handleMovePathCmd(const QByteArray &body)
{
    QDataStream in(body);
    in.setVersion(QDataStream::Qt_5_12);
    DogProtocol::MovePathCmd cmd;
    in >> cmd;
    if (in.status() != QDataStream::Ok)
    {
        qWarning() << "[Main] MovePathCmd 解析失败";
        return;
    }
    if (cmd.xs.isEmpty() || cmd.xs.size() != cmd.ys.size())
    {
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                QStringLiteral("路径指令非法（点数=%1）")
                                    .arg(cmd.xs.size()));
        return;
    }

    // ---- 启动静默期：丢掉"上一次会话遗留在 MQ 上的旧任务" ----
    // UIEDC 以 retained 消息发任务，终端一订阅 broker 就立刻收到旧任务，
    // 现场表现是"程序一启动狗自己就走了"。启动后 StartupIgnoreMs 内一律不执行。
    {
        const qint64 elapsedMs = QDateTime::currentMSecsSinceEpoch() - _bootMs;
        const qint64 ignoreMs = _cfg.navParams.startupIgnoreMs;
        // 【2026-12-08 现场回归】11-29 把它改成"静默期内且参考未建立才拒"，
        // 但自动标定 1.8s 就把参考建好了，于是上一次会话的残留任务在 2s 时
        // 照样被接受（17:51:11 task8 就是这样让狗在启动 2s 后自己起步的）。
        // 恢复为静默期内一律拒：参考建得再快也不代表这条任务是新的。
        if (ignoreMs > 0 && elapsedMs < ignoreMs)
        {
            if (!_startupIgnoreLogged)
            {
                _startupIgnoreLogged = true;
                qWarning().noquote()
                    << QStringLiteral("[Main] 启动静默期 %1ms 内收到路径 task%2（启动后 %3ms）"
                                      "→ 视为上一次会话的残留任务，丢弃不执行")
                           .arg(ignoreMs).arg(cmd.taskId).arg(elapsedMs);
            }
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                    QStringLiteral("启动静默期内不执行（残留任务）"));
            return;
        }
    }
    if (!dogReadyForTask())
    {
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                QStringLiteral("机器狗未连接"));
        return;
    }
    if (!_controlAcquired)
    {
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                QStringLiteral("未取得SDK控制权"));
        return;
    }

    // ---- 地图参考闸门（整段路径）----
    // 同单点移动：参考未建立时 needMapToLocal 为假，服务端地图坐标会被当局部坐标
    // 整段搬进导航，轨迹整体偏移一个原点平移，且航向基准还是狗端自漂值。
    {
        const bool mapRefRequired = _cfg.mapRequireReference
                                    && _map.params().enabled
                                    && !_map.params().serverLocalCoord;
        if (mapRefRequired && !_map.isActive())
        {
            qWarning().noquote() << QStringLiteral(
                "[Main] 拒绝路径任务 task%1（%2 点，终点(%3, %4)）："
                "地图参考未建立（差分自动标定未完成），坐标无法换算：等参考建立后请重发")
                .arg(cmd.taskId).arg(cmd.xs.size())
                .arg(cmd.xs.isEmpty() ? 0.0 : cmd.xs.last(), 0, 'f', _cfg.mapServerCoordGeo ? 7 : 2)
                .arg(cmd.ys.isEmpty() ? 0.0 : cmd.ys.last(), 0, 'f', _cfg.mapServerCoordGeo ? 7 : 2);
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                    QStringLiteral("地图参考未建立（差分自动标定未完成），等参考建立后重发"));
            return;
        }
    }
    // ---- 差分定位解闸门（整段路径）----
    if (!rtkFixGate(QStringLiteral("整段路径"), cmd.taskId))
        return;

    // 速度：服务端下发多少就执行多少（Nav/MaxLinearSpeed=0 时完全不钳，
    // 非 0 时仍作为安全上限；理由与 handleMoveCmd 同段注释一致）
    double maxSpeed = (cmd.maxSpeed > 0.0) ? cmd.maxSpeed
                                          : _cfg.navParams.maxLinearSpeed;
    if (maxSpeed <= 0.0)
        maxSpeed = 1.0;                  // 服务端与 ini 都没给：兜底 1.0
    const double capSpeed = _cfg.navParams.maxLinearSpeed;
    if (capSpeed > 0.0 && maxSpeed > capSpeed)
        maxSpeed = capSpeed;
    double arriveRadius = (cmd.arriveRadius > 0.0)
                              ? cmd.arriveRadius
                              : _navigator.params().arriveRadiusDefault;
    // 服务端常下发 1.00m，会把终端默认值盖掉，导致每次停在离末点 1m。
    // 按 Nav/ArriveRadiusMax 钳位（现场配 0.30），服务端要更细可给 0.2~0.3。
    const double arriveMax = _cfg.navParams.arriveRadiusMax;
    // 【2026-12-04 改回钳位】服务端固定下发 1.00m，而位姿还要按链路延迟做
    // v·τ 外推 —— 12-04 17:42 现场：真值离终点还有 2.41m，终端已经报
    // "剩余 0.949m 已到达" 停车，等于每段都差 2m 没走到。
    // 精度预算 ≤1m，半径本身不能吃掉整个预算：按 ArriveRadiusMax(0.5) 钳位，
    // 不改 UIEDC，最多在日志里提示。
    if (arriveMax > 0.0 && arriveRadius > arriveMax)
    {
        // 【2026-12-17】服务端固定发 1.00m、终端按上限 0.30m 执行，这是"更严"，
        // 不是故障：服务端半径只当上限用，落点 0.33~0.40m 在它 1m 口径内还有余量。
        // 原来每发一条任务就 W 一次，把真问题埋掉了 —— 降成 I 级、60s 一次。
        static qint64 s_lastClampLogMs = 0;
        const qint64 tNow = QDateTime::currentMSecsSinceEpoch();
        if ((tNow - s_lastClampLogMs) > 60000)
        {
            s_lastClampLogMs = tNow;
            qInfo().noquote()
                << QStringLiteral("[Nav] 服务端到达半径 %1m，终端按上限 %2m 执行"
                                  "（更严，不影响服务端 1m 口径验收）")
                       .arg(arriveRadius, 0, 'f', 2).arg(arriveMax, 0, 'f', 2);
        }
        arriveRadius = arriveMax;
    }

    // 坐标口径：与单点移动同一个入口 servPointToLocal ——
    //   geo（默认）逐点 (经度, 纬度) → 地图米 → 局部；
    //   map 逐点 toLocal；local 原样。
    // 任何一点不合法就整条拒掉：宁可让服务端重发，也不能拿错坐标让狗跑。
    const bool needMapToLocal = _map.isActive() && !_map.params().serverLocalCoord;
    const bool geo = _cfg.mapServerCoordGeo;
    QVector<QPointF> localPts;
    localPts.reserve(cmd.xs.size());
    double lastMapX = 0.0;
    double lastMapY = 0.0;
    for (int i = 0; i < cmd.xs.size(); ++i)
    {
        double mx = cmd.xs.at(i);
        double my = cmd.ys.at(i);
        double lx = mx;
        double ly = my;
        QString why;
        if (!servPointToLocal(_cfg, _map.isActive(), _map,
                              cmd.xs.at(i), cmd.ys.at(i), &mx, &my, &lx, &ly, &why))
        {
            qWarning().noquote()
                << QStringLiteral("[Nav] 拒绝路径 task%1（第%2点）：%3")
                       .arg(cmd.taskId).arg(i + 1).arg(why);
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, why);
            _report.update();
            return;
        }
        localPts.append(QPointF(lx, ly));
        if (i + 1 == cmd.xs.size())
        {
            lastMapX = mx;
            lastMapY = my;
        }
    }

    // 【口径自检 2026-12-09】同单点：经纬度模式下整条路径都必须落在场馆内（<2km），
    // 否则说明服务端还在发米制（数值虽在 ±180/±90 内，换算后离本机几万公里）。
    if (geo && _st.valid && !localPts.isEmpty())
    {
        double farM = 0.0;
        for (const QPointF &p : localPts)
            farM = qMax(farM, std::hypot(p.x() - _st.x, p.y() - _st.y));
        if (farM > 2000.0)
        {
            const QString why = QStringLiteral(
                "路径最远点距本机 %1km：服务端很可能仍在按米制下发，"
                "把 Map/ServerCoord 改回 map 或让服务端改发经纬度").arg(farM / 1000.0, 0, 'f', 1);
            qWarning().noquote()
                << QStringLiteral("[Nav] 拒绝路径 task%1：%2").arg(cmd.taskId).arg(why);
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, why);
            _report.update();
            return;
        }
    }

    // 服务端原值、地图米制、局部值必须分开打。局部坐标系的数值本来就在 10~20 的量级
    // （参考局部约 (15.5, 1.5)），而地图米制在 ±7；经纬度又是 1e-7 量级的小数。
    // 只打其中一段，很容易被误读成"服务端下发了 8.91"——这个误判真实发生过。
    if (!cmd.xs.isEmpty())
    {
        const int last = cmd.xs.size() - 1;
        qInfo().noquote()
            << QStringLiteral("[Nav] 下发路径 task%1：%2 点 · 服务端首(%3, %4) 末(%5, %6)"
                              " → 地图米末(%7, %8) → 局部首(%9, %10) 末(%11, %12) %13")
                  .arg(cmd.taskId)
                  .arg(cmd.xs.size())
                  .arg(numByCoord(geo, cmd.xs.first())).arg(numByCoord(geo, cmd.ys.first()))
                  .arg(numByCoord(geo, cmd.xs.at(last))).arg(numByCoord(geo, cmd.ys.at(last)))
                  .arg(lastMapX, 0, 'f', 2).arg(lastMapY, 0, 'f', 2)
                  .arg(localPts.first().x(), 0, 'f', 2).arg(localPts.first().y(), 0, 'f', 2)
                  .arg(localPts.at(last).x(), 0, 'f', 2).arg(localPts.at(last).y(), 0, 'f', 2)
                  .arg(geo ? QStringLiteral("[geo→map→local]")
                           : (needMapToLocal ? QStringLiteral("[map→local]")
                                             : QStringLiteral("[原样·服务端已是局部坐标]")));
    }

    const bool wasActive = _navigator.isActive();
    const quint32 prevTaskId = _navigator.taskId();
    const bool prevSoftArrived = _navigator.isSoftArrived();

    // ============================================================
    // 【首点一致性闸门 · 2026-12-08 现场】
    // 服务端下发的整段路径是"从它以为的狗当前位置"开始的。若服务端位置过期
    // （参考系/上报口径不一致），首点会离狗几米到几十米：
    //   17:51:11 task8 首点距狗 21.4m（末点正是上一次失败的那个目标），
    //   分段直线只看"段方向"，于是按 171° 直行 —— 目标在 -12° 方向，
    //   狗越走离目标越远（15.4 → 17.4m），现场看到的就是"发任务后兜大圈"。
    // 正常任务的首点一定贴着狗（17:52:17 task1 首点与差分位姿差 0.02m）。
    // 所以首点离开 3m 就直接拒，让服务端刷新位置后重发，别让狗照着错起点跑。
    // ============================================================
    if (needMapToLocal && _st.valid && !localPts.isEmpty())
    {
        const double leadD = std::hypot(localPts.first().x() - _st.x,
                                        localPts.first().y() - _st.y);
        // 【阈值 3.0m → 8.0m · 2026-12-21 19:00 现场"连续两次不走了"】
        // 12-08 那条 21.4m 是参考系/上报口径错乱，必须拒（十几米量级）；
        // 但 3m 这个门槛把"狗自己走出来的 3~5m 真实偏移"也一起拒了，后果是死锁：
        //   18:57:21 task4 硬停后狗停在离路径首点 3.0~5.5m 处，
        //     服务端每 0.5s 重发同一条路径 → task5..task49 连续 45 次全被拒，
        //     25s 内狗一步没动，直到 MQ 505 把链路拽断；
        //   18:59:37 task53 硬停后同样卡在 3.1m，
        //     task54..task153 连续 100 次全被拒，一直站到用户 Ctrl-C（49s）。
        // 3~8m 时正确的动作不是拒绝，而是"先回到路径起点"——路径首点本来就是
        // 合法目标，SimpleLeg 会先原地对准再走，横距/航向都由段线自己收敛。
        // 所以：>8m 仍判服务端过期（拒绝重发）；3~8m 接受并打一条 I 日志留档。
        if (leadD > 8.0)
        {
            qWarning().noquote()
                << QStringLiteral("[Main] 拒绝路径 task%1：首点(%2, %3) 距本机位姿 %4m "
                                  "（服务端位置/参考已过期），请刷新后重发")
                       .arg(cmd.taskId)
                       .arg(localPts.first().x(), 0, 'f', 2)
                       .arg(localPts.first().y(), 0, 'f', 2)
                       .arg(leadD, 0, 'f', 1);
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                    QStringLiteral("路径首点距本机 %1m，服务端位置已过期")
                                        .arg(leadD, 0, 'f', 1));
            _report.update();
            return;
        }
        if (leadD > 3.0)
        {
            qInfo().noquote()
                << QStringLiteral("[Main] 路径 task%1 首点距本机 %2m（>3m 但在 8m 内）："
                                  "按路径起点先回切，不拒绝")
                       .arg(cmd.taskId)
                       .arg(leadD, 0, 'f', 1);
        }
    }

    // 【同路径截短去重】服务端每拍会把已走过的前导点从路径里挤掉，末点不变 ——
    // 路径"看着变了"。若每拍都接受，狗就每拍被重新指派一次：现场表现为走走停停、
    // 甚至掉头去追已经走过的最前面那个点。
    // 判据：新路径的每一个点都落在旧路径折线上（点到线段距离 ≤ 0.30m），
    // 且新路径点数不多于旧路径 → 它只是同一条路径被截短，忽略。
    if (wasActive && prevTaskId != 0)
    {
        const QVector<QPointF> &oldPts = _navigator.getPath();
        if (oldPts.size() >= 2 && !localPts.isEmpty()
            && localPts.size() <= oldPts.size())
        {
            bool allOnOld = true;
            for (const QPointF &np : localPts)
            {
                double bestD = 1e9;
                for (int i = 0; i + 1 < oldPts.size(); ++i)
                {
                    const QPointF a = oldPts.at(i);
                    const QPointF b = oldPts.at(i + 1);
                    const double vx = b.x() - a.x();
                    const double vy = b.y() - a.y();
                    const double len2 = vx * vx + vy * vy;
                    double t = 0.0;
                    if (len2 > 1e-9)
                    {
                        t = ((np.x() - a.x()) * vx + (np.y() - a.y()) * vy) / len2;
                        t = (t < 0.0) ? 0.0 : (t > 1.0 ? 1.0 : t);
                    }
                    const double d = std::hypot(np.x() - (a.x() + t * vx),
                                                np.y() - (a.y() + t * vy));
                    if (d < bestD) bestD = d;
                    if (bestD <= 0.30) break;
                }
                if (bestD > 0.30)
                {
                    allOnOld = false;
                    break;
                }
            }
            if (allOnOld)
            {
                qInfo().noquote()
                    << "[Main] 忽略路径 task" << cmd.taskId
                    << "：全部点落在在途 task" << prevTaskId
                    << "的路径线上（服务端挤前导点后的同一条路径）→ 继续执行旧任务";
                return;
            }
        }
    }

    if (localPts == _navigator.getPath())
    {
        qInfo().noquote()
            << "[Main] 忽略路径 task" << cmd.taskId << "：首点与在途 task"
            << prevTaskId << "继续执行旧任务，任务路径重复";
        return;
    }

    // 【失败冷却】刚因"偏离目标过远"硬停车过的同一末点，8s 内拒绝重发。
    // 现场链条：17:25:16 task3 偏离 21m 硬停车 → 1s 后服务端发 task4（同末点）
    // → 直接起步 → 现场只能 Ctrl-C。空跑一次比乱走一次代价小得多。
    if (!_navigator.isActive() && _navigator.abortCooldown(localPts.last(), nowMs()))
    {
        qWarning().noquote()
            << QStringLiteral("[Main] 拒绝路径 task %1：末点(%2, %3) 与刚失败停车的"
                              "目标相同，处于 8s 冷却期")
                   .arg(cmd.taskId)
                   .arg(localPts.last().x(), 0, 'f', 2)
                   .arg(localPts.last().y(), 0, 'f', 2);
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                QStringLiteral("同一目标刚失败停车，冷却 8s 内不重启"));
        _report.update();
        return;
    }

    // 【重复微任务·已在点上 · 2026-12-09 现场】
    // 17:25:24→17:25:35 的日志：服务端每 1~2s 重发一条"当前位置 → 同一末点"的
    // 2 点路径（task2..task8，末点全是 (-4.01, 0.00)），首点就是狗现在的位姿。
    // 这既不是新航点，也不是新任务，是"它认为还没到点上"的重试。
    // 若照旧启动导航：Navigator 重新记一段、按新方向先原地对准，狗就在点上
    // 原地扭一下、再蹭几十厘米 —— 现场看到的是"到了第一个点就不走了，后面的
    // 点一个也没来"。这里直接回"到达（已在点上）"，把下一段留给服务端推进。
    if (!_navigator.isActive() && _st.valid && !localPts.isEmpty())
    {
        const QPointF &goal = localPts.last();
        const double dGoal = std::hypot(goal.x() - _st.x, goal.y() - _st.y);
        if (dGoal <= 0.25)
        {
            qWarning().noquote()
                << QStringLiteral("[Main] 路径 task%1 的末点就在脚下（距 %2m）："
                                  "按服务端重发的同一目标处理，直接回到达、不再起第二段")
                       .arg(cmd.taskId).arg(dGoal, 0, 'f', 2);
            _report.publishTaskResult(cmd.taskId, DogProtocol::MR_ARRIVED, dGoal,
                                      QStringLiteral("已在目标点上（同一末点重发），未再移动"));
            _report.update();
            return;
        }
    }

    _host.exitVelocityMode(true);
    _navigator.startPath(cmd.taskId, localPts, maxSpeed, arriveRadius,
                         cmd.passRadius, cmd.timeoutMs);

    if (prevTaskId != 0 && prevTaskId != cmd.taskId)
    {
        const QString why = QStringLiteral("被 task %1 抢占").arg(cmd.taskId);
        const bool held = _host.cancelPendingArrive(prevTaskId, why);
        if (wasActive && !prevSoftArrived && !held)
            _report.publishFeedback(prevTaskId, DogProtocol::MR_CANCELLED, why);
    }

    _report.publishFeedback(cmd.taskId, DogProtocol::MR_ACCEPTED,
                            QStringLiteral("%1路径 %2 点，末点(%3, %4)")
                                .arg(_map.isActive() ? QStringLiteral("地图")
                                                     : QStringLiteral("局部"))
                                .arg(localPts.size())
                                .arg(cmd.xs.last(), 0, 'f', 2)
                                .arg(cmd.ys.last(), 0, 'f', 2));
    _report.update();
    qInfo().noquote()
        << QStringLiteral("[Main] 路径任务启动 task %1%2：%3 点 首点(%4, %5) "
                          "末点(%6, %7) 限速%8 末点半径%9 过点判据%10")
               .arg(cmd.taskId)
               .arg(wasActive ? QStringLiteral("(抢占正在执行的任务)") : QString())
               .arg(localPts.size())
               .arg(localPts.first().x(), 0, 'f', 2)
               .arg(localPts.first().y(), 0, 'f', 2)
               .arg(localPts.last().x(), 0, 'f', 2)
               .arg(localPts.last().y(), 0, 'f', 2)
               .arg(maxSpeed, 0, 'f', 2)
               .arg(arriveRadius, 0, 'f', 2)
               .arg(cmd.passRadius, 0, 'f', 2);
}

void CommandRouter::handleRotateCmd(const QByteArray &body, bool absolute)
{
    QDataStream in(body);
    in.setVersion(QDataStream::Qt_5_12);
    DogProtocol::RotateCmd cmd;
    in >> cmd;
    if (in.status() != QDataStream::Ok)
    {
        qWarning() << "[Main] RotateCmd 解析失败";
        return;
    }
    if (!dogReadyForTask())
    {
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, QStringLiteral("机器狗未连接"));
        return;
    }
    if (!_controlAcquired)
    {
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, QStringLiteral("未取得SDK控制权"));
        return;
    }
    const DogImu &imu = _dog->imu();
    if (!imu.valid)
    {
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, QStringLiteral("IMU尚未生效"));
        return;
    }

    // ---- 差分定位解闸门（旋转）----
    // 绝对旋转要把服务端地图 yaw 换算成局部 yaw，换算用的是差分航向；
    // 定位解不达标时位置/航向基准都不可信，转出来的朝向也是错的。
    if (!rtkFixGate(QStringLiteral("转向"), cmd.taskId))
        return;

    // 【标定配套"朝东旋转"】见 CommandRouter.h：标定面板的第 ③ 步是
    // "绝对旋转到地图 yaw=0°"（现场 17:23:35 task 2149102312，地图yaw=0.00°）。
    // 终端启动时已把自己标成"O点/0°正东"，这一步没有任何意义，只会让狗原地
    // 转 67° 并因为旋转时要带 creep 前进量而白走约 1m —— 现场看到的就是
    // "连上服务端后狗自己转向、还走了一小段"。
    if (absolute && _calibTailUntilMs > 0
        && QDateTime::currentMSecsSinceEpoch() < _calibTailUntilMs
        && std::fabs(cmd.angleRad) < 2.0 * 3.14159265358979323846 / 180.0)
    {
        qWarning().noquote()
            << QStringLiteral("[Main] 拒绝旋转 task%1：目标≈地图0°（朝东），"
                              "属标定面板配套动作，本次启动已标定 → 忽略")
                   .arg(cmd.taskId);
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                QStringLiteral("本次启动已标定，忽略标定面板的朝东旋转"));
        _report.update();
        return;
    }

    // ---- 地图参考闸门（旋转）----
    // 参考未建立时，下面 L451 的 `_map.isActive()` 为假 → 服务端下发的"地图 yaw"
    // 会被原样当成"局部 yaw"用（绝对旋转语义直接错位）。
    // 现场 14:20:43 task 2147916785：服务端要转到地图 0°，终端按局部 0° 算，
    // 而当时狗真实朝向 −168°（差分），要转 168°；满舵 20s 只转了 26° 就原地
    // 打滑停住，控制器却还在用自漂 2.6°/s 的航向算 remaining（13°→69° 的偏差），
    // 永远收敛不了。服务端会重发（14:23:49 同 taskId 在参考建立后一次到位）。
    {
        const bool mapRefRequired = _cfg.mapRequireReference
                                    && _map.params().enabled
                                    && !_map.params().serverLocalCoord;
        if (mapRefRequired && !_map.isActive())
        {
            qWarning().noquote() << QStringLiteral(
                "[Main] 拒绝旋转 task%1：地图参考未建立（差分自动标定未完成，约需 9s），"
                "服务端地图 yaw=%2° 无法换算：等参考建立后请重发")
                .arg(cmd.taskId).arg(cmd.angleRad * kRadToDeg, 0, 'f', 2);
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                                    QStringLiteral("地图参考未建立（差分自动标定未完成），等参考建立后重发"));
            return;
        }
    }

    // 绝对旋转：地图坐标启用时 angleRad 为地图 yaw，需转为局部 yaw；
    // 相对旋转与坐标系无关，直接透传。
    const double targetAngle = (absolute && _map.isActive())
                                   ? _map.mapYawToLocalYaw(cmd.angleRad)
                                   : cmd.angleRad;

    _host.exitVelocityMode(true);
    const bool wasActive = _navigator.isActive();
    const quint32 prevTaskId = _navigator.taskId();
    const bool prevSoftArrived = _navigator.isSoftArrived();
    _navigator.startRotate(cmd.taskId, _yaw.yaw(), targetAngle, absolute,
                            cmd.maxTurnRate, cmd.toleranceRad, cmd.timeoutMs);

    // 同 handleMoveCmd：被抢占的旧任务补一条 MR_CANCELLED，软到达过的不补发。
    if (wasActive && prevTaskId != 0 && prevTaskId != cmd.taskId && !prevSoftArrived)
    {
        _report.publishFeedback(prevTaskId, DogProtocol::MR_CANCELLED,
                                QStringLiteral("被 task %1 抢占").arg(cmd.taskId));
    }

    const double angleDeg = targetAngle * kRadToDeg;
    _report.publishFeedback(cmd.taskId, DogProtocol::MR_ACCEPTED,
                    QStringLiteral("%1，角度=%2°")
                        .arg(absolute ? (QStringLiteral("绝对") + (_map.isActive()
                                                                     ? QStringLiteral("地图yaw")
                                                                     : QStringLiteral("局部yaw")))
                                      : QStringLiteral("相对旋转"))
                        .arg(angleDeg, 0, 'f', 2));
    _report.update();
    qInfo().noquote()
        << QStringLiteral("[Main] 旋转启动 task %1%2 %3%4° → 局部%5°")
               .arg(cmd.taskId)
               .arg(wasActive ? QStringLiteral("(抢占正在执行的任务)") : QString())
               .arg(absolute ? (_map.isActive() ? QStringLiteral("地图yaw=")
                                                : QStringLiteral("绝对局部yaw="))
                             : QStringLiteral("相对增量="))
               .arg(cmd.angleRad * kRadToDeg, 0, 'f', 2)
               .arg(angleDeg, 0, 'f', 2);
}

void CommandRouter::handleMapCalibCmd(const QByteArray &body)
{
    QDataStream in(body);
    in.setVersion(QDataStream::Qt_5_12);
    DogProtocol::MapCalibCmd cmd;
    in >> cmd;
    if (in.status() != QDataStream::Ok)
    {
        qWarning() << "[Main] MapCalibCmd 解析失败";
        return;
    }

    const DogOdom &odom = _dog->odom();
    const DogImu &imu = _dog->imu();

    switch (cmd.action)
    {
    case DogProtocol::MC_RESET:
    {
        // 【标定只做一次】启动时由终端自己按"差分稳定"判据自动标定；成功即上锁。
        // 之后服务器再下发 mapreset（UIEDC 的标定面板 10s 一轮）一律拒收、只告警。
        // 反复重标定会让原点/零位/refYaw 每 10 秒换一套，表现为"越走越偏、直线画大弧"。
        if (_host.mapReferenceLocked())
        {
            // 标定面板不是只发这一条：紧接着还有"站立"和"转到朝东"。这里开一个
            // 15s 窗口，把配套动作一起挡掉（见 CommandRouter.h 的说明）。
            _calibTailUntilMs = QDateTime::currentMSecsSinceEpoch() + 15000;
            qWarning().noquote()
                << QStringLiteral("[Map] 参考重建被拒绝: 本次启动已标定（只允许启动时自动标定一次）"
                                  "；标定面板后续配套动作（姿态/朝东旋转）一并忽略 15s");
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("本次启动已标定，不再接受重标定（需重标定请重启终端）"));
            return;
        }
        if (!_cfg.mapParams.enabled)
        {
            qWarning().noquote() << "[Map] 参考重建被拒绝: 地图坐标未启用（[Map] Enabled）";
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("地图坐标未启用（[Map] Enabled）"));
            return;
        }
        if (!_dog->isConnected() || !odom.valid || !imu.valid)
        {
            qWarning().noquote() << "[Map] 参考重建被拒绝: 位姿尚未就绪"
                                 << "connected=" << _dog->isConnected()
                                 << "odomValid=" << odom.valid
                                 << "imuValid=" << imu.valid;
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("位姿尚未就绪，无法建立地图参考"));
            return;
        }
        if (_navigator.isActive() || _velCtrlActive)
        {
            qWarning().noquote() << "[Map] 参考重建被拒绝: 任务执行中";
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("任务执行中，无法重建地图参考"));
            return;
        }
        // 差分启用时、差分帧不新鲜 → 直接拒收：差分没到就建参考，原点/零位只能记 0，
        // 之后整张地图偏一个常量（改不回来）。现场操作是"朝东 → 等差分几帧 → mapreset"。
        {
            qint64 rtkAge = -1;
            if (!_host.rtkFixFresh(&rtkAge))
            {
                const QString why = (rtkAge < 0)
                    ? QStringLiteral("差分帧一帧都还没收到：等差分上报几帧（约 1s）再 mapreset")
                    : QStringLiteral("差分帧已 %1ms 未更新：先停车等差分恢复再 mapreset").arg(rtkAge);
                qWarning().noquote() << "[Map] 参考重建被拒绝:" << why;
                _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED, why);
                return;
            }
        }
        // 参考点用姿态快照（死推算后的局部位置），不是原始 odom：
        // 原始 position 会在行走中整体跳 0.6~3m，用它当参考点会让地图 0 点飘
        const double resetX = _st.valid ? _st.x : static_cast<double>(odom.position[0]);
        const double resetY = _st.valid ? _st.y : static_cast<double>(odom.position[1]);
        if (!_host.resetMapReference(resetX, resetY, _yaw.yaw()))
        {
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("差分未就绪，地图参考未建立（等差分上报几帧再试）"));
            return;
        }
        qInfo().noquote() << "[Map] 参考已重建（位置/航向均取差分绝对坐标）:" << _map.describe();
        // 从这里开始进入"走一段、标一次"的行程监控，直到 mapline/MAPCHECK 收尾
        _host.beginLineTrace();
        // 参考一建好就有一份可用标定：k=尺度、α=refYaw。之后靠近距离 mapline 定方向即可。
        _host.applyMapCalibToFusion();
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_ACCEPTED,
                        QStringLiteral("地图参考已建立: %1").arg(_map.describe()));
        break;
    }
    case DogProtocol::MC_END_LINE:
    case DogProtocol::MC_CHECK_LINE:
    {
        const bool checkOnly = (cmd.action == DogProtocol::MC_CHECK_LINE);
        // 直线标定会改写 Scale 与 refYaw（等于旋转地图系），同属"重标定"。
        // 已标定后一律拒收；MAPCHECK 只做预检不改状态，仍放行给 UI 看结果。
        if (!checkOnly && _host.mapReferenceLocked())
        {
            qWarning().noquote()
                << QStringLiteral("[Map] 直线标定被拒绝: 本次启动已标定（运行期不再重标定）");
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("本次启动已标定，不再接受重标定（需重标定请重启终端）"));
            return;
        }
        if (!_dog->isConnected() || !odom.valid)
        {
            qWarning().noquote() << "[Map] 直线标定被拒绝: 里程计尚未就绪"
                                 << "connected=" << _dog->isConnected()
                                 << "odomValid=" << odom.valid;
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("里程计尚未就绪，无法直线标定"));
            return;
        }
        if (!checkOnly && (_navigator.isActive() || _velCtrlActive))
        {
            qWarning().noquote() << "[Map] 直线标定被拒绝: 任务执行中";
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("任务执行中，无法直线标定"));
            return;
        }
        if (!_map.isActive())
        {
            qWarning().noquote() << "[Map] 直线标定被拒绝: 地图坐标未启用或参考未建立";
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("地图坐标未启用或参考未建立"));
            return;
        }
        QString msg;
        MapTransform::CalibGrade grade = MapTransform::CalibRejected;
        // 优先用行程监控算出的"干净位移"（已剔除狗端 odom 的整体跳变帧）。
        // 狗端里程计在行走中会跳 0.6~3m，(当前点-参考点) 会因此被污染，
        // run9 实测能算出 k=1.445 直接判超限——不是标定算法的问题，是被跳变喂了坏数据。
        double tvx = 0.0, tvy = 0.0;
        const bool haveTrace = _host.lineTraceDisplacement(&tvx, &tvy);
        const bool ok = haveTrace
            ? _map.calibrateLineVD(tvx, tvy, cmd.targetX, cmd.targetY,
                                   !checkOnly, &grade, &msg)
            : _map.calibrateLineEx(_st.valid ? _st.x : static_cast<double>(odom.position[0]),
                                   _st.valid ? _st.y : static_cast<double>(odom.position[1]),
                                   cmd.targetX, cmd.targetY,
                                   !checkOnly, &grade, &msg);
        if (haveTrace)
            qInfo().noquote() << QStringLiteral("[Map] 标定使用行程监控位移 (%1, %2)m，"
                                                "已剔除跳变帧")
                                   .arg(tvx, 0, 'f', 2).arg(tvy, 0, 'f', 2);
        // 行程监控收尾：先打印"里程计走了多少 / 你报了多少 / k 偏大偏小"，
        // 再看标定结果，现场一眼能判断这一次该重走还是该采信。
        if (!checkOnly)
            _host.endLineTrace(cmd.targetX, cmd.targetY);
        if (ok)
        {
            if (checkOnly)
            {
                qInfo().noquote() << "[Map] 标定预检:" << msg;
                _report.publishFeedback(cmd.taskId, DogProtocol::MR_ACCEPTED, msg);
            }
            else
            {
                qInfo().noquote() << "[Map] 直线标定成功:" << msg;
                qInfo().noquote() << "[Map] 当前参数:" << _map.describe();
                if (grade == MapTransform::CalibExact)
                    _yaw.saveCalibScale(_map.scale());
                // 方向已由"向东 N 米 + 终点坐标"定死：直接回填融合，不再走停点解算
                _host.applyMapCalibToFusion();
                _report.publishFeedback(cmd.taskId, DogProtocol::MR_ARRIVED, msg);
            }
        }
        else
        {
            qWarning().noquote() << "[Map] 直线标定失败:" << msg;
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_FAILED, msg);
        }
        break;
    }
    case DogProtocol::MC_DISABLE:
        // 地图系是任务坐标的唯一基准：运行期把它关掉等于作废已标定的原点，
        // 而"只标定一次"又不允许重建 —— 一次误触本次启动就废了。因此标定后拒收。
        if (_host.mapReferenceLocked())
        {
            qWarning().noquote()
                << QStringLiteral("[Map] 关闭地图坐标被拒绝: 本次启动已标定（需重启终端）");
            _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                            QStringLiteral("本次启动已标定，地图坐标不能关闭（需重启终端）"));
            return;
        }
        _map.clearReference();
        qInfo() << "[Map] 地图坐标变换已关闭，回到原始局部坐标";
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_ACCEPTED,
                        QStringLiteral("地图坐标变换已关闭"));
        break;
    default:
        qWarning() << "[Main] 未知地图标定动作:" << cmd.action;
        _report.publishFeedback(cmd.taskId, DogProtocol::MR_REJECTED,
                        QStringLiteral("未知地图标定动作"));
        break;
    }
}

// 任务准入判据（现场口径）：状态包停推 ≠ 失联。
// 狗端 SDK 状态推流会被遥控流挤掉 3~7s，这段时间差分（MQ）一直正常、控制道也能下发，
// 若按 isConnected() 一律拒收，服务端看到的是"任务被拒"，现场看到的是"发了任务狗不动"。
// 所以只要控制权还在、位姿快照有效、且离硬失联容差还有余量，就照常接任务。
bool CommandRouter::dogReadyForTask() const
{
    if (_dog->isConnected())
        return true;
    if (!_controlAcquired || !_st.valid)
        return false;
    if (_cfg.navDogSilenceLostMs <= 0)
        return true;
    const qint64 now = nowMs();
    const qint64 silence = (_st.ms > 0) ? (now - _st.ms) : 0;
    return silence <= static_cast<qint64>(_cfg.navDogSilenceLostMs);
}

void CommandRouter::rejectVelocityCmd(const QString &reason)
{
    const qint64 now = nowMs();    // 同一原因 2s 内只打一行、只回一次拒绝；中间的帧静默计数
    if (_lastVelRejectMs != 0 && (now - _lastVelRejectMs) < 2000)
    {
        ++_velRejectCount;
        return;
    }
    qWarning().noquote()
        << QStringLiteral("[Main] %1（上一次到现在另有 %2 帧被静默）")
               .arg(reason).arg(_velRejectCount);
    _lastVelRejectMs = now;
    _velRejectCount = 0;
    _report.publishFeedback(0, DogProtocol::MR_REJECTED, reason);
}

void CommandRouter::handleVelocityCmd(const QByteArray &body)
{
    QDataStream in(body);
    in.setVersion(QDataStream::Qt_5_12);
    DogProtocol::VelocityCmd cmd;
    in >> cmd;
    if (in.status() != QDataStream::Ok)
    {
        qWarning() << "[Main] VelocityCmd 解析失败";
        return;
    }

    // 导航执行中不接受速度直控
    if (_navigator.isActive())
    {        const QString reason = QStringLiteral("导航执行中，忽略速度直控");
        rejectVelocityCmd(reason);
        return;
    }
    if (!_dog->isConnected() || !_controlAcquired)
    {
        const QString reason = QStringLiteral("狗未就绪，忽略速度直控");
        rejectVelocityCmd(reason);
        return;
    }

    // ---- 差分定位解闸门（速度直控）----
    // 直控靠差分位置闭环，定位解不达标（单点/未定位）时位置有米级漂移，
    // 先别动；沿用速度通道的节流，避免 10~50Hz 连发刷日志。
    {
        qint64 fixAge = -1;
        if (!_host.rtkPosFixed(&fixAge))
        {
            rejectVelocityCmd(QStringLiteral("差分未固定，忽略速度直控"));
            return;
        }
    }

    // 机体系速度 → 归一化遥控量
    double fwd = cmd.vx / _cfg.navParams.joyLinearScale;
    double turn = cmd.yawRate / _cfg.navParams.joyTurnScale;
    double shift = cmd.vy / _cfg.navParams.joyLinearScale;
    fwd = qBound(-1.0, fwd, 1.0);
    turn = qBound(-1.0, turn, 1.0);
    shift = qBound(-1.0, shift, 1.0);

    // 缓存最近一次直控量：由 20Hz 控制节拍续发，避免服务器低频下发时摇杆量断流
    _velFwd   = fwd;
    _velTurn  = turn;
    _velShift = shift;

    _host.enterVelocityMode();
    _dog->sendRemote(static_cast<float>(fwd), static_cast<float>(turn),
                     static_cast<float>(shift), 0.0f);
}

void CommandRouter::handleStopCmd(const QByteArray &body)
{
    QDataStream in(body);
    in.setVersion(QDataStream::Qt_5_12);
    DogProtocol::StopCmd cmd;
    in >> cmd;
    if (in.status() != QDataStream::Ok)
    {
        qWarning() << "[Main] StopCmd 解析失败";
        return;
    }

    if (_navigator.isActive())
    {
        // 【2026-11-24 现场实测】服务端在剩余 0.598m / 0.861m 时就发 StopCmd 换段，
        // 而终端判到达是 0.50m —— 每段都被提前掐掉，表现就是"任务没执行完就停车"。
        // 快到点（≤StopCmdFinishRadius）时不照 stop 执行，让它按自己的到达半径走完；
        // 走完自然发 MR_ARRIVED，服务端拿到结果再做下一段规划。
        const double remain = _navigator.remainingDist();
        const double finishRadius = 1.20;
        // 急停永远不豁免，只有"普通停止 + 快到了"才走完
        if (!cmd.emergency && remain <= finishRadius)
        {
            qInfo().noquote()
                << QStringLiteral("[Main] 收到 StopCmd 但剩余仅%1m（≤%2m）"
                                  "→ 不取消，走完当前段再报到达")
                       .arg(remain, 0, 'f', 2)
                       .arg(finishRadius, 0, 'f', 2);
            return;
        }
        qInfo().noquote()
            << QStringLiteral("[Main] 收到 StopCmd（急停=%1）→ 取消在跑 task%2（剩余%3m）")
                   .arg(cmd.emergency ? QStringLiteral("是") : QStringLiteral("否"))
                   .arg(_navigator.taskId())
                   .arg(remain, 0, 'f', 2);
        _host.cancelActiveTask(DogProtocol::MR_FAILED, QStringLiteral("服务器停止指令"));
    }
    else
    {
        qInfo().noquote()
            << QStringLiteral("[Main] 收到 StopCmd（急停=%1），当前无在跑任务")
                   .arg(cmd.emergency ? QStringLiteral("是") : QStringLiteral("否"));
    }

    if (cmd.emergency)
    {
        _host.exitVelocityMode(false);
        _dog->sendCmd(Zsibot::CMD_EMERGENCY_STOP);
    }
    else
    {
        _host.exitVelocityMode(true);
    }
    _report.update();
}

void CommandRouter::handleParamCmd(const QByteArray &body)
{
    QDataStream in(body);
    in.setVersion(QDataStream::Qt_5_12);
    DogProtocol::ParamCmd cmd;
    in >> cmd;
    if (in.status() != QDataStream::Ok)
    {
        qWarning() << "[Main] ParamCmd 解析失败";
        return;
    }

    quint32 code = Zsibot::CMD_NULL;
    switch (cmd.speedLevel)
    {
    case DogProtocol::SL_SLOW:   code = Zsibot::CMD_SLOW_SPEED;   break;
    case DogProtocol::SL_NORMAL: code = Zsibot::CMD_NORMAL_SPEED; break;
    case DogProtocol::SL_FAST:   code = Zsibot::CMD_FAST_SPEED;   break;
    default:
        qWarning() << "[Main] 无效速度档位:" << cmd.speedLevel;
        return;
    }
    _dog->sendCmd(code);
    qInfo() << "[Main] 速度档位切换:" << cmd.speedLevel;
}
