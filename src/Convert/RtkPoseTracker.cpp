// ============================================================
// 差分(RTK)位姿跟踪器 —— 实现
//
// 一帧的路子：读取器读出载荷 → 跳变门控放行 → 观测原点/统计 → 送入 RtkFusion
//            → 1Hz 汇总 + 面板快照
// 只做这一件事：把外来的绝对位姿变成终端可用的位姿源。
// 载荷解析(JSON/二进制/ID 过滤/前几帧打印)见 Convert/RtkFrameReader.cpp，
// 跳变与模块重启判据见 Control/RtkJumpGate.cpp。
// 导航推进见 MainControllerNav.cpp，上报打包见 MainController.cpp。
// ============================================================
#include "Convert/RtkPoseTracker.h"

#include <cmath>
#include "Common/DogText.h"
#include <QByteArray>
#include <QCoreApplication>
#include <QDebug>

#include "Config/TerminalConfig.h"
#include "Control/MotionState.h"
#include "Convert/MapTransform.h"
#include "Protocol/DogProtocol.h"
#include "ServerLink/CalibPanel.h"

// ============================================================
// 差分(RTK)绝对位姿（MQ 路由键 la / 协议消息 0x1A）
// 只接收 → 换算 → 与终端位姿比对 → 打印，不改导航位姿来源、不参与任何控制。
// 现场要确认三件事：
//   1) 200ms 周期是否稳定、最大间隔多少、有没有成片空洞；
//   2) 坐标口径是否正确 —— x 东、y 南，角度 度、正东 0、顺时针；
//   3) 差分航向与里程计推算航向的固定夹角 θ（自动对齐要解的就是它）。
// 载荷形态(JSON / 二进制 AbsPoseCmd)与前几帧原样打印在 RtkFrameReader 里。
// ============================================================

RtkPoseTracker::RtkPoseTracker(const TerminalConfig &cfg, MapTransform &map,
                               RtkFusion &fusion, MotionState &state)
    : _cfg(cfg), _map(map), _fusion(fusion), _st(state), _jump(cfg, fusion)
{
    // 静置锚点参数：窗口帧数 / 散布上限 / 停稳门槛 / 新鲜度
    RtkAnchor::Params ap;
    ap.enabled       = cfg.rtkAnchorRest;
    ap.windowFrames  = cfg.rtkAnchorWindow;
    ap.maxSpreadM    = cfg.rtkAnchorMaxSpreadM;
    ap.minStillMs    = cfg.rtkAnchorMinStillMs;
    // 停稳判据沿用差分的静止门控：|vBody| 与 |gyro_z|，避免两套阈值打架
    ap.maxSpeedMps   = (cfg.rtkOffStaticSpeed > 0.0) ? cfg.rtkOffStaticSpeed : 0.05;
    // kRadToDeg 是"每弧度多少度"，度→弧度要除；写成乘会得到 286 rad/s 等于没判
    ap.maxYawRateRad = cfg.rtkOffSlowYawRateDeg / kRadToDeg;
    ap.staleMs       = cfg.rtkHoldMs;
    _anchor.setParams(ap);
}

void RtkPoseTracker::onFrame(const QByteArray &body)
{
    if (!_cfg.rtkEnabled)
        return;   // 未启用：连解析都不做，避免无谓开销与误判

    DogProtocol::AbsPoseCmd cmd;
    if (!_reader.parse(body, _cfg.rtkDiffId, &cmd))
        return;   // 载荷非法/ID 不匹配都在读取器里判掉并已打日志

    onAbsPose(cmd);
}

// 串口 NMEA 通道：[Rtk] Source=serial 时由 NmeaRtkSource 换算好 AbsPoseCmd 直接送进来，
// 少了"载荷解析"这一步，后面的门控/融合/标定/面板与 MQ 通道完全共用。
void RtkPoseTracker::onAbsPose(const DogProtocol::AbsPoseCmd &cmd)
{
    const qint64 recvMs = nowMs();
    if (!_rtkSeen)
    {
        _rtkSeen = true;
        _rtkStartMs = recvMs;
    }
    else
    {
        _rtkLastInterMs = recvMs - _rtkRecvMs;
        if (_rtkLastInterMs > _rtkMaxGapMs)
            _rtkMaxGapMs = _rtkLastInterMs;
    }
    _rtkRecvMs = recvMs;
    _rtkStaleWarned = false;
    ++_rtkFrames;

    // ---------- 航向偏置自动标定（启动一次，物理前提=狗此刻朝正东） ----------
    // 差分/服务端刻度是绝对的（0=东、顺时针），唯一未知量是"双天线基线与狗体
    // 纵轴的安装夹角"。狗朝东摆好时，把这个读数反过来就是偏置：
    //   offset = -mean(原始 yaw)   →   yawMap = 原始 yaw + offset ≈ 0
    // 拿静止窗口（散布门控）而不是首帧：开机头几帧航向还在收敛，单帧会把整张
    // 地图转一个常量。窗口够静 → 立刻锁定；超时 6s 也锁（带告警），绝不空等。
    if (_cfg.rtkAutoYawOffset && !_yawOffAutoLatched)
    {
        const double rawRad = cmd.yawDeg / kRadToDeg;
        if (_yawOffCount == 0)
        {
            _yawOffStartMs = recvMs;
            _yawOffLastLogMs = recvMs;
        }
        _yawOffSinSum += std::sin(rawRad);
        _yawOffCosSum += std::cos(rawRad);
        ++_yawOffCount;

        const double meanRad = std::atan2(_yawOffSinSum, _yawOffCosSum);
        const double devDeg = std::fabs(DogProtocol::radStd(rawRad - meanRad)) * kRadToDeg;
        if (devDeg > _yawOffSpreadDeg)
            _yawOffSpreadDeg = devDeg;

        const qint64 spanMs = recvMs - _yawOffStartMs;
        const bool steady = (_yawOffCount >= 8 && spanMs >= 1500 && _yawOffSpreadDeg <= 10.0);
        const bool timeout = (spanMs >= 6000);

        // 每 1s 打一条进度，现场能看出"在等狗别动"
        if (!steady && !timeout && recvMs - _yawOffLastLogMs >= 1000)
        {
            _yawOffLastLogMs = recvMs;
            qInfo().noquote() << QStringLiteral(
                "[Rtk] 航向偏置标定中：原始航向=%1°，已收 %2 帧/%3s，散布=%4°（请保持狗静止朝东）")
                   .arg(DogProtocol::radStd(rawRad) * kRadToDeg, 0, 'f', 1)
                   .arg(_yawOffCount).arg(spanMs / 1000.0, 0, 'f', 1)
                   .arg(_yawOffSpreadDeg, 0, 'f', 1);
        }

        if (steady || timeout)
        {
            _yawOffAutoRad = DogProtocol::radStd(-meanRad);
            _yawOffAutoLatched = true;
            const double offDeg = _yawOffAutoRad * kRadToDeg;
            if (steady)
                qInfo().noquote() << QStringLiteral(
                    "[Rtk] 航向偏置已自动标定：原始航向=%1° → YawOffsetDeg=%2°（%3 帧/%4s/散布%5°）"
                    " · 输出航向已归零(0=正东)")
                       .arg(meanRad * kRadToDeg, 0, 'f', 1)
                       .arg(offDeg, 0, 'f', 1)
                       .arg(_yawOffCount).arg(spanMs / 1000.0, 0, 'f', 1)
                       .arg(_yawOffSpreadDeg, 0, 'f', 1);
            else
                qWarning().noquote() << QStringLiteral(
                    "[Rtk] 航向偏置超时锁定：原始航向=%1° → YawOffsetDeg=%2°（散布%3° 偏大，"
                    "标定期间狗可能被移动过；航向绝对值以本值为准）")
                       .arg(meanRad * kRadToDeg, 0, 'f', 1).arg(offDeg, 0, 'f', 1)
                       .arg(_yawOffSpreadDeg, 0, 'f', 1);
        }
        return;   // 标定完成前不产生任何位姿/融合/锚点，避免用错航向建参考
    }
    // 【2026-12-04 定案：差分航向即狗体真值，取消启动标定】
    // 现场确认：狗体实际朝向多少，差分就报多少，且每次重启读数一致 ——
    // "狗朝东=0°"这个前提根本不存在，启动静止窗口算出来的偏置完全取决于
    // 开机瞬间狗恰好在朝哪儿。18:42~18:43 三次启动分别标出 -70.8° / -76.4° /
    // +27.5°，每次换一个朝向基准；18:43:53 那次还在跑动中重标，偏置一次跳
    // 104°，地图原点跟着重建 → 位姿与 UIEDC 下发的路径不在同一个系里，
    // 观感就是"越跑越不对"。现在 AutoYawOffset=false + YawOffsetDeg=0，
    // 差分原值直通，不再有任何启动标定与东向假设。
    else if (!_cfg.rtkAutoYawOffset && !_yawOffFixedLogged)
    {
        _yawOffFixedLogged = true;
        qInfo().noquote() << QStringLiteral(
            "[Rtk] 航向偏置固定 %1°（AutoYawOffset=false）：不做启动标定，直接用差分绝对航向")
               .arg(_cfg.rtkYawOffsetDeg, 0, 'f', 1);
    }

    // 【航向口径 2026-12-03 现场定案：差分原值直通，不取负、不镜像】
    // 差分/服务端地图同一口径：正东=0°、顺时针为正（南=90、西=180、北=270）。
    // 终端以前在这里取负、再在 ini 里用 YawOffsetDeg=-139 把它补回 0，
    // 绝对值看着对，但"转弯增量"是反的 → 右转被算成左转，闭环越修越偏。
    // 现在：yawMap = 差分值 + 偏置。偏置默认由启动静止窗口自动标定（狗朝东摆放），
    //      只有 Rtk/AutoYawOffset=false 时才用 ini 手填的 YawOffsetDeg。
    // 偏置含义 = "狗朝东时差分报多少"的相反数，正值=沿顺时针补；刻度方向绝不能再翻。
    const double yawOffsetRad = _cfg.rtkAutoYawOffset
                                    ? _yawOffAutoRad
                                    : _cfg.rtkYawOffsetDeg / kRadToDeg;
    const double yawMap = DogProtocol::radStd(cmd.yawDeg / kRadToDeg + yawOffsetRad);

    // 航向观测范围：服务端若一直给同一个角度（典型是恒 0），说明它没在算航向，
    // 此时绝对锚定会把狗的朝向钉死，必须看这一项才能判断
    const double yawNormDeg = degNorm360(yawMap * kRadToDeg);
    if (yawNormDeg < _rtkYawMinDeg) _rtkYawMinDeg = yawNormDeg;
    if (yawNormDeg > _rtkYawMaxDeg) _rtkYawMaxDeg = yawNormDeg;

    // 安装偏置：天线相位中心 → 狗体中心（机体系 前/左 → 地图系）
    // 旋转矩阵：yawMap 是顺时针罗盘角（0=东，顺时针增加），
    // 机体系(前,左) → 地图系(东,北) 的顺时针旋转矩阵为：
    //   [cos α   sin α]
    //   [-sin α  cos α]
    // 即：前向 → (cos α, -sin α)，左向 → (sin α, cos α)
    // 2026-11-27 18:22 现场已确认：差分 y 减小（向南）时地图 y 也必须减小。
    const double ax = _cfg.rtkAntennaX;
    const double ay = _cfg.rtkAntennaY;

    // 不是 const：位置门控在超门限时会把 cx/cy 钳制后再放行（见 RtkJumpGate）
    double cx = cmd.x - ax * std::cos(yawMap) - ay * std::sin(yawMap);
    double cy = cmd.y + ax * std::sin(yawMap) - ay * std::cos(yawMap);

    // 同一帧的里程计地图 yaw：判"狗是不是真在转"的唯一佐证
    double omyawNow = 0.0;
    const bool hasOdomNow = (_map.isActive() && _st.valid);
    if (hasOdomNow)
    {
        double omx = 0.0, omy = 0.0;
        _map.toMap(_st.x, _st.y, _st.yaw, &omx, &omy, &omyawNow);
    }

    // ============================================================
    // 【静止期差分跳变拦截 / 解重解判定】2026-12-08 现场新增
    //
    // 现象：遥控只做前进后退，每次停车坐标会跳一次，且跳 3~10m；
    // 日志里 17:20:46 / 17:21:12 两次 3.35m / 3.58m 的帧间位移，fix 在
    // RRRRN 与 DDDDN 之间切换 —— 狗根本没动，是接收机解状态切换/多路径。
    // 这种帧一旦进融合，锚点整体平移，之后每一帧"修正"都按新锚点算，位姿就崩了。
    //
    // 判据：狗没在动（|vx|/speed ≤0.10 且 |yawRate| ≤0.15）时，
    //       任何 >max(0.40, MaxJumpM) 的帧间位移一律不收。
    // 例外：连续 8 帧（≈0.8s）稳定停在新点 → 判"接收机重解"，把差分基准前移到
    //       新点、置 reanchor 让位姿保持不动。这样既不把野值当真位移，
    //       也不会因为永久拒绝而导致差分基准停在旧点、一起步就跳 3m。
    // ============================================================
    // 【控制权在狗端 · 2026-12-17 现场】遥控(control_mode=rl)时状态包 vx/Δ 恒 0：
    // 狗被遥控走了 7~8 米，终端全程判"静止"，于是把真实位移当成"差分重解"，
    // 连做 8 次基准前移（1.47m / 4.41m）。遥控模式下"狗没动"这个前提不成立，
    // 直接按"在动"处理：不进静止期分支，超门限的帧交给跳变门控 —— 固定解下
    // 连续 3 帧才算真位移，非固定解一律丢，两条路都不会动基准。
    const bool dogCtrl = (_dogCtrlGate && _dogCtrlGate());
    if (dogCtrl != _remoteMode)
    {
        _remoteMode = dogCtrl;
        qInfo().noquote() << (dogCtrl
            ? QStringLiteral("[Rtk] 控制权在狗端（functionMode≠sdk）：状态包 vx/Δ 不可信，"
                             "静止期重锚判据停用，跳变只按「固定解 + 连续超限帧」判")
            : QStringLiteral("[Rtk] 控制权回到 SDK：恢复静止期重锚判据"));
    }
    const bool movingNow = dogCtrl
                           || !_st.valid
                           || qMax(std::fabs(_st.vx), _st.speed) > 0.10
                           || std::fabs(_st.yawRate) > 0.15;
    _lastMoving = movingNow;
    if (_rtkOriginValid && !movingNow)
    {
        const double djS = std::hypot(cx - _rtkX, cy - _rtkY);
        const double limitS = qMax(0.40, _cfg.rtkMaxJumpM);
        if (djS > limitS)
        {
            // 【2026-12-17 现场】非固定解：位置本身就偏 1~4m，"连续 8 帧停在
            // 新点"只说明单点解稳定地错在那儿，不是接收机重解。丢帧、基准不动。
            if (_fixGate && !_fixGate())
            {
                _staticRejectRun = 0;
                if ((recvMs - _staticDropLogMs) > 3000)
                {
                    _staticDropLogMs = recvMs;
                    qWarning().noquote()
                        << QStringLiteral("[Rtk] 静止期差分帧间位移 %1m，但当前不是固定解："
                                          "丢本帧、基准不动（单点解米级误差不能当「接收机重解」）")
                               .arg(djS, 0, 'f', 2);
                }
                return;
            }
            ++_staticRejectRun;
            if ((recvMs - _staticLogMs) > 2000)
            {
                _staticLogMs = recvMs;
                qWarning().noquote()
                    << QStringLiteral("[Rtk] 静止期差分帧间位移 %1m 超门限 %2m"
                                      "（狗没动，判为解状态切换/多路径野值）：丢本帧，"
                                      "连续 %3 帧")
                           .arg(djS, 0, 'f', 2)
                           .arg(limitS, 0, 'f', 2)
                           .arg(_staticRejectRun);
            }
            if (_staticRejectRun >= 8)
            {
                // 0.8s 内每一帧都停在同一个新点：这是接收机重解（坐标整体平移），
                // 不是狗动了。基准前移 + 位姿保持（reanchor），本帧仍不进融合。
                qWarning().noquote()
                    << QStringLiteral("[Rtk] 静止期差分连续 8 帧停在偏移 %1m 的新点："
                                      "判接收机重解，基准前移、位姿保持不动")
                           .arg(djS, 0, 'f', 2);
                _rtkX = cx;
                _rtkY = cy;
                _staticRejectRun = 0;
                _staticRebasePending = true;
            }
            return;
        }
        _staticRejectRun = 0;
    }

    // 单帧跳变门控：位置野值、航向真转向/模块重启/轴向错三分支全在 RtkJumpGate 里判
    if (_rtkOriginValid)
    {
        if (!_jump.accept(cx, cy, yawMap, recvMs, _rtkX, _rtkY, _rtkYaw,
                          hasOdomNow, omyawNow))
            return;
    }

    // 静置锚点：只把"通过门控的帧"喂进窗口。
    // 速度/角速度取终端自己的运动状态（不是差分给的），因为差分不给速度。
    if (_anchor.enabled())
    {
        // 只看机体系前向速度 vx 会漏掉"横移/小幅挪动"：侧移时 vx≈0 会被误判成停稳，
        // 于是拿一帧"正在走"的差分去锚定位姿。取位姿低通过滤速度 _st.speed 与前向速度
        // 的较大者，横向运动也能拦住。
        const double vNow  = (_st.valid) ? qMax(std::fabs(_st.vx), _st.speed) : 1e9;
        const double yrNow = (_st.valid) ? _st.yawRate : 1e9;
        // 【2026-12-17】锚点是"停稳后拿差分位移差校正地图位姿"，两个前提都得成立：
        //   ① 位置是固定解（单点解的 1~4m 误差会被写进去）；
        //   ② 速度判据可信（遥控时 vx/Δ 恒 0，狗在走也会被当成"停稳"）。
        // 任一不成立就把窗口喂成"在动"，整窗不采信。
        const bool anchorUsable = (!dogCtrl) && (!_fixGate || _fixGate());
        _anchor.onFrame(cx, cy,
                        anchorUsable ? vNow : 1e9,
                        anchorUsable ? yrNow : 1e9,
                        recvMs);
    }

    // 同一时刻的里程计地图位姿：融合的参照点。
    // 若地图参考尚未建立（启动初期），本帧只做观测，不建立融合偏移
    if (_map.isActive() && _st.valid)
    {
        // 地图参考系的 refYaw 交给融合：标定解出的 α 是"差分系→地图系"的旋转，
        // 其理论值就是 -refYaw 附近。之后 α 的判据变成"相对 refYaw 的残差"，
        // 不再要求 α 落在 ±5°（否则每次重建参考都把 α 顶到 -90°~-108° 直接被拒）。
        _fusion.setMapRefYawRad(_map.refYaw(), _map.isActive());

        double omx = 0.0;
        double omy = 0.0;
        double omyaw = 0.0;
        _map.toMap(_st.x, _st.y, _st.yaw, &omx, &omy, &omyaw);
        _fusion.onRtkFrame(cx, cy, yawMap, omx, omy, omyaw, recvMs,
                           _st.speed, _st.yawRate);
    }

    // 首帧打一条基线日志后置位；地图/上报坐标一律取差分原值，
    // 不做整体平移（服务端给 2,2 就是 2,2），所以不需要留存首帧数值
    if (!_rtkOriginValid)
    {
        _rtkOriginValid = true;
        qInfo().noquote() << QStringLiteral(
            "[Rtk] 首帧差分位姿已接收 id=%1 ENU(%2, %3) yaw=%4°"
            "（口径：正东=0·顺时针为正·南=90；狗朝东时应报 0°，若不是说明差分零点不在正东）")
            .arg(cmd.diffId)
            .arg(cx, 0, 'f', 3).arg(cy, 0, 'f', 3)
            .arg(degNorm360(yawMap * kRadToDeg), 0, 'f', 1);
    }

    _rtkX = cx;
    _rtkY = cy;
    _rtkYaw = yawMap;

    // 记录本帧被接受时的里程计地图 yaw：下一帧判"真转向 / 假重启"的基准
    _jump.noteAccepted(hasOdomNow, omyawNow);

    // 在线标定：样本帧数与行走距离都达标时解一次（失败就等下一次）
    if (_fusion.trySolve(recvMs))
    {
        QString msg;
        _fusion.saveCalib(calibPath(), &msg);
        const RtkFusion::Calib c = _fusion.calib();
        qInfo().noquote() << QStringLiteral("[Rtk] 在线标定完成 %1（%2）")
                                 .arg(_fusion.describe()).arg(msg);
        // 一致性校核：位置拟合出的转角应与"航向差均值"一致；
        // 差太多说明航向口径或天线安装角有问题，此时位姿会持续偏
        const double dA = DogProtocol::radStd(c.alphaRad - c.alphaYawRad) * kRadToDeg;
        if (_cfg.rtkYawFromRtk && std::fabs(dA) > 5.0)
            qWarning() << "[Rtk] 标定一致性告警：位置解转角与航向差相差" << dA
                       << "°，请核对航向口径与天线安装角";
    }

    // k/α 是融合模块的内部量：UseForPose=false 时它不参与位姿，日志里不再打
    // "定标=k=… α=…"，只说明当前是谁在钉位姿，免得现场误以为 α 还在生效
    const QString calibText = _cfg.rtkUseForPose
        ? (_fusion.calib().valid
               ? QStringLiteral("k=%1 α=%2°").arg(_fusion.calib().k, 0, 'f', 3)
                     .arg(_fusion.calib().alphaRad * kRadToDeg, 0, 'f', 2)
               : QStringLiteral("未解"))
        : QStringLiteral("差分直钉(不参与k/α)");
    const QString srcText = (_navPoseSrc == RtkFusion::SrcRtk)
                                ? QStringLiteral("差分")
                                : ((_navPoseSrc == RtkFusion::SrcHold)
                                       ? QStringLiteral("差分保持") : QStringLiteral("里程计"));
    // 静止门控状态：运动中 offset 被冻结，差分滞后不进地图
    const QString gateText = _fusion.offsetFrozen()
        ? QStringLiteral("冻结(残差%1m)").arg(_fusion.frozenDriftM(), 0, 'f', 2)
        : QStringLiteral("跟踪");

    // 1Hz 汇总打印：与终端当前地图位姿比对，输出位置差、航向差与帧周期统计
    if (recvMs - _lastRtkPrintMs < 1000)
        return;
    _lastRtkPrintMs = recvMs;

    const double avgPeriod = (_rtkFrames > 1)
                                 ? static_cast<double>(recvMs - _rtkStartMs) / (_rtkFrames - 1)
                                 : 0.0;

    double mapX = 0.0, mapY = 0.0, mapYaw = 0.0;
    const bool hasMap = (_map.isActive() && _st.valid);
    if (hasMap)
        _map.toMap(_st.x, _st.y, _st.yaw, &mapX, &mapY, &mapYaw);

    // 真正生效的航向零位 = mapreset 时记下的差分 yaw（MainController 写入）。
    // 融合那套 b/α 在 UseForPose=false 时不参与位姿，只在没标定过时兜底显示。
    const double zeroEffRad = _mapYawZeroValid ? _mapYawZeroRad : _fusion.yawZeroRad();
    const double bDeg = degNorm360(zeroEffRad * kRadToDeg);
    const QString zeroText = _mapYawZeroValid
                                 ? QStringLiteral("航向零位=%1°·mapreset").arg(bDeg, 0, 'f', 1)
                                 : (_fusion.hasYawZero()
                                        ? QStringLiteral("航向零位=%1°·%2（未做 mapreset）")
                                              .arg(bDeg, 0, 'f', 1)
                                              .arg(_fusion.yawZeroFromLine() ? QStringLiteral("线")
                                                                             : QStringLiteral("参考"))
                                        : QStringLiteral("航向零位=未标定（等 mapreset）"));

    // 归一化后的差分航向（扣掉零位）：参考姿态处应≈0
    const double yawZeroed = DogProtocol::radStd(yawMap - zeroEffRad);
    const double yawZeroNormDeg = degNorm360(yawZeroed * kRadToDeg);

    // Δψ 增量校核：差分航向增量 vs 里程计航向增量（只诊断，不干预控制）。
    // 绝对航向可以靠 b 归零，但增量一致性只能靠这一项巡出"符号反了/漏转 90°"。
    QString dpsiText = QStringLiteral("Δψ=n/a");
    double dpsiDeg = 0.0;
    bool dpsiOk = false;   // 本窗口的 Δψ 是否可信（yaw 活着且窗口没在真转）
    if (hasMap && _rtkPrevCheckMs > 0)
    {
        const double dtSec = static_cast<double>(recvMs - _rtkPrevCheckMs) / 1000.0;
        const double dRtk = DogProtocol::radStd(yawMap - _rtkPrevRtkYawRad);
        const double dOdom = DogProtocol::radStd(mapYaw - _rtkPrevMapYawRad);
        dpsiDeg = std::fabs(DogProtocol::radStd(dRtk - dOdom)) * kRadToDeg;
        // 服务端不算航向时 yaw 恒定，Δψ 没有意义（会给一个假的 0），明确标不可用
        const bool yawAlive = (_rtkYawMaxDeg - _rtkYawMinDeg) > 1.0;
        // 窗口内里程计真转过（>6°）时，差分航向的保持/台阶本身就会造成偏差，
        // 此时的 Δψ 测的是差分刷新节奏，不是符号或轴向错误——不判、不告警。
        const double dOdomWindowDeg = std::fabs(dOdom) * kRadToDeg;
        const bool windowRotating = (dOdomWindowDeg > 6.0);
        dpsiOk = (yawAlive && !windowRotating);
        if (!yawAlive)
            dpsiText = QStringLiteral("Δψ=n/a(yaw恒定)");
        else if (windowRotating)
            dpsiText = QStringLiteral("Δψ=%1°/%2s(转%3°不判)")
                           .arg(dpsiDeg, 0, 'f', 2).arg(dtSec, 0, 'f', 1)
                           .arg(dOdomWindowDeg, 0, 'f', 1);
        else
            dpsiText = QStringLiteral("Δψ=%1°/%2s%3")
                           .arg(dpsiDeg, 0, 'f', 2).arg(dtSec, 0, 'f', 1)
                           .arg(dpsiDeg > 2.0 ? QStringLiteral("(偏大)") : QString());
        if (yawAlive && !windowRotating && dpsiDeg > 10.0 && (recvMs - _rtkDpsiWarnMs) > 10000)
        {
            _rtkDpsiWarnMs = recvMs;
            qWarning().noquote() << QStringLiteral(
                "[Rtk] Δψ 校核超限：差分航向增量与里程计相差 %1°（最近 %2s），"
                "先做四方向核对（东0°/南90°/西180°/北270°），确认符号与轴向后再标定")
                .arg(dpsiDeg, 0, 'f', 1).arg(dtSec, 0, 'f', 1);
        }
    }
    _rtkPrevRtkYawRad = yawMap;
    _rtkPrevMapYawRad = mapYaw;
    _rtkPrevCheckMs = recvMs;

    // ============================================================
    // 【航向不可信（绝对差持续超限）· 2026-12-21 17:49 现场】
    // 上面的 Δψ 校核只看窗口增量，而且"窗口内在真转(>6°)"就整段跳过——
    // 现场那次全程都是"(转xx°不判)"，一句有效判据都没有：
    //   17:49:08.7 差分 135.2 / 里程计 135.1（差 0.1°，正常）
    //   17:49:09.7 差分 172.7 / 里程计 135.4（差 37.3°）
    //   17:49:10.7 差 57.5° → 12.7 差 58.8° 一路顶住
    // 而狗就在这段里按错航向跑：直行 2 秒横距 0.65→2.71m，撞上障碍物。
    // 判据只看绝对差（两边都是"地图顺"口径，可比）：>20° 持续 ≥1.5s →
    // 航向不可信，导航侧把现实速度压到 0.5m/s（Navigator::setYawSuspect）。
    // 迟滞：回到 10° 以内才解除，免得在门限附近来回抖。
    // ============================================================
    if (hasMap)
    {
        // 口径必须与 TRACK 日志里的"差=…/Y°"一致（yawZeroed − mapYaw），
        // 否则告警里的角度和现场看到的那一列对不上（会差一个航向零位）。
        const double yawMismatchDeg =
            std::fabs(DogProtocol::radStd(yawZeroed - mapYaw)) * kRadToDeg;
        if (yawMismatchDeg > 20.0)
        {
            if (_yawSuspectSinceMs == 0)
                _yawSuspectSinceMs = recvMs;
            if (!_yawSuspect && (recvMs - _yawSuspectSinceMs) >= 1500)
            {
                _yawSuspect = true;
                _yawSuspectLogMs = recvMs;
                qWarning().noquote() << QStringLiteral(
                    "[Rtk] 航向不可信：差分与里程计相差 %1° 已持续 %2s → 导航限速 0.50m/s"
                    "（先查天线安装角是否松动/被撞偏、差分航向口径、里程计零漂）")
                    .arg(yawMismatchDeg, 0, 'f', 1)
                    .arg((recvMs - _yawSuspectSinceMs) / 1000.0, 0, 'f', 1);
            }
        }
        else
        {
            _yawSuspectSinceMs = 0;
            if (_yawSuspect && yawMismatchDeg < 10.0)
            {
                _yawSuspect = false;
                qInfo().noquote() << QStringLiteral(
                    "[Rtk] 航向恢复一致（相差 %1°）：速度限制解除")
                    .arg(yawMismatchDeg, 0, 'f', 1);
            }
        }
    }

    // 打印顺序：服务端原值(逆时针) → 修正后(顺时针·0=东·含偏置) → 里程计地图位姿 → 实际上报值
    // 上报值必须与差分原值同一点位（差分给 2,2 就报 2,2），对差≈0 即证明链路正确
    const QString srvText = QStringLiteral("服务端 id=%1 x=%2 y=%3 z=%4 yaw=%5°")
                                .arg(cmd.diffId)
                                .arg(cmd.x, 0, 'f', 3).arg(cmd.y, 0, 'f', 3)
                                .arg(cmd.z, 0, 'f', 3).arg(cmd.yawDeg, 0, 'f', 2);

    double fmx = 0.0, fmy = 0.0, fmyaw = 0.0;
    int fsrc = RtkFusion::SrcNone;
    const bool hasFused = fusedMapPose(&fmx, &fmy, &fmyaw, &fsrc);
    const double fusedDX = hasFused ? (fmx - cx) : 0.0;
    const double fusedDY = hasFused ? (fmy - cy) : 0.0;
    const double fusedDYaw = hasFused ? DogProtocol::radStd(fmyaw - yawZeroed) * kRadToDeg : 0.0;
    // 融合模块未启用（差分直钉）时不再打印 (0.00, 0.00)——那会让人以为位姿没更新
    const QString fusedText = hasFused
        ? QStringLiteral("(%1, %2) yaw=%3° 对差=%4m/%5°")
              .arg(fmx, 0, 'f', 2).arg(fmy, 0, 'f', 2)
              .arg(degNorm360(fmyaw * kRadToDeg), 0, 'f', 1)
              .arg(std::sqrt(fusedDX * fusedDX + fusedDY * fusedDY), 0, 'f', 2)
              .arg(fusedDYaw, 0, 'f', 1)
        : QStringLiteral("未启用(差分直钉)");

    if (hasMap)
    {
        const double dxm = cx - mapX;
        const double dym = cy - mapY;
        const double dpos = std::sqrt(dxm * dxm + dym * dym);
        // 【必须扣零位再比】yawMap 是差分原始航向，mapYaw 是里程计 map 系航向
        // （参考朝向处为 0）。直接相减得到的恒是"航向零位"本身（现场 75~80°），
        // 于是只要做过一次 mapreset，α 松动监视就必然误报：
        // 16:20 段 "当前=52.1° 累计均值=79.9°"、16:06 段 "46.6°/72.7°" 全是这个。
        // 扣掉零位后两者都在同一参考系，差值才是真正的安装角/漂移偏差。
        const double dyawDeg = DogProtocol::radStd(yawZeroed - mapYaw) * kRadToDeg;
        _rtkBiasSumDeg += dyawDeg;
        ++_rtkBiasCount;
        const double biasAvg = _rtkBiasSumDeg / _rtkBiasCount;

        // α 松动监视：bias 是"差分航向 vs 里程计地图航向"的常值偏差。
        // 判据用低通值而非累计均值：累计均值会被历史稀释（重新标定后正常了
        // 也长期停在高位），低通值才反映"现在"这个安装角是否还对得上。
        // 5Hz 差分帧下 τ≈20 帧（约 4s）。
        _rtkBiasLpfDeg += (dyawDeg - _rtkBiasLpfDeg) * 0.05;

        if (_cfg.rtkYawBiasWarnDeg > 0.0 && _rtkBiasCount >= 20
            && std::fabs(_rtkBiasLpfDeg) > _cfg.rtkYawBiasWarnDeg)
        {
            if (!_rtkBiasWarned)
            {
                _rtkBiasWarned = true;
                qWarning().noquote() << QStringLiteral(
                    "[Rtk] 航向常值偏差 当前=%1°（阈值 %2°，累计均值=%3°，已 %4 帧）："
                    "先查天线安装角 α 是否松动或被撞偏，再重做直线标定/停点标定刷新 α 与零位")
                    .arg(_rtkBiasLpfDeg, 0, 'f', 1)
                    .arg(_cfg.rtkYawBiasWarnDeg, 0, 'f', 1)
                    .arg(biasAvg, 0, 'f', 1)
                    .arg(_rtkBiasCount);
            }
        }
        else if (_rtkBiasWarned && std::fabs(_rtkBiasLpfDeg) < _cfg.rtkYawBiasWarnDeg * 0.5)
        {
            // 迟滞：回落到阈值一半以下才解除，避免在阈值附近来回刷屏
            _rtkBiasWarned = false;
            qInfo().noquote() << QStringLiteral("[Rtk] 航向常值偏差已回落至 当前=%1°，α 监视恢复")
                                     .arg(_rtkBiasLpfDeg, 0, 'f', 1);
        }

        qInfo().noquote()
            << QStringLiteral(
            "[Rtk][TRACK] 帧=%1 周期=%2ms 最大间隔=%3ms 航向范围=%4° 均值=%5° | %6 | "
            "修正后(%7, %8) yaw=%9°(顺) | 里程计地图(%10, %11) yaw=%12° 差=%13m/%14° | "
            "上报(融合)%15 | 跳变=%16 | 速度=%17m/s 偏移=%18 | "
            "锚点=%19 定标=%20 源=%21 零位=%22 %23")
            .arg(_rtkFrames)
            .arg(avgPeriod, 0, 'f', 0).arg(_rtkMaxGapMs)
            .arg(_rtkYawMaxDeg - _rtkYawMinDeg, 0, 'f', 1)
            .arg(biasAvg, 0, 'f', 1)
            .arg(srvText)
            .arg(cx, 0, 'f', 2).arg(cy, 0, 'f', 2).arg(yawZeroNormDeg, 0, 'f', 1)
            .arg(mapX, 0, 'f', 2).arg(mapY, 0, 'f', 2)
            .arg(degNorm360(mapYaw * kRadToDeg), 0, 'f', 1)
            .arg(dpos, 0, 'f', 2).arg(dyawDeg, 0, 'f', 1)
            .arg(fusedText)
            .arg(_jump.badJumps())
            .arg(_fusion.lastSpeed(), 0, 'f', 2)
            .arg(gateText)
            .arg(_fusion.staticPoints())
            .arg(calibText).arg(srcText)
            .arg(zeroText).arg(dpsiText);
    }
    else
    {
        qInfo().noquote()
            << QStringLiteral(
            "[Rtk][TRACK] 帧=%1 周期=%2ms 最大间隔=%3ms 航向范围=%4° | %5 | "
            "修正后(%6, %7) yaw=%8°(顺) | 地图参考未建立，暂不比对 | 定标=%9 源=%10 零位=%11")
            .arg(_rtkFrames)
            .arg(avgPeriod, 0, 'f', 0).arg(_rtkMaxGapMs)
            .arg(_rtkYawMaxDeg - _rtkYawMinDeg, 0, 'f', 1)
            .arg(srvText)
            .arg(cx, 0, 'f', 2).arg(cy, 0, 'f', 2).arg(yawNormDeg, 0, 'f', 1)
            .arg(calibText).arg(srcText).arg(zeroText);
    }

    // 静置锚点状态（1Hz，仅 AnchorMode=rest 时）：窗口帧数 / 停稳时长 / 弃窗次数
    if (_cfg.rtkEnabled && _cfg.rtkAnchorRest)
        DogLog::qFileOnlyInfo(QStringLiteral("[Anchor] %1").arg(_anchor.describe()));

    // ---- 标定面板：把上面这些量压成固定 8 行，1Hz 发到 MQ 供服务端常驻显示 ----
    // 判定（下一步该做什么）在这里当场算，服务端不需要懂标定逻辑，只显示。
    if (_panel)
    {
        CalibPanel::Snapshot ps;
        ps.nowMs        = recvMs;
        ps.terminalId   = _cfg.terminalId;
        ps.rtkEnabled   = _cfg.rtkEnabled;
        ps.autoCalib    = _cfg.rtkAutoCalib;
        ps.rtkSeen      = _rtkSeen;
        ps.periodMs     = static_cast<qint64>(avgPeriod);
        ps.gapMaxMs     = _rtkMaxGapMs;
        ps.frames       = _rtkFrames;
        ps.badJumps     = _jump.badJumps();
        ps.restarts     = _jump.restarts();
        ps.yawRangeDeg  = _rtkYawMaxDeg - _rtkYawMinDeg;
        ps.biasAvgDeg   = (_rtkBiasCount > 0) ? (_rtkBiasSumDeg / _rtkBiasCount) : 0.0;
        ps.rtkX         = cx;
        ps.rtkY         = cy;
        ps.rtkYawDeg    = degNorm360(yawMap * kRadToDeg);

        ps.zeroValid    = _fusion.hasYawZero();
        ps.zeroPending  = _fusion.yawZeroPending();
        ps.zeroFromLine = _fusion.yawZeroFromLine();
        ps.bDeg         = bDeg;
        ps.bSpreadDeg   = _fusion.yawZeroSpreadDeg();

        // 真正生效的零位 = mapreset 时记下的差分 yaw（MainController 写入）
        ps.yawZeroValid = _mapYawZeroValid;
        ps.yawZeroDeg   = degNorm360(_mapYawZeroRad * kRadToDeg);

        const RtkFusion::Calib rc = _fusion.calib();
        ps.calibValid   = rc.valid;
        ps.k            = rc.k;
        ps.alphaDeg     = rc.alphaRad * kRadToDeg;
        ps.alphaYawDeg  = rc.alphaYawRad * kRadToDeg;
        ps.rmsM         = rc.rmsM;
        // 已解时用"解算时用了多少里程"，未解时必须用实时累计里程（pathM()）。
        // 原来这里恒取 rc.pathM，而未解时它是 0，面板于是显示"里程不足 0.00/0.80m"，
        // 把"样本污染/RMS 超限"错报成"再多走点"——现场走 26m 也解不出来就是这个坑。
        ps.pathM        = rc.valid ? rc.pathM : _fusion.pathM();
        ps.anchors      = _fusion.staticPoints();

        ps.hasMap       = hasMap;
        ps.mapX         = mapX;
        ps.mapY         = mapY;
        ps.mapYawDeg    = degNorm360(mapYaw * kRadToDeg);
        // 狗上报的原始局部坐标/角度（未经 map 变换），与服务端"局部"叠加是同口径
        ps.odomX        = _st.x;
        ps.odomY        = _st.y;
        ps.odomYawDeg   = degNorm360(_st.yaw * kRadToDeg);
        ps.hasFused     = hasFused;
        ps.fusedX       = fmx;
        ps.fusedY       = fmy;
        ps.fusedYawDeg  = degNorm360(fmyaw * kRadToDeg);
        ps.fusedVsRtkM  = std::sqrt(fusedDX * fusedDX + fusedDY * fusedDY);
        ps.fusedVsRtkYawDeg = fusedDYaw;
        ps.src          = fsrc;
        ps.useForPose   = _cfg.rtkUseForPose;
        ps.speedMps     = _fusion.lastSpeed();
        ps.staticSec    = (_st.staticSinceMs > 0)
                              ? (static_cast<double>(recvMs - _st.staticSinceMs) / 1000.0)
                              : 0.0;
        ps.gyroBiasDps  = _st.yawBias * kRadToDeg;
        ps.dpsiDeg      = dpsiDeg;
        ps.dpsiValid    = dpsiOk;

        ps.calibMinSamples = _cfg.rtkCalibMinSamples;
        ps.calibMinPathM   = _cfg.rtkCalibMinPathM;
        ps.calibMaxRmsM    = _cfg.rtkCalibMaxRmsM;
        ps.holdMs          = _cfg.rtkHoldMs;

        _panel->feed(ps);
    }
}

bool RtkPoseTracker::fusedMapPose(double *mx, double *my, double *myaw, int *src) const
{
    if (!_cfg.rtkEnabled || !_cfg.rtkUseForPose)
        return false;
    if (!_map.isActive() || !_st.valid)
        return false;
    double ox = 0.0;
    double oy = 0.0;
    double oyaw = 0.0;
    _map.toMap(_st.x, _st.y, _st.yaw, &ox, &oy, &oyaw);
    int s = RtkFusion::SrcNone;
    if (!_fusion.fusedMapPose(ox, oy, oyaw, nowMs(), mx, my, myaw, &s))
        return false;
    if (src)
        *src = s;
    return true;
}

bool RtkPoseTracker::fusedLocalPose(double *lx, double *ly, double *lyaw, int *src) const
{
    double mx = 0.0;
    double my = 0.0;
    double myaw = 0.0;
    int s = RtkFusion::SrcNone;
    if (!fusedMapPose(&mx, &my, &myaw, &s))
        return false;
    // 导航与服务器下发的目标都在局部坐标（MapTransform 反变换后），
    // 所以这里把融合后的地图位姿再反算回局部，Navigator 一行都不用改
    _map.toLocal(mx, my, myaw, lx, ly, lyaw);
    if (src)
        *src = s;
    return true;
}

QString RtkPoseTracker::calibPath() const
{
    // 与 mapcalib_<id>.ini 同目录（应用工作目录），不污染主配置的注释
    return QCoreApplication::applicationDirPath()
           + QStringLiteral("/rtkcalib_%1.ini").arg(_cfg.terminalId);
}

void RtkPoseTracker::onMapRefReset()
{
    // 融合偏移是"参考点 + 当时差分"的差，参考点变了旧 offset 立即失效；
    // 尺度与转角属于物理量，保留（_calib 不受 reset 影响）
    _fusion.reset();
    _navPoseSrc = RtkFusion::SrcNone;
    // 新参考下地图 yaw 全部改变：重启判据的里程计基准必须作废，
    // 否则会拿旧参考下的 yaw 去判"狗有没有转过"，把整圈转角误判成模块重启
    _jump.reset();
}

void RtkPoseTracker::setNavActive(bool active)
{
    if (!_cfg.rtkEnabled || !_cfg.rtkUseForPose)
        return;   // 差分未启用 / 未接管位姿：不产生同步日志，也不动融合状态
    _fusion.setNavActive(active);
}

bool RtkPoseTracker::takeAnchor(double *x, double *y, int *frames, double *spread)
{
    if (!_cfg.rtkEnabled || !_anchor.enabled())
        return false;
    return _anchor.take(x, y, frames, spread);
}

// 最近一帧被接受的差分位姿。注意：被跳变门控挡掉的帧不会更新 _rtkX/_rtkY，
// 所以"值没变"既可能是同格冻结，也可能是连续被门控挡住——两种情况都不该动位姿。
bool RtkPoseTracker::yawOffsetLatched() const
{
    // 不启用自动标定时，ini 的手填值本身就是"已就绪"，直接放行
    return !_cfg.rtkAutoYawOffset || _yawOffAutoLatched;
}

double RtkPoseTracker::yawOffsetDeg() const
{
    return (_cfg.rtkAutoYawOffset ? _yawOffAutoRad : _cfg.rtkYawOffsetDeg / kRadToDeg)
           * kRadToDeg;
}

bool RtkPoseTracker::lastFix(double *x, double *y, qint64 *recvMs, double *yawRad) const
{
    if (!_cfg.rtkEnabled || !_rtkSeen || !_rtkOriginValid)
        return false;
    if (x)
        *x = _rtkX;
    if (y)
        *y = _rtkY;
    if (recvMs)
        *recvMs = _rtkRecvMs;
    if (yawRad)
        *yawRad = _rtkYaw;
    return true;
}

// 断流观测：服务端标称 200ms，实测常见 500~560ms，偶尔 1s。
// 阈值取 max(配置值, 3 个实测平均周期)，避免把正常抖动当成断流刷告警。
// 只告警，不干预控制；恢复后不再重复告警（与原行为一致）。
void RtkPoseTracker::checkStale()
{
    if (!_cfg.rtkEnabled || !_rtkSeen || _rtkStaleWarned)
        return;
    const qint64 avgMs = (_rtkFrames > 1)
                             ? static_cast<qint64>((_rtkRecvMs - _rtkStartMs) / (_rtkFrames - 1))
                             : 0;
    const qint64 limitMs = qMax(static_cast<qint64>(_cfg.rtkStaleMs), avgMs * 3);
    const qint64 idleMs = nowMs() - _rtkRecvMs;
    if (idleMs > limitMs)
    {
        _rtkStaleWarned = true;
        qWarning() << "[Rtk] 差分位姿断流" << idleMs
                   << "ms（阈值" << limitMs << "ms，实测平均周期" << avgMs << "ms）";
    }
}
