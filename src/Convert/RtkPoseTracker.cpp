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

    // 航向：服务端已是"度、正东 0、顺时针"，与地图 yaw 同口径，只需转弧度并归一化
    const double yawOffsetRad = _cfg.rtkYawOffsetDeg / kRadToDeg;
    const double yawMap = DogProtocol::radStd(cmd.yawDeg / kRadToDeg + yawOffsetRad);

    // 航向观测范围：服务端若一直给同一个角度（典型是恒 0），说明它没在算航向，
    // 此时绝对锚定会把狗的朝向钉死，必须看这一项才能判断
    const double yawNormDeg = degNorm360(yawMap * kRadToDeg);
    if (yawNormDeg < _rtkYawMinDeg) _rtkYawMinDeg = yawNormDeg;
    if (yawNormDeg > _rtkYawMaxDeg) _rtkYawMaxDeg = yawNormDeg;

    // 安装偏置：天线相位中心 → 狗体中心（机体系 前/左 → 地图系）
    // 【y 轴口径】地图系位置轴是 ENU（x 东、y 北），与差分的 (x, y) 完全同轴，
    // 所以这里位置的 y 不需要任何翻转 —— 镜像发生在 MapTransform 的
    // "极坐标→直角"一步（heading 是顺时针罗盘角，sin 项要取负）。
    // 2026-11-27 18:22 现场已确认：差分 y 减小（向南）时地图 y 也必须减小。
    const double ax = _cfg.rtkAntennaX;
    const double ay = _cfg.rtkAntennaY;

    // 不是 const：位置门控在超门限时会把 cx/cy 钳制后再放行（见 RtkJumpGate）
    double cx = cmd.x - ax * std::cos(yawMap) - ay * std::sin(yawMap);
    double cy = cmd.y - ax * std::sin(yawMap) + ay * std::cos(yawMap);

    // 同一帧的里程计地图 yaw：判"狗是不是真在转"的唯一佐证
    double omyawNow = 0.0;
    const bool hasOdomNow = (_map.isActive() && _st.valid);
    if (hasOdomNow)
    {
        double omx = 0.0, omy = 0.0;
        _map.toMap(_st.x, _st.y, _st.yaw, &omx, &omy, &omyawNow);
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
        _anchor.onFrame(cx, cy, vNow, yrNow, recvMs);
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
            "[Rtk] 首帧差分位姿已接收 id=%1 ENU(%2, %3) yaw=%4°（位置轴与地图同轴，y 无需翻转）")
            .arg(cmd.diffId)
            .arg(cx, 0, 'f', 3).arg(cy, 0, 'f', 3)
            .arg(degNorm360(yawMap * kRadToDeg), 0, 'f', 1);
    }

    _rtkX = cx;
    _rtkY = cy;
    _rtkYaw = yawMap;

    // 差分帧历史 buffer（最近 5 帧，供 diffLocalYaw/YawRate/Speed 用）
    _frameHistory.push_back({cx, cy, yawMap, recvMs});
    while (_frameHistory.size() > 5)
        _frameHistory.pop_front();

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

    // 打印顺序：服务端原值 → 补偿后 → 里程计地图位姿（含与差分的差）→ 实际上报值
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
            "补偿后(%7, %8) yaw=%9° | 里程计地图(%10, %11) yaw=%12° 差=%13m/%14° | "
            "上报(差分锚定)(%15, %16) yaw=%17° 对差=%18m/%19° | 跳变=%20 | 速度=%21m/s 偏移=%22 | "
            "锚点=%23 定标=%24 源=%25 零位=%26 %27")
            .arg(_rtkFrames)
            .arg(avgPeriod, 0, 'f', 0).arg(_rtkMaxGapMs)
            .arg(_rtkYawMaxDeg - _rtkYawMinDeg, 0, 'f', 1)
            .arg(biasAvg, 0, 'f', 1)
            .arg(srvText)
            .arg(cx, 0, 'f', 2).arg(cy, 0, 'f', 2).arg(yawZeroNormDeg, 0, 'f', 1)
            .arg(mapX, 0, 'f', 2).arg(mapY, 0, 'f', 2)
            .arg(degNorm360(mapYaw * kRadToDeg), 0, 'f', 1)
            .arg(dpos, 0, 'f', 2).arg(dyawDeg, 0, 'f', 1)
            .arg(fmx, 0, 'f', 2).arg(fmy, 0, 'f', 2)
            .arg(degNorm360(fmyaw * kRadToDeg), 0, 'f', 1)
            .arg(std::sqrt(fusedDX * fusedDX + fusedDY * fusedDY), 0, 'f', 2)
            .arg(fusedDYaw, 0, 'f', 1)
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
            "补偿后(%6, %7) yaw=%8° | 地图参考未建立，暂不比对 | 定标=%9 源=%10 零位=%11")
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

// ============================================================
// 差分帧派生量：不用 IMU gyro/里程计——纯差分帧算
// 设计原则：狗自旋/漂移/任何狗状态异常都会直接反映在差分航向变化率里，
// 不经过 MotionState → YawStabilizer → extBias 这条容易被污染的链路。
// ============================================================

// 地图航向：连续 2 帧差分位移 atan2
// mapYaw = atan2(my[i]-my[i-1], mx[i]-mx[i-1])
// 约定：0=正东，顺时针为正（和差分原始 yaw 同口径）
static double rtkMapYawFromDisplacement(double dx, double dy)
{
    // dy 正 = 地图 y 正 = 正南（MapTransform 约定）
    // dx 正 = 地图 x 正 = 正东
    return std::atan2(dy, dx);   // atan2(南, 东) → 0=东, +90°=南，顺时针
}

bool RtkPoseTracker::diffLocalYaw(double *localYawRad) const
{
    if (!localYawRad) return false;
    if (_frameHistory.size() < 2) return false;
    if (!_map.isActive()) return false;

    const auto &a = _frameHistory[_frameHistory.size() - 2];
    const auto &b = _frameHistory[_frameHistory.size() - 1];
    const double dx = b.mx - a.mx;
    const double dy = b.my - a.my;
    if (std::fabs(dx) < 0.01 && std::fabs(dy) < 0.01)
        return false;   // 两帧差分没动，可能是同格冻结
    const double mapYaw = rtkMapYawFromDisplacement(dx, dy);
    *localYawRad = _map.mapYawToLocalYaw(mapYaw);
    return true;
}

bool RtkPoseTracker::diffLocalYawRate(double *localYawRateRad) const
{
    if (!localYawRateRad) return false;
    if (_frameHistory.size() < 3) return false;
    if (!_map.isActive()) return false;

    const auto &a = _frameHistory[_frameHistory.size() - 3];
    const auto &b = _frameHistory[_frameHistory.size() - 2];
    const auto &c = _frameHistory[_frameHistory.size() - 1];

    const double dx1 = b.mx - a.mx, dy1 = b.my - a.my;
    const double dx2 = c.mx - b.mx, dy2 = c.my - b.my;
    const double dt = (c.recvMs - a.recvMs) / 1000.0;   // 2 帧间隔 / 2 秒
    if (dt < 0.15 || dt > 2.0) return false;

    const double mapYaw1 = (std::fabs(dx1) + std::fabs(dy1) > 0.02)
                            ? rtkMapYawFromDisplacement(dx1, dy1) : 0.0;
    const double mapYaw2 = (std::fabs(dx2) + std::fabs(dy2) > 0.02)
                            ? rtkMapYawFromDisplacement(dx2, dy2) : mapYaw1;

    double dMapYaw = mapYaw2 - mapYaw1;
    // 归一化到 (-π, π]
    while (dMapYaw >  M_PI) dMapYaw -= 2.0 * M_PI;
    while (dMapYaw <= -M_PI) dMapYaw += 2.0 * M_PI;

    // mapYaw 顺时针为正，localYaw 逆时针为正，所以 local dYaw = -map dYaw
    double rateRad = -dMapYaw / dt;

    // 限幅 ±60°/s（狗端自旋不可能超过这个，差分跳变会被滤掉）
    const double kLimit = 60.0 * M_PI / 180.0;
    if (rateRad >  kLimit) rateRad =  kLimit;
    if (rateRad < -kLimit) rateRad = -kLimit;

    *localYawRateRad = rateRad;
    return true;
}

bool RtkPoseTracker::diffLocalSpeed(double *localSpeedMps) const
{
    if (!localSpeedMps) return false;
    if (_frameHistory.size() < 2) return false;

    const auto &a = _frameHistory[_frameHistory.size() - 2];
    const auto &b = _frameHistory[_frameHistory.size() - 1];
    const double dt = (b.recvMs - a.recvMs) / 1000.0;
    if (dt < 0.15 || dt > 2.0) return false;

    const double dist = std::hypot(b.mx - a.mx, b.my - a.my);
    *localSpeedMps = dist / dt;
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
