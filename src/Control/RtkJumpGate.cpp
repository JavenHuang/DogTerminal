// ============================================================
// 差分单帧跳变门控 —— 实现
// 判定逻辑整体来自 RtkPoseTracker::onFrame 的原"单帧跳变"段，判据与日志文本不变。
// 航向跳变必须区分三种成因，否则"原地转向"会被当成"模块重启"反复打断零位
// （原地转向时位置本来就不变，用"位置没动"证明"航向不该动"是逻辑上不成立的）。
// 聚类判据用时间窗而非帧数：同一条报文重复到达会让帧数翻倍，时间窗不受影响。
// ============================================================
#include "Control/RtkJumpGate.h"

#include <cmath>
#include <QDebug>
#include <QString>

#include "Common/DogText.h"
#include "Config/TerminalConfig.h"
#include "Convert/RtkFusion.h"
#include "Protocol/DogProtocol.h"

RtkJumpGate::RtkJumpGate(const TerminalConfig &cfg, RtkFusion &fusion)
    : _cfg(cfg), _fusion(fusion)
{
}

bool RtkJumpGate::accept(double &cx, double &cy, double yawRad, qint64 recvMs,
                         double baseX, double baseY, double baseYawRad,
                         bool hasOdom, double omyawRad)
{
    // ============================================================
    // 【信任基线版 2026-11-30】位置不再钳制，坐标原样放行。
    //
    // 现场口径已经反复确认：差分标定后位置是真值，唯一缺陷是每帧延迟在
    // 0.3~1.3s 之间抖动。而原实现的判据"相邻帧位移不该超过 maxJumpM"默认
    // 帧间隔=真实时间间隔 —— 这个前提不成立：3.2m/s × 1.1s 抖动 = 3.5m 的
    // 合法帧间差。现场日志里几乎每一帧都在"[Rtk] 差分位置跳变 … 钳制到门限"，
    // 真位移被截成 0.8m，位姿越走越落后，导航 dist 乱跳（1.08→1.52→8.99）。
    //
    // 现在只做诊断、不修改坐标 —— 越界处理统一交给上游 Anchor。
    // ============================================================
    const double dx = cx - baseX;
    const double dy = cy - baseY;
    const double dJump = std::sqrt(dx * dx + dy * dy);
    const double maxJump = qMax(0.2, _cfg.rtkMaxJumpM);
    if (dJump > maxJump && (recvMs > 0) && (recvMs - _posJumpLogMs > 2000))
    {
        _posJumpLogMs = recvMs;
        qWarning().noquote()
            << QStringLiteral("[Rtk] 差分帧间位移 %1m（诊断用，门限 %2m）："
                              "按延迟抖动口径放行，不改坐标")
                   .arg(dJump, 0, 'f', 2)
                   .arg(maxJump, 0, 'f', 2);
    }

    // ============================================================
    // 【航向：只诊断，不拦】
    //
    // 单帧门控无法区分"差分野值"和"狗真转了 40°"——判错的代价太大：
    // 判成野值 → 真转向被吃掉（16:35 段连续 11~13 帧被 45° 门限挡掉，
    //   导航 headingErr≈0，直线走成半径 1.8m 的大圆弧）；
    // 判成真转 → 野值直接进朝向。
    // 唯一可靠判据是"连续同号超门限 N 帧"（YawStabilizer::applyExternalCorrection
    // 的 _extRejectSameN，配 Pose/ExtRejectPersistN）。所以这里放行，
    // 只把"里程计同期有没有转过同样的角度"打出来，供现场对账。
    if (hasOdom && _odomYawValid && (recvMs > 0)
        && (recvMs - _yawJumpLogMs > 3000))
    {
        const double dpsiRtk =
            DogProtocol::radStd(yawRad - baseYawRad) * kRadToDeg;
        const double dpsiOdo =
            DogProtocol::radStd(omyawRad - _odomYawRad) * kRadToDeg;
        if (std::fabs(dpsiRtk) > _cfg.rtkMaxJumpDeg)
        {
            _yawJumpLogMs = recvMs;
            qWarning().noquote()
                << QStringLiteral("[Rtk] 差分航向单帧跳 %1°，门限 %2°；"
                                  "同期里程计转了 %3°（同号=%4）→ 由航向持续性判据裁决")
                       .arg(dpsiRtk, 0, 'f', 1)
                       .arg(_cfg.rtkMaxJumpDeg, 0, 'f', 0)
                       .arg(dpsiOdo, 0, 'f', 1)
                       .arg((dpsiRtk * dpsiOdo >= 0.0) ? QStringLiteral("是")
                                                      : QStringLiteral("否"));
        }
    }

    return true;
}

void RtkJumpGate::noteAccepted(bool hasOdom, double omyawRad)
{
    if (hasOdom)
    {
        _odomYawRad = omyawRad;
        _odomYawValid = true;
    }
}

void RtkJumpGate::reset()
{
    _odomYawValid = false;
    _jumpSinceMs = 0;
    _yawJumpRun = 0;
    _rejectYawValid = false;
    // 新参考下航向基准本来就要重取，重取次数重新计数
    _restarts = 0;
    _rebaseExhausted = false;
}
