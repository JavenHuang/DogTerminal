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
    // 【位置：分级钳制，不丢帧】
    //
    // 现场口径（2026-11-16）：差分是真值，运行期不丢帧、不重标定。这条原则
    // 不变，但"真值"不等于"每一帧都可信"：差分相邻帧间隔通常 0.1~0.3s，
    // 狗最快 2m/s，物理上不可能走出超过 0.6m 的位移。实测出现过
    //   单帧补 2.92m（断流 1.5s 后一次性补报）
    //   帧号 537 与 541 值完全相同（解算端卡住，旧值当新值）
    //   坐标整体平移 3~5m（DiffId=0 时串到别的定位单元）
    // 这三种"假跳"如果原样进融合，会把位姿一把拽走，再花几秒追回来，
    // 期间导航算的全是错的。
    //
    // 处理：超门限时按门限截断（沿原方向按比例缩到 maxJumpM），本帧照收，
    // 不丢数据；连续 3 帧同向超限才确认"狗确实跑过去了"，解除钳制接受原值。
    // 断流补报会被自然摊平成"按最大修正速率追赶"，串源则永远追不过去。
    const double maxJump = qMax(0.2, _cfg.rtkMaxJumpM);
    const double dx = cx - baseX;
    const double dy = cy - baseY;
    const double dJump = std::sqrt(dx * dx + dy * dy);

    if (dJump > maxJump && dJump > 1e-6)
    {
        const double angNow = std::atan2(dy, dx);
        // 与上一次超限同向（±30° 以内）才算"同一个方向"
        const bool sameDir = (_posJumpRun > 0)
                             && (std::fabs(DogProtocol::radStd(angNow - _posJumpAngRad))
                                 < (30.0 / kRadToDeg));
        _posJumpRun = sameDir ? (_posJumpRun + 1) : 1;
        _posJumpAngRad = angNow;
        if (recvMs > 0)
            _posJumpLastMs = recvMs;

        if (_posJumpRun >= kPosJumpConfirmN)
        {
            // 确认是真位移：放行原值，计数清零（下一次超限重新数）
            _posJumpRun = 0;
        }
        else
        {
            const double kScale = maxJump / dJump;
            cx = baseX + dx * kScale;
            cy = baseY + dy * kScale;
            ++_badJumps;

            if ((recvMs > 0) && (recvMs - _posJumpLogMs > 2000))
            {
                _posJumpLogMs = recvMs;
                qWarning().noquote()
                    << QStringLiteral("[Rtk] 差分位置跳变 %1m 超过门限 %2m，"
                                      "本帧钳制到门限（连续同向 %3/%4 帧）："
                                      "断流补报或串源，位姿不会一把拽走")
                           .arg(dJump, 0, 'f', 2)
                           .arg(maxJump, 0, 'f', 2)
                           .arg(_posJumpRun)
                           .arg(kPosJumpConfirmN);
            }
        }
    }
    else
    {
        // 【不要一帧"正常"就把计数清零】现场 11-27 的钳制日志全是"连续同向 1/3"：
        // 断流补报与正常帧交替出现（超限 0.98m → 正常 0.3m → 超限 0.95m …），
        // 原实现每遇到一帧正常就清零，计数永远到不了 3，于是**每一帧都被钳制**，
        // 位姿永远追不上差分（[Anchor] 偏差从 1.2m 滚到 3.24m，还引出主动停车）。
        // 改为时间窗：2 秒内没有再出现超限，才清零。
        if ((recvMs > 0) && (_posJumpLastMs > 0)
            && ((recvMs - _posJumpLastMs) > 2000))
        {
            _posJumpRun = 0;
        }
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
