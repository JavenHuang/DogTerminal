// ============================================================
// 航向稳定器 —— 实现
//
// 每帧的顺序固定：静止零偏/静止锁 → raw 跳变抑制（陀螺保持连续）
//                → 位移方向校验（直线时校核/重建基准）→ 输出 _yawCorrected
// 尺度标定只在建参考与直线标定时读写，与航向不是同一条链路，但同属"运动学标定"。
// 位姿融合见 Convert/RtkPoseTracker，导航推进见 MainControllerNav.cpp。
// ============================================================
#include "Control/YawStabilizer.h"

#include <cmath>
#include <QCoreApplication>
#include <QDebug>
#include <QSettings>

#include "Common/DogText.h"
#include "Config/TerminalConfig.h"
#include "Control/MotionState.h"
#include "Control/Navigator.h"
#include "Protocol/DogProtocol.h"

namespace {

// 狗体转向上限（度/秒），与 Nav/MaxTurnRate=1.1rad/s 对齐。
// 用作 raw yaw 帧间差的物理允许量基准：任何一帧的转角都不可能超过它。
constexpr double kMaxTurnRateDeg = 63.0;

}  // namespace

YawStabilizer::YawStabilizer(const TerminalConfig &cfg, Navigator &navigator,
                             MotionState &st, bool &velCtrlActive)
    : _cfg(cfg), _navigator(navigator), _st(st), _velCtrlActive(velCtrlActive)
{
}

void YawStabilizer::forceReference(double localYawRad)
{
    const double y = DogProtocol::radStd(localYawRad);
    _yawCorrected = y;
    _yawGyro = y;
    _extBias = 0.0;          // 建基准这一瞬陀螺链与真值重合，偏置归零
    _extRejectSameN = 0;     // 基准刷新后"连续超门限"计数重来
    _extRejectSign = 0;
    _lastRawYaw = y;
    _yawInit = true;
    _yawSuspect = false;
    _gyroAccum = 0.0;
    // 【2026-12-21 差分直钉】重设基准这一刻，基准就是"最近真值"：
    // 不清的话 yaw() 的 12° 监督钳位会在 400ms 内把这个新基准往旧真值上拽，
    // 建基准/重参考那一下会被抵掉。
    _truthYaw = y;
    _truthMs = nowMs();
    _lastExtMs = 0;          // 速率门的 dt 从下一帧重新起算
    _mwActive = false;
    _dispYawValid = false;
    // 航向基准刚被重设：历史里全是旧基准下的值，与新的陀螺链不同坐标系，
    // 必须清空并只留当前这一帧，否则差分对齐会拿"旧基准的 yaw"去比。
    _gyroHistHead = 0;
    _gyroHistCount = 0;
    pushGyroHist(nowMs(), y);
}

// ============================================================
// 陀螺链航向历史（延迟对齐）
//
// 差分报告的 yaw 是 t-τ 时刻的真值。要把它当成"偏置校准"而不是"直接赋值"，
// 就必须拿同一时刻的陀螺值去比较：
//     err = rtkYaw(t-τ) − (gyroYaw(t-τ) + bias)
// 拿 gyroYaw(t) 去比，残差里会混进 t-τ→t 的真实转动（30°/s × 1.3s ≈ 39°），
// 于是快转期被野值门限挡掉、慢速期按 1.5°/帧 慢拉，航向永久滞后 τ 秒。
// ============================================================
void YawStabilizer::pushGyroHist(qint64 ms, double yawRad)
{
    const double y = DogProtocol::radStd(yawRad);
    if (_gyroHistCount > 0)
    {
        const int last = (_gyroHistHead + kGyroHistN - 1) % kGyroHistN;
        // 同一毫秒重复写（状态包与控制节拍同拍）：更新最后一槽，避免环被重复样本塞满
        if (_gyroHist[last].ms >= ms)
        {
            _gyroHist[last].ms = ms;
            _gyroHist[last].yaw = y;
            return;
        }
    }
    _gyroHist[_gyroHistHead].ms = ms;
    _gyroHist[_gyroHistHead].yaw = y;
    _gyroHistHead = (_gyroHistHead + 1) % kGyroHistN;
    if (_gyroHistCount < kGyroHistN)
        ++_gyroHistCount;
}

bool YawStabilizer::gyroYawAt(qint64 fixMs, double *outRad) const
{
    if (!outRad || _gyroHistCount <= 0)
        return false;

    const int oldest = (_gyroHistHead - _gyroHistCount + kGyroHistN * 2) % kGyroHistN;
    const int newest = (_gyroHistHead + kGyroHistN - 1) % kGyroHistN;
    const qint64 tOld = _gyroHist[oldest].ms;
    const qint64 tNew = _gyroHist[newest].ms;

    // 超出历史范围：比最旧还旧（延迟超过缓冲长度）或比最新还新（时钟抖动），
    // 都视为不可用，由调用方退回当前陀螺值。
    if (fixMs < tOld - 100 || fixMs > tNew + 100)
        return false;
    if (fixMs <= tOld)
    {
        *outRad = _gyroHist[oldest].yaw;
        return true;
    }
    if (fixMs >= tNew)
    {
        *outRad = _gyroHist[newest].yaw;
        return true;
    }

    // 相邻样本线性插值，跨 ±180° 走短弧
    int prevIdx = oldest;
    for (int k = 0; k < _gyroHistCount; ++k)
    {
        const int i = (oldest + k) % kGyroHistN;
        if (_gyroHist[i].ms >= fixMs)
        {
            const GyroYawSample &a = _gyroHist[prevIdx];
            const GyroYawSample &b = _gyroHist[i];
            const double span = static_cast<double>(b.ms - a.ms);
            const double d = DogProtocol::radStd(b.yaw - a.yaw);
            const double f = (span > 1e-9)
                                 ? static_cast<double>(fixMs - a.ms) / span : 1.0;
            *outRad = DogProtocol::radStd(a.yaw + d * f);
            return true;
        }
        prevIdx = i;
    }
    *outRad = _gyroHist[newest].yaw;
    return true;
}

double YawStabilizer::yaw() const
{
    // ============================================================
    // 【差分监督钳位 · 2026-12-21 用户确认"运行期一律相信差分"】
    // 差分帧之间（10Hz，100ms 间隔）输出航向最多偏离最近一次被采信的差分真值
    // 12°＝0.2s×63°/s（狗体转向物理上限）——真转也转不到更多，所以这一钳
    // 不改变正常运动，只把上游故障挡在导航外面：
    //   18:16 状态包内容冻结，陀螺死推 5s 把航向推走 −216°；
    //   18:30 冻在 −25.14°/s 上推 1.8s，虚转 −45°；
    //   18:30:36 raw 帧间一次 +99°（标"航向跳变抑制"）。
    // 这三种都会在 100ms 内被下一差分帧钉回来，但中间那一拍足以让导航满舵反向。
    // 差分断流 >400ms（真没有真值了）自动解除，交回 IMU 推算，不会锁死航向。
    // 取在 yaw() 是因为它是喂导航/地图/上报的唯一出口，任何调用路径都逃不掉。
    // 只在"外部真值接管"模式下生效：raw 透传模式（Pose/RawOdom）与
    // 未开 ExternalYawRef 的旧行为必须保持原样，不能被钳。
    // ============================================================
    if (!_cfg.poseExternalYawRef || _truthMs <= 0)
        return _yawCorrected;
    const qint64 age = nowMs() - _truthMs;
    if (age < 0 || age > 400)
        return _yawCorrected;
    const double lim = 12.0 / kRadToDeg;
    const double dev = DogProtocol::radStd(_yawCorrected - _truthYaw);
    if (dev > lim)
        return DogProtocol::radStd(_truthYaw + lim);
    if (dev < -lim)
        return DogProtocol::radStd(_truthYaw - lim);
    return _yawCorrected;
}

void YawStabilizer::applyExternalCorrection(double localYawRad, bool fastTurn)
{
    // 不带时刻 → 用当前陀螺值比较（未做延迟对齐，等价旧行为）。
    applyExternalCorrection(localYawRad, 0, fastTurn);
}

void YawStabilizer::applyExternalCorrection(double localYawRad, qint64 fixMs,
                                            bool fastTurn, double maxStepRad)
{
    if (!_cfg.poseExternalYawRef)
    {
        // 非外部真值模式：没有"陀螺链 + 偏置"的分层结构，沿用旧的每帧硬钉，
        // 保持 Rtk/YawFollow 单独打开时的原有行为。
        forceReference(localYawRad);
        return;
    }
    if (!_yawInit)
    {
        forceReference(localYawRad);
        return;
    }

    // ============================================================
    // 【差分直钉 · 2026-12-21 用户确认"差分稳定、运行期一律相信差分"】
    // 结构上不再"只微调偏置、等它慢慢收敛"：每个差分帧都把输出钉到差分(t-τ)，
    // 唯一的限制是物理速率门——狗体转向上限 63°/s（Nav/MaxTurnRate）乘帧间隔再加
    // 10° 余量，单帧最多 60°。
    //   差分相邻帧几十度地"整块跳"，不是假值，是接收机在追刚才的真转角；
    //   按物理上限放行，2~3 帧（0.2~0.3s）就贴住真值，
    //   不需要再"冻结偏置等它稳"，那一冻结就是这次"偏 20° 从不纠、走不直"的根。
    // 只保留两道兜底（差分自己说谎时）：
    //   ① |err| > 175° → 单帧丢弃，连续同号 3 帧才认（见下方 persist 判据）；
    //   ② |err| < 1.5° → 视为噪声，不动偏置（否则航向跟着差分噪声抖，舵跟着抖）。
    // ============================================================
    const double target = DogProtocol::radStd(localYawRad);
    // 【延迟对齐】拿差分帧时刻的陀螺航向做基准，而不是当前陀螺航向。
    // 取不到历史（刚启动/断线）时退回当前值，此时门限仍能兜住大残差。
    double gyroAtFix = 0.0;
    const bool histOk = (fixMs > 0) && gyroYawAt(fixMs, &gyroAtFix);
    const double cur = DogProtocol::radStd((histOk ? gyroAtFix : _yawGyro) + _extBias);
    const double err = DogProtocol::radStd(target - cur);
    const double errAbs = std::fabs(err);
    _lastExtErr = err;   // 诊断：钉之前的残差（见 lastExtErrDeg）

    // 【已移除：两道"转动就冻结偏置"】2026-12-21 拆除，理由见函数开头的"差分直钉"。
    // 原文保留在 git 历史（fastTurn 冻结 2026-11-27、|gyro|>5°/s 冻结 2026-11-30）：
    // 那两条的前提是"差分航向的延迟远大于陀螺自漂"，靠冻结来挡延迟台阶。
    // 现场实际情况相反——狗走路时腿足步态让 gyro_z 常年 17~62°/s，冻结成了常态，
    // 差分纠偏整跑一次都进不来（局部残差恒 13~28°）；而差分相邻帧的几十度跳变
    // 本来就是"接收机在追真转角"，用物理速率门放行即可，不需要冻结。
    // 真转角/野值的兜底改由下面的 175° 门 + 连续同号 persist 判据承担。

    // 野值门限：差分与陀螺链差得离谱，只可能是差分野值或 τ 估错。
    // 实测这份日志里出现过差分 yaw 单帧跳 78°、坐标跳 613m 的情况，
    // 这种帧绝不能进偏置估计，否则一帧就把航向拉偏几十度。
    // 快转期放宽到 120°：快转时 err 本来就可能很大（延迟所致），而那时 gain
    // 只有 0.02，采信它也不会把朝向拽走；门限卡 45° 反而会让快转期完全不校，
    // 陀螺漂移只能一路累积到转向结束。
    // 【信任基线版 2026-11-30】门限放到 175°：等于不拦，只留一个"完全不可能"
    // 的兜底（差分与陀螺链差半个圆，说明 τ 估错两个数量级或串源）。
    // 原来 45°/80°，配合延迟抖动和 63°/s 转向会被正常帧命中，真值被丢。
    const double rejectRad = 175.0 / kRadToDeg;
    if (errAbs > rejectRad)
    {
        // 【持续性判据】单帧超门限仍然按野值丢弃，但"连续同号超门限"就不是
        // 野值了——差分不会连着好几个周期在同一个方向上撒谎，那是陀螺链真漂了。
        //
        // 现场 16:35 段的教训：狗满速自转（turnJoy≈0、gyro_z 达 63°/s、10 秒
        // 转了 180°），差分残差 -46°~-92° 连续 11~13 帧全被这里挡掉，于是
        // 稳定yaw 与陀螺yaw 差到 26~48°，导航拿这个错航向算 headingErr ≈0 →
        // 不给舵 → 狗一路自转，直线走成半径约 1.8m 的大圆弧。
        //
        // 所以连续 N 帧后认定是真实漂移，放行（2026-12-21 起按物理速率门 ≤60°/帧，
        // 180° 的基准偏移约 0.6~1.1s 吃完），而不是永久丢弃。
        const int sgn = (err >= 0.0) ? 1 : -1;
        if (sgn == _extRejectSign)
            ++_extRejectSameN;
        else
        {
            _extRejectSign = sgn;
            _extRejectSameN = 1;
        }
        ++_extRejectCount;

        const int persistN = _cfg.poseExtRejectPersistN;
        if (persistN <= 0 || _extRejectSameN < persistN)
        {
            const qint64 now = nowMs();
            if ((now - _extLastLogMs) > 3000)
            {
                _extLastLogMs = now;
                qWarning().noquote()
                    << QStringLiteral("[Pose] 差分航向残差 %1° 超过门限 %2°，本帧不校"
                                      "（累计 %3 帧，连续同号 %4 帧）：疑似差分野值或延时估计错误")
                           .arg(err * kRadToDeg, 0, 'f', 1)
                           .arg(rejectRad * kRadToDeg, 0, 'f', 0)
                           .arg(_extRejectCount)
                           .arg(_extRejectSameN);
            }
            return;
        }
        const qint64 now2 = nowMs();
        if ((now2 - _extLastLogMs) > 3000)
        {
            _extLastLogMs = now2;
            qWarning().noquote()
                << QStringLiteral("[Pose] 差分航向残差 %1° 连续 %2 帧同号超门限 %3°"
                                  " → 判为真实漂移（非野值），按物理速率门（≤60°/帧）拉回")
                       .arg(err * kRadToDeg, 0, 'f', 1)
                       .arg(_extRejectSameN)
                       .arg(rejectRad * kRadToDeg, 0, 'f', 0);
        }
    }
    else
    {
        _extRejectSameN = 0;
        _extRejectSign = 0;
    }

    // 【信任基线版 2026-11-30】直接钉：gain=1，去掉"单帧 ≤3°"限幅。
    // 前提是差分标定后就是绝对真值、只有延迟；而延迟已在调用侧用
    // gyroYawAt(t-τ) 对齐过，所以这里的 err 就是纯漂移，没有"t-τ→t 的真实转动"。
    // 原实现 gain 0.10 + 单帧 ≤3°（20Hz 下要 0.5s 收敛），转弯时永远追不上，
    // 稳定航向一路滞后，PP 的 headingErr 于是长期偏大。
    //
    // 【单帧限速 2026-11-30 18:07 现场】但 gain=1 会被差分航向的整块跳骗：
    // 33.5s 那一帧 差分地图航向 186.2°，而里程计航向 228°/位姿 −37°（差 −157.9°），
    // 相邻帧之间 ±50~80° 地翻（当天"航向范围"冲到 174.7°~338.1°）。
    // 150° 的假跳被一帧吃进偏置 → 位姿 yaw 瞬间拽偏 137° → PP 反向满舵 →
    // 现场"乱绕圈"。物理上偏置只吸收陀螺漂移（实测 ≤3°/s，0.26s 一帧 ≈0.8°），
    // 真转弯由陀螺链自己跟、不经过这里。
    //
    // maxStepRad：外部指定的单帧偏置吸收上限（rad，默认 -1 = 不额外限制）。
    // ============================================================
    // 【物理速率门 · 2026-12-21 差分直钉】
    // allow = 63°/s（狗体转向上限）× 本帧真实间隔 + 10°，单帧封顶 60°：
    //   · 真转角（10Hz 差分 6.3°/帧、63°/s 满转）远小于 allow → 等于直钉，残差每帧归零；
    //   · 接收机整块跳 50°/帧 会被压到 ~16°/帧，2~3 帧（0.2~0.3s）贴住，
    //     不会像 gain=1 那样一帧把位姿拽飞 137°（那是 11-30 绕圈的起因）。
    // 噪声死区 1.5°：差分 yaw 自身的量化/抖动不进偏置，否则舵跟着抖。
    // ============================================================
    const double kNoiseDeadbandRad = 1.5 / kRadToDeg;
    double step = 0.0;
    // 真值时刻先记下来：即使残差在死区内不动偏置，"最近差分真值"也要刷新，
    // 否则 400ms 一到钳位就解除、IMU 又接管（见 yaw()）。
    const qint64 nowE = nowMs();
    _truthYaw = target;
    _truthMs = nowE;
    // dt 用"上一差分帧到现在"的真实间隔。死区内的帧也要刷新时刻：
    // 否则只要残差长期落在 1.5° 死区里，_lastExtMs 就永不更新，
    // 一旦来个真偏差 dt 已经很大 → 速率门形同虚设、一帧吃掉几十度。
    const double dtE = (_lastExtMs > 0 && nowE > _lastExtMs)
                           ? qMin(static_cast<double>(nowE - _lastExtMs) / 1000.0, 1.2)
                           : 0.2;                       // 首帧按 200ms 算
    _lastExtMs = nowE;
    if (errAbs > kNoiseDeadbandRad)
    {
        const double allowDeg = qMin(kMaxTurnRateDeg * dtE + 10.0, 60.0);
        double allow = allowDeg / kRadToDeg;
        if (maxStepRad > 0.0)
            allow = qMin(allow, maxStepRad);
        step = err;
        if (step > allow) step = allow;
        if (step < -allow) step = -allow;
        _extBias = DogProtocol::radStd(_extBias + step);

        // 被速率门压住 = 差分这一帧"整块跳"超过物理可能：说明它是接收机在追真转角，
        // 或者差分串了。打一条便于现场判读，不影响放行。
        if (std::fabs(step) < std::fabs(err) - 1e-9)
        {
            if ((nowE - _extLastLogMs) > 3000)
            {
                _extLastLogMs = nowE;
                qWarning().noquote()
                    << QStringLiteral("[Pose] 差分航向单帧跳 %1°→按物理速率门限速 %2° 放行"
                                      "（%3，陀螺 %4°/s）：%5")
                           .arg(err * kRadToDeg, 0, 'f', 1)
                           .arg(step * kRadToDeg, 0, 'f', 1)
                           .arg(fastTurn ? QStringLiteral("差分快转")
                                         : QStringLiteral("差分慢速"))
                           .arg(_lastGzRad * kRadToDeg, 0, 'f', 1)
                           .arg(fastTurn ? QStringLiteral("按真转角对待")
                                         : QStringLiteral("差分与陀螺不一致，留意"));
            }
        }
    }
    _yawCorrected = DogProtocol::radStd(_yawGyro + _extBias);
}

void YawStabilizer::update(const DogOdom &odom, const DogImu &imu)
{
    if (!imu.valid)
        return;

    const qint64 now = nowMs();
    // 【航向口径】狗体 imu.rpy[2] 是右手系（z 轴朝上、逆时针为正），而地图/差分口径是
    // 顺时针为正（x=东、y=南，0=东、+90=南、-90=北）。两者互为镜像，必须取负号统一到地图口径，
    // 否则"左转"会被记成"右转"：位姿航向与差分反向增长，headingErr 越修越大，PP 反向满舵 → 绕圈。
    // 现场证据（18:18 段）：差分 yaw 0°→270.9°（左转向北），位姿地图 yaw 0°→+98°（说成右转向南），
    // 而差分位置实际 Δx=+2.94m、Δy=-2.60m（东北向），与差分航向一致、与位姿航向相反。
    const double raw = -imu.rpy[2];

    // 关闭稳定化时直接透传原始 yaw；
    // 原始模式（Pose/RawOdom）同样透传——现场要拿狗体数据本身去对照时，
    // 静止锁、跳变抑制、位移方向校核一律不参与，输出就是 imu.rpy[2]。
    if (!_cfg.yawStabilize || _cfg.poseRawOdom)
    {
        _yawCorrected = DogProtocol::radStd(raw);
        _yawGyro = _yawCorrected;
        return;
    }

    if (!_yawInit)
    {
        _yawInit = true;
        _yawCorrected = DogProtocol::radStd(raw);
        _yawGyro = _yawCorrected;
        _lastRawYaw = raw;
        _lastYawMs = now;
        _lastTickMs = now;
        _st.staticSinceMs = now;
        _gyroAccum = 0.0;
        return;
    }

    const double dt = static_cast<double>(now - _lastYawMs) / 1000.0;
    if (dt <= 0.0)
        return;
    // 狗端状态包常见 1Hz 更新，旧实现用 1.0s 上限会把整段转动直接丢弃，
    // 只剩偶发的短间隔帧参与判断，导致"真实快速转向被误判为跳变"。
    if (dt > _cfg.poseMaxGapSec)
    {
        // 真正断线/长间隔：丢弃增量，避免把长时间漂移当成转动
        _lastYawMs = now;
        _lastTickMs = now;
        _lastRawYaw = raw;
        _gyroAccum = 0.0;
        _yawSuspect = false;
        // 外部真值接管模式：长间隔不重锚到 raw（那等于运行期重标定角度），
        // 只把连续性记账清空，随后照常陀螺积分，绝对朝向等下一帧差分真值钉入。
        if (!_cfg.poseExternalYawRef)
        {
            qWarning().noquote()
                << QStringLiteral("[Pose] 状态间隔 %1s 超过上限 %2s，航向基准已重锚于 raw yaw %3°")
                       .arg(dt, 0, 'f', 2)
                       .arg(_cfg.poseMaxGapSec, 0, 'f', 1)
                       .arg(DogProtocol::radStd(raw) * kRadToDeg, 0, 'f', 2);
            return;
        }
    }
    // 注意：_lastYawMs 只在"确认是新 IMU 帧"之后才推进（见下方 newFrame 分支），
    // 重复帧不推进，这样 dt 恒为真实帧间隔，而不是 20Hz 控制节拍的 50ms。

    // 航向角速度来源：优先 IMU gyro；固件不发 gyro 字段（gyroField=false，例如老版本
    // imu_info 只有 rpy/quat/acc）时退回里程计的机体角速度 omegaBody[2]，两者都是绕 z 的角速度。
    // 不加这条兜底，零偏估计与陀螺推进项会恒为 0，航向只能跟随 1Hz raw yaw，静止漂移压不住。
    // 与 raw 同口径取负：机体逆时针（ωz>0）在地图口径下是航向减小
    const double gyroZ = -(imu.gyroField
                              ? static_cast<double>(imu.gyro[2])
                              : (odom.valid ? static_cast<double>(odom.omegaBody[2]) : 0.0));
    _lastGzRad = gyroZ;   // 供 applyExternalCorrection 判"狗是否真在转"

    if (!imu.gyroField && !_gyroFallbackLogged)
    {
        _gyroFallbackLogged = true;
        qWarning().noquote()
            << QStringLiteral("[Pose] imu_info 未带 gyro 字段，航向角速度改用 odom.omega_body[2]");
    }
    const double vBody = odom.valid
                             ? std::sqrt(static_cast<double>(odom.vBody[0]) * odom.vBody[0]
                                         + static_cast<double>(odom.vBody[1]) * odom.vBody[1])
                             : 0.0;
    // 导航/速度直控期间不能按"原地慢转"判静止：否则陀螺读数会被当成零偏，
    // 真实的慢速转向会被从 yaw 增量里扣掉，表现为 turnJoy 饱和但朝向几乎不变
    const bool controlActive = _navigator.isActive() || _velCtrlActive;
    // 速度阈值必须与"静止"的统一口径一致（RtkFusion 的 offStaticSpeed 默认 0.03）。
    // 原来卡 0.02：四足站立时 vBody 的噪声常年在 0.03 上下，静止判据于是永不成立，
    // 零偏一辈子学不到（日志里"零偏=0.000°/s"恒 0 就是这个原因），静止锁也永不触发。
    const bool still = !controlActive && odom.valid && (vBody < 0.05)
                       && (std::fabs(gyroZ) < 0.05);

    if (still)
    {
        // 静止时 gyro 读数≈零偏，低通跟踪
        _st.yawBias = _st.yawBias * 0.95 + static_cast<double>(gyroZ) * 0.05;
        if (!_staticLocked && _cfg.staticLockSec > 0.0
            && (now - _st.staticSinceMs) >= static_cast<qint64>(_cfg.staticLockSec * 1000.0))
        {
            _staticLocked = true;
            qInfo().noquote()
                << QStringLiteral("[Pose] 静止 %1s，yaw 已锁定（零偏≈%2°/s），漂移不再累计")
                       .arg(_cfg.staticLockSec, 0, 'f', 1)
                       .arg(_st.yawBias * kRadToDeg, 0, 'f', 3);
        }
        // 静止且已锁定：此时陀螺无转动证据，raw 若与连续朝向偏离很大，只可能是 IMU
        // 内部重锚（或滑移后的新基准），继续坚持旧值会让"待校核"永远学不回来。
        // 外部真值接管模式下不重锚到 raw：绝对朝向由差分真值钉入，运行期不改基准。
        if (!_cfg.poseExternalYawRef && _staticLocked)
        {
            const double gap0 = std::fabs(DogProtocol::radStd(DogProtocol::radStd(raw) - _yawCorrected));
            if (gap0 > 20.0 / kRadToDeg)
            {
                qWarning().noquote()
                    << QStringLiteral("[Pose] 静止期间 raw 基准变化 %1°（陀螺无转动证据），已重锚并解除可疑")
                           .arg(gap0 * kRadToDeg, 0, 'f', 1);
                _yawCorrected = DogProtocol::radStd(raw);
                _yawGyro = _yawCorrected;
                _yawSuspect = false;
                _lastRawYaw = raw;
                _gyroAccum = 0.0;
                return;
            }
        }
    }
    else
    {
        _staticLocked = false;
        _st.staticSinceMs = now;
    }

    // ---- 帧去重：只认"新帧" ----
    // 狗端 imu_info 会连续推同一份数据（raw/gyro/quat 逐位相同），而 onDogStateData
    // 每收到一帧都按 dt≈1s 累加一次：一个冻结的 -55.18°/s 连乘 3 帧就能把航向推掉
    // 165°，而 raw yaw 三帧纹丝不动（现场 18:40:46/47/48 正是这条，稳定yaw
    // 171.98°→119.45°→64.46°，导航随即满舵画弧）。
    // 新口径：内容与上一帧完全相同的一律不推进；新帧推进量取 raw 帧间差
    //（1Hz 采样下这才是真实转角），gyro 只用于零偏估计与两帧之间的插值。
    const bool newFrame = !_frameInit
                          || std::fabs(raw - _lastFrameRawYaw) > 1e-9
                          || std::fabs(gyroZ - _lastFrameGz) > 1e-9
                          || std::fabs(static_cast<double>(imu.quat[0]) - _lastFrameQw) > 1e-9;

    if (!newFrame)
    {
        ++_dupFrameCount;
        if (now - _dupLogMs >= 5000)
        {
            _dupLogMs = now;
            qInfo().noquote()
                << QStringLiteral("[Pose] IMU 重复帧累计 %1 帧（rat=1Hz 刷新）："
                                  "已按真实节拍用陀螺推进，航向不再是 1Hz 阶梯"
                                  "（raw=%2° gyro=%3°/s）")
                       .arg(_dupFrameCount)
                       .arg(DogProtocol::radStd(raw) * kRadToDeg, 0, 'f', 2)
                       .arg(gyroZ * kRadToDeg, 0, 'f', 2);
        }
        // 【信任基线版 2026-11-30】重复帧不再"冻结等下一帧"。
        // 现场状态包 20pps，但 raw/gyro/quat 只有 1Hz 真正刷新，其余 19 拍逐位相同。
        // 原实现整段不推进 → 航向是 1Hz 阶梯：转弯时控制侧最多滞后 1 秒，
        // PP 拿"1 秒前的角度"算 headingErr 并持续满舵，然后航向跳 40° 过冲，
        // 这就是"蛇形/画弧"的直接机制（用户反复问过"20pps 里怎么只有 1 个带姿态"）。
        // 现在按真实节拍（_lastTickMs）用陀螺推进；下一新帧再用 raw 帧间差把整段
        // 校正回真值（见下方 ExternalYawRef 分支），误差只在 1s 窗口内累积。
        const double dtTick = (_lastTickMs > 0 && now > _lastTickMs)
                                  ? static_cast<double>(now - _lastTickMs) / 1000.0 : 0.0;
        _lastTickMs = now;
        // ============================================================
        // 【重复帧死推上限 · 2026-12-21 18:16 / 18:30 现场】
        // 上面"按真实节拍用陀螺推进"只在陀螺是真值的前提下成立。现场状态包里
        // gyro_z 与 raw yaw 是同一帧的旧值：18:30:34.7~36.2 它冻在 −25.14°/s
        // （狗实际没转，raw Δyaw=0.00），连推 1.8s 就把航向推掉 45°；
        // 18:16:24.9~28.9 更狠，冻在 −43.10°/s 上推了 5s，航向虚增 −216°，
        // 新帧回来一次跳 +99°，[Rtk] 航向对齐残差 183°，导航满舵画圈。
        // 口径：两次新帧之间累计死推不超过 25°；到顶就停推、保持航向，
        // 剩余真实转角由下一新帧的 raw 帧间差一次补齐（本来就是这个口径）。
        // 25° ≈ 63°/s × 0.4s，正常 1Hz 刷新下永远到不了，只有冻结帧才会撞上。
        // ============================================================
        const double kDupReckMaxRad = 25.0 / kRadToDeg;
        if (std::fabs(_gyroAccum) >= kDupReckMaxRad)
        {
            static qint64 s_lastReckCapLogMs = 0;
            if ((now - s_lastReckCapLogMs) > 5000)
            {
                s_lastReckCapLogMs = now;
                qWarning().noquote()
                    << QStringLiteral("[Pose] 状态包内容冻结：陀螺已死推 %1°，达到上限 %2°，"
                                      "停止推进并保持航向（等下一新帧用 raw 帧间差补齐）")
                           .arg(_gyroAccum * kRadToDeg, 0, 'f', 0)
                           .arg(kDupReckMaxRad * kRadToDeg, 0, 'f', 0);
            }
            _yawCorrected = _cfg.poseExternalYawRef
                                ? DogProtocol::radStd(_yawGyro + _extBias)
                                : _yawGyro;
            return;
        }
        if (dtTick > 1e-4 && dtTick < 0.30 && !_staticLocked)
        {
            double gz = gyroZ;
            const double gzMax = kMaxTurnRateDeg / kRadToDeg;
            if (gz > gzMax) gz = gzMax;
            else if (gz < -gzMax) gz = -gzMax;
            double biasTick = _st.yawBias;
            if (std::fabs(biasTick) > 1.0) biasTick = 0.0;
            const double g = (gz - biasTick) * dtTick;
            _yawGyro = DogProtocol::radStd(_yawGyro + g);
            _gyroAccum += g;
            pushGyroHist(now, _yawGyro);
        }
        _yawCorrected = _cfg.poseExternalYawRef
                            ? DogProtocol::radStd(_yawGyro + _extBias)
                            : _yawGyro;
        return;
    }

    const double dRaw = _frameInit ? DogProtocol::radStd(raw - _lastFrameRawYaw) : 0.0;
    _lastFrameRawYaw = raw;
    _lastFrameGz = gyroZ;
    _lastFrameQw = static_cast<double>(imu.quat[0]);
    _frameInit = true;
    _dupFrameCount = 0;
    _lastYawMs = now;   // 只有新帧才推进 dt 基准

    // 零偏仅在合理范围内扣除，异常估计（如刚起步的 ±2°/s）不参与，避免反而带偏
    double biasRate = _st.yawBias;
    if (std::fabs(biasRate) > 1.0)
        biasRate = 0.0;

    // ---- 外部真值接管航向（差分标定后角度即绝对真值）----
    // 绝对朝向由差分钉入 _extBias；帧间推进用 raw 帧间差（狗体 IMU 已由狗端融合，
    // 1Hz 采样下 30~90° 的真实转角只有帧间差能还原，gyro 单点矩形积分必错）。
    if (_cfg.poseExternalYawRef)
    {
        // 【2026-11-30 raw 帧间差按"物理上限"裁决 —— 止住航向虚报转角】
        // ExternalYawRef 下陀螺链的推进量取 raw yaw 的帧间差。但 raw 会被步态
        // 振动打成野值，而"以 gyro 为参照"不可靠（gyro 是 1Hz 单点，步态里能
        // 从 -5°/s 跳到 -67°/s，拿它当基准要么放过野值、要么误杀真转）。
        //
        // 改用与陀螺完全无关的物理约束：狗体转向能力上限 1.1rad/s=63°/s
        // （TerminalConfig 的 Nav/MaxTurnRate 就是它），一帧 raw 的变化不可能
        // 超过 "63°/s × 帧间隔 + 10°"；再给 60° 的绝对封顶，防止 dt 被断流放大。
        // 2026-11-30 18:26 那份日志里，raw 在 0.2s 内从 154° 跳到 -135.7°
        // （70.3°，折合 351°/s），就是这个量级被判野值——它让稳定航向凭空多转
        // 60°，PP 满舵反向，狗边走边画弧。
        const double dtRaw = qMin(dt, 1.2);   // 断流后首帧不放大允许量
        const double rawAllowDeg = qMin(kMaxTurnRateDeg * dtRaw + 10.0, 60.0);
        bool useRaw = true;
        if (std::fabs(dRaw) * kRadToDeg > rawAllowDeg)
        {
            // 【2026-12-04 10Hz 差分下的新证据】原来这里"只告警、照旧推进"，
            // 前提是 1Hz 时 1 秒内转 60° 是真的。差分升到 10Hz 后这前提不成立：
            // 单帧 70ms 里 raw 跳 50~170°、同期陀螺只转 1~8°，8 分钟出现 10 次，
            // 且每次推进都把整条航向链平移几十到一百多度，导航随即使满舵乱走
            // ——18:07 那跑"跑飞"就是这一条链。改为：超限帧丢弃、沿用陀螺推进，
            // 但连续 3 帧同号超限就认作真实转向（防"真转了却一直不放行"）。
            const int sgn = (dRaw >= 0.0) ? 1 : -1;
            if (sgn == _rawJumpSign) ++_rawJumpSameN;
            else { _rawJumpSign = sgn; _rawJumpSameN = 1; }

            if (_cfg.poseRawYawHold && _rawJumpSameN < 3)
                useRaw = false;

            static qint64 s_lastRawJumpLogMs = 0;
            const qint64 nowJ = nowMs();
            if ((nowJ - s_lastRawJumpLogMs) > 2000)
            {
                s_lastRawJumpLogMs = nowJ;
                qWarning().noquote()
                    << QStringLiteral("[Pose] raw yaw 帧间差 %1° 超过物理上限 %2°"
                                      "（63°/s × %3s + 10°）：%4（连续同号 %5 帧）")
                           .arg(dRaw * kRadToDeg, 0, 'f', 1)
                           .arg(rawAllowDeg, 0, 'f', 1)
                           .arg(dtRaw, 0, 'f', 2)
                           .arg(useRaw ? QStringLiteral("认作真实转向，放行")
                                       : QStringLiteral("判野值，丢弃本帧、沿用陀螺"))
                           .arg(_rawJumpSameN);
            }
        }
        else
        {
            _rawJumpSameN = 0;
        }
        // 【信任基线版 2026-11-30】改为"残差校正"而不是"整段相加"。
        // 重复帧期间已经用陀螺按 20Hz 推进了一段（累计在 _gyroAccum 里），
        // 而 dRaw 是同一 1 秒窗口的真实总转角。若直接再 +dRaw 就重复累加了
        // （转 45° 会变成 90°）。这里只补 (dRaw - _gyroAccum) 的差。
        if (useRaw)
        {
            _yawGyro = DogProtocol::radStd(_yawGyro + (dRaw - _gyroAccum));
            _lastRawYaw = raw;               // 只有放行的帧才做下一帧的基准
        }
        // 丢弃时：_yawGyro 保留陀螺已推进的 _gyroAccum，_lastRawYaw 不动，
        // 下一帧仍与"最后一个好值"比较，链路不会因为一帧野值整体平移。
        _gyroAccum = 0.0;
        _yawSuspect = false;
        // 陀螺链航向入库：差分帧到达时要用"t-τ 时刻"的值做比较（见 gyroYawAt）
        pushGyroHist(now, _yawGyro);
        _yawCorrected = DogProtocol::radStd(_yawGyro + _extBias);
        return;
    }

    // ---- 连续传播：陀螺积分推进（仅新帧，dt 为真实帧间隔）----
    const double g = (gyroZ - biasRate) * dt;
    _gyroAccum += g;
    if (!_staticLocked)
        _yawGyro = DogProtocol::radStd(_yawGyro + g);
    // 陀螺链航向入库：差分帧到达时要用"t-τ 时刻"的值做比较（见 gyroYawAt）。
    // 放在推进之后，样本值才与时间戳同时刻。
    pushGyroHist(now, _yawGyro);

    const bool rawChanged = (std::fabs(raw - _lastRawYaw) > 1e-9);
    if (!rawChanged)
    {
        // raw 未更新（狗端 1Hz 刷新 + 高频状态包，或 imu 停更）：跟陀螺推算即可
        if (!_staticLocked)
            _yawCorrected = _yawGyro;
        return;
    }

    const double d = DogProtocol::radStd(raw - _lastRawYaw);
    // 帧间微抖动（0.2° 量级）不构成可校验事件：既不清零陀螺累加器，也不重锚。
    // 现场 raw 每帧都有 0.01~0.1° 的小变化，若每次变化都清零累加器，1 s 的真实转角
    // （数十度）到达时累加器只剩几毫秒的积分，必然被误判成跳变——这是旧实现
    // "每帧都丢"的直接放大来源。
    if (std::fabs(d) <= 0.2 / kRadToDeg
        && std::fabs(_gyroAccum) < _cfg.yawJumpDeg / kRadToDeg)
    {
        _lastRawYaw = raw;
        if (!_staticLocked)
            _yawCorrected = _yawGyro;
        return;
    }
    const double expect = _gyroAccum;
    const double dev = std::fabs(DogProtocol::radStd(d - expect));
    // 一致性容差：绝对下限为 yawJumpDeg，另留 4 倍陀螺积分的比例余量。
    // 真实快速转向时 d≈expect（哪怕单帧几十度）会被接受；而 IMU 基准重置时
    // raw 突变但陀螺没转，dev 会远超容差。
    const double tol = qMax(_cfg.yawJumpDeg / kRadToDeg,
                            4.0 * std::fabs(expect)) + 0.05;

    _lastRawYaw = raw;
    _gyroAccum = 0.0;

    if (dev <= tol)
    {
        // 可疑期间即使增量一致，也不能直接重锚到 raw：滑移后的 raw 会整体偏移，
        // 直接锚回会把刚才用陀螺保住的连续性又拉回去。只有 raw 已回到连续朝向附近，
        // 或位移方向已确认，才允许重锚。
        const double gap = std::fabs(DogProtocol::radStd(DogProtocol::radStd(raw) - _yawCorrected));
        if (_yawSuspect && gap > 12.0 / kRadToDeg)
        {
            _yawCorrected = _yawGyro;
            qInfo().noquote()
                << QStringLiteral("[Pose] raw 与连续朝向仍相差 %1°，暂不重锚（航向待校核）")
                       .arg(gap * kRadToDeg, 0, 'f', 1);
            return;
        }
        if (_yawSuspect)
        {
            qInfo().noquote()
                << QStringLiteral("[Pose] 航向基准已与陀螺一致（偏差 %1°），解除可疑")
                       .arg(dev * kRadToDeg, 0, 'f', 1);
            _yawSuspect = false;
        }
        // raw 为绝对基准：一致时向 raw 收敛，抑制陀螺长期漂移。
        // 但不能再"每帧硬重锚到 raw"：那样陀螺积分（含零偏补偿）每帧都被丢掉，
        // 稳定yaw 退化成 raw 的复读机——日志里"稳定yaw==陀螺yaw==raw yaw"逐帧全等、
        // 而地图 yaw 仍按 raw 的 0.2~0.3°/s 漂，就是这条造成的。
        // 小幅差按 10%/帧 收敛（20Hz 下 τ≈0.5s）；超过 5° 才认定 IMU 基准真跳了，直接重锚。
        const double gapC = DogProtocol::radStd(DogProtocol::radStd(raw) - _yawGyro);
        if (std::fabs(gapC) > 5.0 / kRadToDeg)
            _yawGyro = DogProtocol::radStd(raw);
        else
            _yawGyro = DogProtocol::radStd(_yawGyro + 0.10 * gapC);
        if (!_staticLocked)
            _yawCorrected = _yawGyro;
        return;
    }

    // ---- 不一致：用"直线位移方向"做独立裁决，而不是一律忽略 ----
    const bool dispFresh = _dispYawValid && (now - _dispYawMs) <= 5000;
    if (dispFresh)
    {
        const double devRaw  = std::fabs(DogProtocol::radStd(DogProtocol::radStd(raw) - _dispYaw));
        const double devCont = std::fabs(DogProtocol::radStd(_yawCorrected - _dispYaw));
        qWarning().noquote()
            << QStringLiteral("[Pose] yaw 跳变 %1°（陀螺积分 %2°，偏差 %3°）："
                              "位移方向 %4°，raw 偏 %5°，当前偏 %6° → %7")
                   .arg(d * kRadToDeg, 0, 'f', 1)
                   .arg(expect * kRadToDeg, 0, 'f', 1)
                   .arg(dev * kRadToDeg, 0, 'f', 1)
                   .arg(_dispYaw * kRadToDeg, 0, 'f', 1)
                   .arg(devRaw * kRadToDeg, 0, 'f', 1)
                   .arg(devCont * kRadToDeg, 0, 'f', 1)
                   .arg(devRaw <= devCont ? QStringLiteral("采用 raw（更符合实际运动方向）")
                                          : QStringLiteral("保持陀螺推算（raw 与实际运动方向不符）"));
        if (devRaw <= devCont)
        {
            _yawGyro = DogProtocol::radStd(raw);
            _yawCorrected = _yawGyro;
            _yawSuspect = false;
        }
        else
        {
            _yawCorrected = _yawGyro;   // 保留这段时间陀螺积分的真实转动
            _yawSuspect = true;
            _suspectSinceMs = now;
        }
        return;
    }

    // 无位移证据：保持陀螺推算的连续朝向并标记可疑，等下一段直线位移裁决
    _yawCorrected = _yawGyro;
    _yawSuspect = true;
    _suspectSinceMs = now;
    qWarning().noquote()
        << QStringLiteral("[Pose] 检测到 yaw 跳变 %1°（陀螺积分 %2°，偏差 %3°），"
                          "暂按陀螺推算保持连续朝向 %4°（待直线位移校核）")
               .arg(d * kRadToDeg, 0, 'f', 1)
               .arg(expect * kRadToDeg, 0, 'f', 1)
               .arg(dev * kRadToDeg, 0, 'f', 1)
               .arg(_yawCorrected * kRadToDeg, 0, 'f', 1);
}

void YawStabilizer::updateMotionHeading(const DogOdom &odom, const DogImu &imu)
{
    // 原始模式：不用位移方向去改航向基准
    if (_cfg.poseRawOdom)
    {
        _mwActive = false;
        _dispYawValid = false;
        _yawSuspect = false;
        return;
    }
    // 外部真值接管模式：位移方向重建/校核整体关闭（运行期不再重标定角度）
    if (_cfg.poseExternalYawRef)
    {
        _mwActive = false;
        _dispYawValid = false;
        _yawSuspect = false;
        return;
    }
    if (!_cfg.poseDispAssist || !odom.valid || !imu.valid)
    {
        _mwActive = false;
        return;
    }

    const double vx = odom.vBody[0];
    const double vy = odom.vBody[1];
    const double speed = std::sqrt(vx * vx + vy * vy);
    const double wyaw = imu.gyro[2];
    const double lx = odom.position[0];
    const double ly = odom.position[1];

    // 只取"向前、基本走直、角速度小"的片段：此时位移方向才代表机头朝向
    const bool straight = (speed >= _cfg.poseDispMinSpeed) && (vx > 0.0)
                          && (std::fabs(vy) <= qMax(0.15, 0.35 * std::fabs(vx)))
                          && (std::fabs(wyaw) <= 0.20);
    if (!straight)
    {
        _mwActive = false;
        return;
    }

    if (!_mwActive)
    {
        _mwActive = true;
        _mwStartX = _mwPrevX = lx;
        _mwStartY = _mwPrevY = ly;
        _mwLen = 0.0;
        _mwStartMs = nowMs();
        return;
    }

    const double step = std::sqrt((lx - _mwPrevX) * (lx - _mwPrevX)
                                  + (ly - _mwPrevY) * (ly - _mwPrevY));
    if (step > 0.6)
    {
        // 单帧位移过大（里程计重置），本窗口作废
        _mwActive = false;
        return;
    }
    _mwLen += step;
    _mwPrevX = lx;
    _mwPrevY = ly;
    // 窗口超时保护：长时间低速蠕动时重置，避免把跨越多段弯路的位移当成一条直线
    if ((nowMs() - _mwStartMs) > 15000)
    {
        _mwActive = false;
        return;
    }
    if (_mwLen < _cfg.poseDispMinDist)
        return;

    const double dx = lx - _mwStartX;
    const double dy = ly - _mwStartY;
    const double chord = std::sqrt(dx * dx + dy * dy);
    if (chord < 0.5 * _cfg.poseDispMinDist)
    {
        // 绕圈/来回：合位移方向不可信
        _mwActive = false;
        return;
    }

    // 【走反修正 2026-12-03】_yawCorrected 是"0=东、顺时针为正"口径
    // （MainControllerPose：yaw = -imu.rpy[2]），而 atan2(dy,dx) 是逆时针口径。
    // 两者差一次镜像：原地直行时 res 恒为 ~2θ，一旦超过 reanchor 门限就会
    // "依据直行位移重建航向"，把顺时针航向硬写成逆时针值 → 航向被反复拉歪，
    // 下游 PP 的 headingErr 随之反号（走反）。这里把位移方向换到同一口径。
    const double dispYaw = std::atan2(-dy, dx);
    const double res = DogProtocol::radStd(dispYaw - _yawCorrected);
    _dispYaw = dispYaw;
    _dispYawValid = true;
    _dispYawMs = nowMs();

    const double reanchorRad = _cfg.poseDispReanchorDeg / kRadToDeg;
    const double correctRad = _cfg.poseDispCorrectDeg / kRadToDeg;

    if (_yawSuspect || std::fabs(res) > reanchorRad)
    {
        qWarning().noquote()
            << QStringLiteral("[Pose] 依据直线位移重建航向：位移方向 %1°，原航向 %2°"
                              "（偏差 %3°），位移 %4m → 已采用位移方向")
                   .arg(dispYaw * kRadToDeg, 0, 'f', 1)
                   .arg(_yawCorrected * kRadToDeg, 0, 'f', 1)
                   .arg(res * kRadToDeg, 0, 'f', 1)
                   .arg(_mwLen, 0, 'f', 2);
        _yawCorrected = DogProtocol::radStd(dispYaw);
        _yawGyro = _yawCorrected;
        _yawSuspect = false;
    }
    else if (std::fabs(res) > correctRad)
    {
        // 小幅偏差多为打滑/侧向漂移，按 20% 渐进修正，不做硬跳
        qInfo().noquote()
            << QStringLiteral("[Pose] 位移方向校核：偏差 %1°，轻度修正 %2°（位移 %3m）")
                   .arg(res * kRadToDeg, 0, 'f', 1)
                   .arg(0.2 * res * kRadToDeg, 0, 'f', 1)
                   .arg(_mwLen, 0, 'f', 2);
        _yawCorrected = DogProtocol::radStd(_yawCorrected + 0.2 * res);
        _yawGyro = _yawCorrected;
    }

    _mwActive = false;
}

void YawStabilizer::loadCalibScale()
{
    const QString path = QCoreApplication::applicationDirPath()
                         + QStringLiteral("/mapcalib_%1.ini").arg(_cfg.terminalId);
    QSettings s(path, QSettings::IniFormat);
    const double v = s.value(QStringLiteral("Map/Scale"), 1.0).toDouble();
    _calibScale = (v > 1e-6) ? v : 1.0;
    if (qAbs(_calibScale - 1.0) > 1e-6)
        qInfo().noquote() << QStringLiteral("[Map] 已加载持久化标定尺度 %1（%2）")
                                 .arg(_calibScale, 0, 'f', 4)
                                 .arg(path);
}

void YawStabilizer::saveCalibScale(double scale)
{
    if (scale <= 1e-6)
        return;
    _calibScale = scale;
    const QString path = QCoreApplication::applicationDirPath()
                         + QStringLiteral("/mapcalib_%1.ini").arg(_cfg.terminalId);
    QSettings s(path, QSettings::IniFormat);
    s.setValue(QStringLiteral("Map/Scale"), scale);
    s.sync();
}
