#ifndef RTK_JUMP_GATE_H
#define RTK_JUMP_GATE_H

#include <QtGlobal>

#include <functional>

struct TerminalConfig;
class RtkFusion;

// ============================================================
// 差分单帧跳变门控
//
// 只做一件事：给定本帧差分位姿与"上一帧被接受的基准"，判这一帧该不该进融合。
// 位移超限 → 野值丢弃；航向超限时再分三种成因：
//   A 狗真转了（里程计同期同号同量级）→ 接受，且绝不清零位；
//   B 狗没转、差分航向连跳同一角度簇 ≥600ms → 判模块重启，重取零位后接受；
//   C 狗转了但差分反向/量级差 >60° → 轴向或符号错，丢弃并告警。
// 只判、不改变位姿基准；基准由 RtkPoseTracker 在本帧被接受后更新。
// ============================================================
class RtkJumpGate
{
public:
    RtkJumpGate(const TerminalConfig &cfg, RtkFusion &fusion);

    // 返回 false 表示本帧应丢弃（调用方直接 return）
    // 位置超门限时：串口通道(Source=serial)丢整帧；MQ 通道只诊断、原样放行。
    bool accept(double &cx, double &cy, double yawRad, qint64 recvMs,
                double baseX, double baseY, double baseYawRad,
                bool hasOdom, double omyawRad);

    // 本帧被接受后记录里程计地图 yaw，作为下一帧判"真转向/假重启"的基准
    void noteAccepted(bool hasOdom, double omyawRad);

    // 差分"基准可用"判据（固定解 + 定向有效）。未注入时按可用处理。
    // 串口通道下"连续 3 帧超门限就放行并前移基准"必须过这一关：12-17 现场
    // 那 8 次 1~4.4m 的"重锚"全部发生在单点解帧上，等于把单点误差写成基准。
    void setFixGate(std::function<bool()> fn) { _fixGate = std::move(fn); }

    // 地图参考变更：旧参考下的 yaw 基准全部作废，重启判据从头开始
    void reset();

    quint32 badJumps() const { return _badJumps; }
    int restarts() const { return _restarts; }

private:
    const TerminalConfig &_cfg;
    RtkFusion &_fusion;

    int    _yawJumpRun = 0;          // 同一角度簇已连续多少帧
    qint64 _jumpSinceMs = 0;         // 该角度簇起始时刻（0 = 未开始）
    bool   _rejectYawValid = false;  // 上一次被拒的航向是否可比较
    double _rejectYawRad = 0.0;
    quint32 _badJumps = 0;
    int _restarts = 0;
    bool _rebaseExhausted = false;   // 零位重取已达上限：此后航向跳变只丢弃，不再改写基准

    double _odomYawRad = 0.0;        // 最近一次被接受帧的里程计地图 yaw
    bool   _odomYawValid = false;

    // 位置跳变分级钳制
    enum { kPosJumpConfirmN = 2 };  // 连续同向超限帧数才确认是真位移（2026-11-30 3→2：3.5m 门限下 0.8s 太久）
    int    _posJumpRun = 0;          // 连续同向超限已有多少帧（0=未超限）
    double _posJumpAngRad = 0.0;     // 上一次超限的位移方向
    qint64 _posJumpLastMs = 0;       // 最近一次超限时刻（时间窗清零用）
    qint64 _posJumpLogMs = 0;        // 日志节流
    qint64 _yawJumpLogMs = 0;        // 航向诊断日志节流
    int    _serialRejectRun = 0;     // 串口通道：连续超门限丢帧计数（见 accept 里 2026-12-08 段）
    std::function<bool()> _fixGate;  // 基准可用判据（未注入 = 可用）
    qint64 _notFixLogMs = 0;         // "非固定解丢帧"日志节流
};

#endif  // RTK_JUMP_GATE_H
