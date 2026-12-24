#ifndef YAW_STABILIZER_H
#define YAW_STABILIZER_H

#include <QtGlobal>

#include "DogLink/DogTypes.h"   // DogOdom / DogImu

struct MotionState;
struct TerminalConfig;
class Navigator;

// ============================================================
// 航向稳定器
//
// 职责（只有这一件事）：把 IMU 的原始 yaw 变成"可信的朝向"，并维护两件制约它的量。
//   · 静止零偏在线估计 + 静止锁：静止时用陀螺均值估零偏，抑制慢漂
//   · 跳变抑制：raw yaw 突变但无位移证据时，用陀螺积分保持连续性
//   · 位移方向校验：直线前进时用里程计位移方向独立校核 / 重建航向基准
//   · 直线尺度标定：mapcalib_<id>.ini 的读写（尺度属于转向/位移硬件特性）
//
// 明确不负责：地图参考的建立（由 MainController 在参考变更时通知）、
// 位姿融合（RtkPoseTracker）、导航与上报。
//
// 输出：yaw() 是喂给导航/地图/上报的唯一朝向来源，外部不要再直接读 imu.rpy[2]。
// 依赖以引用注入，本类不持有也不销毁这些对象。
// ============================================================
class YawStabilizer
{
public:
    YawStabilizer(const TerminalConfig &cfg, Navigator &navigator,
                  MotionState &st, bool &velCtrlActive);
    ~YawStabilizer() = default;

    YawStabilizer(const YawStabilizer &) = delete;
    YawStabilizer &operator=(const YawStabilizer &) = delete;

    // 每帧里程计/IMU 入库：先稳定航向，再做位移方向校验
    void update(const DogOdom &odom, const DogImu &imu);
    void updateMotionHeading(const DogOdom &odom, const DogImu &imu);

    // 稳定后的局部 yaw（逆时针为正，rad）
    // 【差分监督钳位 · 2026-12-21】返回"差分帧之间最多偏离真值 12°"的航向。
    // 定义移到 .cpp：需要 nowMs() / radStd / kRadToDeg。
    double yaw() const;

    // 外部真值接管航向（差分标定后角度即绝对真值）：把局部 yaw 直接钉到指定值，
    // 并重置陀螺连续性状态（连续推算、raw 对齐、运动窗口）。此后 update() 从该值
    // 继续陀螺积分桥接；运行期不再触发位移重建/raw 重锚/可疑裁决。
    // 【只用于"建参考/静止对齐"这一瞬】逐帧喂差分请用 applyExternalCorrection()。
    void forceReference(double localYawRad);

    // 外部真值逐帧校准（差分延迟 τ=Rtk/DelaySec 时必须走这条，不能再用 forceReference）。
    //
    // 结构：内部维护两条量——
    //   _yawGyro   纯陀螺链（只在 forceReference 建基准时对齐一次）
    //   _extBias   差分相对陀螺链的偏置
    //   输出 _yawCorrected = _yawGyro + _extBias
    //
    // 【2026-12-21 差分直钉】口径已从"只慢慢吸收漂移"改成"每帧钉到差分(t-τ)"：
    //   代价是 τ×ω（τ=0.15、55°/s 转向约 8°，转弯结束即归零、有界）；
    //   收益是残差不再长期挂着（旧口径下 13~28° 从头到尾没人纠，4.7m 段横着走 1.4m）。
    //   只留两道兜底：|err|>175° 单帧丢弃（连续同号 N 帧才认），|err|<1.5° 视为噪声不动。
    //   单帧步长受物理速率门限制：63°/s × dt + 10°，单帧最多 60°。
    //
    // 【延迟对齐】fixMs = 这一帧差分数据实际描述的时刻（t-τ）。
    // 比较对象必须是"同一时刻"的两条量：
    //     err = rtkYaw(t-τ) − (gyroYaw(t-τ) + bias)
    // 而不是 rtkYaw(t-τ) − (gyroYaw(t) + bias)。后者把 t-τ→t 这段真实转动
    // 也算进了残差里（30°/s × 1.3s ≈ 39°），历史上这条就是"转弯画大弧"的来源。
    //
    // fastTurn = 调用方按差分自身角速度判定（>5°/s）。现仅用于诊断打印：
    // 直钉之后转动期也照常钉，不再靠"冻结"躲延迟。
    void applyExternalCorrection(double localYawRad, qint64 fixMs, bool fastTurn,
                                 double maxStepRad = -1.0);

    // 兼容旧调用：不带时刻时按"当前陀螺值"比较（等价于未做延迟对齐）。
    void applyExternalCorrection(double localYawRad, bool fastTurn);

    // 取 fixMs 时刻的陀螺链航向（相邻样本线性插值）。历史不够/时刻超出范围返回 false。
    bool gyroYawAt(qint64 fixMs, double *outRad) const;

    // 诊断量（只读）：偏置与因野值被拒的次数
    double externalBias() const { return _extBias; }
    int externalRejectCount() const { return _extRejectCount; }
    // 【2026-12-21 差分直钉】上一帧"钉之前"的残差（度）：差分(t-τ) 与陀螺链之差。
    // 钉住之后它不再累积成航向误差，但仍是最灵敏的 τ/噪声指示：持续 10° 以上
    // 说明 Rtk/DelaySec 偏小（τ 误差 ≈ 残差 ÷ 差分角速度）或差分流噪声变大。
    double lastExtErrDeg() const { return _lastExtErr * 57.29577951308232; }

    // 诊断量（只读）：陀螺积分推算的连续 yaw、静止锁状态、航向是否待校核
    double gyroYaw() const { return _yawGyro; }
    bool staticLocked() const { return _staticLocked; }
    bool yawSuspect() const { return _yawSuspect; }

    // 持久化的直线标定尺度
    double calibScale() const { return _calibScale; }
    void loadCalibScale();
    void saveCalibScale(double scale);

private:
    const TerminalConfig &_cfg;
    Navigator &_navigator;
    MotionState &_st;
    bool &_velCtrlActive;

    bool _yawInit = false;
    double _yawCorrected = 0.0;   // 稳定后的局部 yaw（逆时针为正）
    double _lastRawYaw = 0.0;
    int    _rawJumpSign = 0;       // raw yaw 超物理上限帧的符号（+1/-1）
    int    _rawJumpSameN = 0;      // 连续同号超限帧数（≥3 认作真实转向）
    double _gyroAccum = 0.0;      // 自上次 raw yaw 变化以来的陀螺积分 rad
    // 【2026-11-30 18:07】最近一次 z 轴角速度（rad/s，已按 kMaxTurnRateDeg 钳位前）。
    // 用途：applyExternalCorrection 判"狗是否真在转"。转动期一格差分角都不采信，
    // 航向完全交给陀螺链（现场 raw 与陀螺链逐帧一致，误差 0.2°/s 级）。
    double _lastGzRad = 0.0;
    double _yawGyro = 0.0;        // 陀螺积分推算的连续 yaw（raw 停更/突变时保持连续性）
    // 外部真值偏置：输出 = _yawGyro + _extBias。差分只改这里，不改陀螺链。
    double _extBias = 0.0;
    int _extRejectCount = 0;      // 因 |err| 超过野值门限而未应用的帧数
    int _extRejectSameN = 0;      // 连续"同号超门限"的帧数（持续性判据）
    int _extRejectSign = 0;       // 上一次超门限残差的符号（+1/-1）
    qint64 _extLastLogMs = 0;     // 野值/大残差告警节流
    // 【2026-12-21 差分直钉】上一次差分帧的时刻：用来算速率门的 dt。
    qint64 _lastExtMs = 0;
    double _lastExtErr = 0.0;    // 上一帧"钉之前"的残差 rad（诊断用，见 lastExtErrDeg）
    // 【2026-12-21 差分监督钳位】最近一次被采信的差分真值（局部系）及其时刻。
    // 用途：差分帧之间输出航向最多偏它 12°，把"状态包冻结、陀螺死推"这类
    // 上游故障挡在导航之外；差分断流 >400ms 自动解除，交回 IMU 推算。
    double _truthYaw = 0.0;
    qint64 _truthMs = 0;
    bool _yawSuspect = false;     // 航向基准可疑（检测到跳变且尚无位移证据）
    qint64 _suspectSinceMs = 0;
    qint64 _lastYawMs = 0;
    // 【2026-11-30】真实控制节拍时刻：与 _lastYawMs（新帧时刻，姿态 1Hz 时跨 1s）
    // 分开。重复帧也要按真实节拍用陀螺推进，否则航向变成 1Hz 阶梯。
    qint64 _lastTickMs = 0;
    bool _staticLocked = false;
    bool _gyroFallbackLogged = false;   // 已提示过"imu 无 gyro 字段、改用里程计角速度"

    // ---- IMU 帧去重（狗端会连续推同一份 imu_info，raw/gyro/quat 逐位相同）----
    // 旧实现每收到一帧都按 (gyroZ*dt) 积分一次，同一个冻结的 -55°/s 连乘 3 帧
    // 就能把航向推掉 165°（现场"稳定yaw 一帧内掉 52.5°、而 raw 三帧不动"）。
    // 现在用"上一新帧的 raw"做帧间差推进，内容相同的帧一律不推进。
    double _lastFrameRawYaw = 0.0;
    double _lastFrameGz = 0.0;
    double _lastFrameQw = 0.0;
    bool   _frameInit = false;
    qint64 _dupLogMs = 0;         // 重复帧告警节流
    qint64 _dupFrameCount = 0;    // 累计重复帧数

    // 位移方向校验：直线前进窗口
    bool _dispYawValid = false;
    double _dispYaw = 0.0;        // 最近一次有效直线位移方向（局部坐标，rad）
    qint64 _dispYawMs = 0;
    bool _mwActive = false;
    double _mwStartX = 0.0;
    double _mwStartY = 0.0;
    double _mwPrevX = 0.0;
    double _mwPrevY = 0.0;
    double _mwLen = 0.0;
    qint64 _mwStartMs = 0;

    double _calibScale = 1.0;     // 持久化的直线标定尺度

    // ---- 陀螺链航向历史（延迟对齐用）----
    // 差分的值是 t-τ 时刻的，要拿"t-τ 时刻的陀螺航向"跟它比。
    // 128 槽 @20~50Hz ≈ 2.5~6s，覆盖现场 1.0~1.3s 的延迟并留余量。
    struct GyroYawSample
    {
        qint64 ms = 0;
        double yaw = 0.0;
    };
    static const int kGyroHistN = 128;
    GyroYawSample _gyroHist[kGyroHistN];
    int  _gyroHistHead = 0;       // 下一个写入位置
    int  _gyroHistCount = 0;
    void pushGyroHist(qint64 ms, double yawRad);
};

#endif  // YAW_STABILIZER_H
