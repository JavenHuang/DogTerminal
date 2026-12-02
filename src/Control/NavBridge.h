#ifndef NAV_BRIDGE_H
#define NAV_BRIDGE_H

#include <QtGlobal>

class QTimer;
class TerminalConfig;
class Navigator;
class RtkPoseTracker;
class DogClientBase;
struct MotionState;
class ReportService;

// ============================================================
// 机器狗驱动节拍与运行模式
//
// 只负责"车怎么动"这一类事：控制权申请状态机、速度直控的进入/退出与续发、
// 以及按固定节拍用最近一次缓存位姿推进导航。不解析报文、不打包上报、
// 不持有链路，定时器与运行标志都由主控制器持有，这里只借用。
//
// 抽出来的直接收益：20Hz 续发缓存（直控量）与"状态包中断后暂停盲发"
// 这两处状态原本散在主控制器里，谁都可能读写；现在只有本类写、外部只读。
// ============================================================
class NavBridge
{
public:
    NavBridge(const TerminalConfig &cfg, Navigator &navigator, RtkPoseTracker &rtk,
              DogClientBase *&dog, MotionState &st, ReportService &report,
              QTimer *acquireTimer, QTimer *velocityTimer,
              bool &running, bool &controlAcquired, bool &velCtrlActive,
              bool &rtkHold);

    // 控制权申请：重置重试计数并立即下发一次，随后交给定时器按拍重试
    void beginAcquire();
    // 控制权确认：狗端 feedback.functionMode == sdk 时进入移动模式
    void acquireTick();

    // 导航遥控量下发（含 1Hz 输出打印节流）
    void remote(double forwardJoy, double turnJoy);
    // 用最近一次缓存位姿推进一拍导航；状态包路径也走这里，避免两套算法分叉
    void stepFromCache();
    // 控制节拍：直控续发 → 过期保护 → 推进导航
    void tick();

    // 链路自愈：状态包停推（狗端会话失效）时自动重新握手，替代"人工拿遥控器点一下"
    void recoverTick();

    // 是否已"硬失联"：狗状态包停推且（差分也断流 或 超过 Nav/DogSilenceLostMs）。
    // 本类按它决定"什么时候停输出"。
    bool linkLost(qint64 now) const;
    // 是否"狗真的没了"：只有状态包停推超过 Nav/DogSilenceLostMs 才算，
    // 差分断流不算（那种情况只是暂时没有可信位姿，停输出等恢复即可，
    // 取消任务反而会把整条路径报废）。主控制器按它决定要不要取消任务。
    bool dogReallyLost(qint64 now) const;

    void enterVelocityMode();
    void exitVelocityMode(bool sendZero);

    // 续发缓存：下行指令写入，控制节拍读取；对外只允许拿引用，不允许复制
    double &velFwdRef() { return _velFwd; }
    double &velTurnRef() { return _velTurn; }
    double &velShiftRef() { return _velShift; }

    // ============================================================
    // 纯里程计位姿历史（环形缓冲，约 6s）
    //
    // 用途：差分的值描述的是 t-τ 时刻（τ 实测 1~2s，帧周期 0.26~0.37s 还会漂）。
    // 要把"过去的真值"接回"此刻"，必须知道从 t-τ 到 t 走了多少：
    //     pose(t) = RTK(t-τ) + [odom(t) - odom(t-τ)]
    // 同时 τ 本身也要靠"差分位移 ↔ 里程计位移"的对齐来在线估。
    // 两点都要一份纯 odom 的历史，不能拿已融合位姿（那已被 RTK 校正过，
    // 自反馈会把 τ 估成 0）。
    // ============================================================
    bool odomAt(qint64 targetMs, double *x, double *y) const;

private:
    struct OdomSample
    {
        qint64 ms;
        double x;
        double y;
    };
    static const int kOdomRingN = 256;   // ~6s @40Hz
    OdomSample _odomRing[kOdomRingN];
    int _odomRingHead = 0;               // 下一个写入位置
    int _odomRingCount = 0;
    qint64 _odomRingLastMs = 0;
    void pushOdomSample(qint64 now);

private:
    const TerminalConfig &_cfg;
    Navigator &_navigator;
    RtkPoseTracker &_rtk;
    DogClientBase *&_dog;
    MotionState &_st;
    ReportService &_report;
    QTimer *_acquireTimer;
    QTimer *_velocityTimer;
    bool &_running;
    bool &_controlAcquired;
    bool &_velCtrlActive;
    // 差分异常停车（由主控制器 20Hz 判定）：为真时导航量一律按零速下发，
    // 任务保持不动，等差分恢复后同一个任务从原地继续。
    bool &_rtkHold;

    int _acquireAttempts = 0;
    bool _acquireRetryDone = false;
    qint64 _lastNavOutMs = 0;

    // ---- 稳态发包：缓存 + 控制节拍统一发出 ----
    // 状态包到达率 110~260Hz 且时刻不规律，直接在 remote() 里发包会被包节奏
    // 带乱（现场实测只有 16.2pps / 62ms 间隔，狗端遥控看门狗一旦按 50ms 判
    // 超时就表现为"指令断续 → 走走停停"）。所以 remote() 只缓存最新一拍的
    // 导航输出，真正的 sendRemote 只在 flushNavRemote() 里按控制节拍发出。
    double _pendFwd = 0.0;       // 最新一拍的前进量
    double _pendTurn = 0.0;      // 最新一拍的转向量
    bool _pendValid = false;     // 自上一拍以来是否收到过新的导航输出
    bool _pendRtkHold = false;   // 待发这一拍是否应改发零速（差分异常）
    qint64 _pendMs = 0;          // 最新一次导航输出的时刻（用于判"缓存过期"）
    // 满舵无响应自愈：满舵且完全不动持续多久 / 上次唤醒时刻（10s 内只唤醒一次）
    qint64 _stallMs = 0;
    qint64 _stallWakeMs = 0;
    qint64 _gearFixMs = 0;       // 档位自愈：上次补发切档命令的时刻
    // ---- 档位动态管理（2026-12-01）----
    // 原地对准/旋转阶段强制慢速档：快档满杆 3.2m/s 时 turnJoy 给 0.5 就已经是
    // 大角速度，现场转身太快导致打滑/过冲。进入 Phase_Align/Phase_Rotate 立刻
    // 切慢速档（SDK 枚举 1），退出对准回到 Phase_Move/Settle/Idle 再切回配置档位。
    // -1 表示未初始化，flushNavRemote 首次进入时会立刻按当前状态切一次档。
    int _desiredGearLv = -1;    // 期望档位 0=慢 1=中 2=快，-1=未初始化
    // 任务起步边沿用：识别"导航从闲到忙"，在这一拍补发站立+移动模式，
    // 避免 UIEDC 的 action=1（站立）把狗钉在 stand 姿态、摇杆整段不执行。
    bool _navKnownActive = false;
    // 导航本次 active 的起始时刻：满舵自愈只允许在起步 3s 内触发。
    // 2026-11-30：满舵自愈会发 STAND_UP，狗会先站一下 —— 原地对准/差分延迟
    // 误判时（turnJoy 满、bodyVx 只有 1Hz 读数）会无故打断正常行进。
    qint64 _navActiveSinceMs = 0;
    // 上一拍导航是否在跑：用于识别"导航结束边沿"，在边沿上明确停一次，
    // 否则只靠缓存发送时，任务结束/取消后狗会保持最后一条非零遥控量。
    bool _navWasActive = false;

    // 把缓存里的导航输出发出去；唯一的高频发包出口，按控制节拍调用
    void flushNavRemote();

    // 链路自愈状态
    int _recoverTries = 0;
    qint64 _lastRecoverMs = 0;
    bool _linkWasOk = true;   // 上一次节拍里链路是否健康，用于识别"掉线边沿"

    // 速度直控最近一次下发量：控制节拍按 20Hz 续发，替代依赖服务器重发
    double _velFwd = 0.0;
    double _velTurn = 0.0;
    double _velShift = 0.0;

    // ---- 状态包降级运行（差分仍在就继续走）----
    // 狗端 SDK 状态推流被遥控流挤掉时，vx / yawRate 没有新值可用。
    // 但差分（MQ 通道）是独立的绝对真值，位姿逐帧位移就是真实速度：
    // 采样间隔 ≥400ms（差分格点 0.61×0.42m，逐拍差一定有量化锯齿），
    // 再做一阶低通，得到只用于"增益自适应/阻尼/空转判定"的近似量。
    bool _degraded = false;      // 已进入"无狗状态但差分可用"的降级运行
    qint64 _fbPrevMs = 0;        // 上一次速度采样时刻
    double _fbPrevX = 0.0;
    double _fbPrevY = 0.0;
    double _fbPrevYaw = 0.0;
    double _fbVx = 0.0;
    double _fbYawRate = 0.0;

    // 航向一阶低通（Nav/YawLpfTau）：抑制 IMU/稳定器逐秒 20~37° 的抖动，
    // 否则纯追踪每拍按错的朝向算 α，转向量左右翻 → 直线走成锯齿。
    double _yawLpf = 0.0;
    qint64 _yawLpfMs = 0;
    bool   _yawLpfInit = false;

    // 差分帧是否还算新鲜（判据与 [Rtk] GuardStop 的断流阈值一致）
    bool rtkFresh(qint64 now) const;
    // 用位姿逐帧位移推算 (前向速度, 角速度)；无足够历史时输出 0
    void fallbackVelocity(double x, double y, double yaw, double *vx, double *yawRate);
};

#endif  // NAV_BRIDGE_H
