#ifndef COMMAND_HOST_H
#define COMMAND_HOST_H

#include <QString>

#include "Protocol/DogProtocol.h"

// ============================================================
// 指令处理侧对主控制器的回调契约
//
// 下列几项都属于只由 MainController 持有的运行状态机操作：控制权申请、
// 任务取消、速度直控的进入与退出、地图参考重建、地图标定回填融合、
// 直线标定行程监控、到点复核结果作废。
// 指令处理器不拥有这些状态，只通过本接口请求，因此不必把整个
// MainController 反向包含进来。接口刻意只留这些：一旦继续膨胀，
// 说明该把状态本身挪出来了。
// ============================================================
class CommandHost
{
public:
    virtual ~CommandHost() = default;

    virtual void beginControlAcquire() = 0;
    virtual void cancelActiveTask(DogProtocol::MoveResult result, const QString &reason) = 0;
    virtual void enterVelocityMode() = 0;
    virtual void exitVelocityMode(bool sendZero) = 0;
    // 建参考必须"差分就绪"才能成功（差分启用时）。返回 false 表示这次没建成：
    // 调用方要么等下一帧重试（自动建参考），要么回拒收（人工 mapreset）。
    // 现场口径：朝东 → 等差分报几帧 → mapreset（差分坐标给狗、差分角度记 0°）。
    // 差分没到就建参考，origin/零位只能暂记 0，之后整张地图偏一个常量，改不回来。
    virtual bool resetMapReference(double localX, double localY, double localYaw) = 0;

    // 本次启动是否已完成地图参考标定。
    // 口径：终端启动后自己检查差分稳定性、自动标定一次；成功即上锁。
    // 上锁后 Router 侧一律拒收 mapreset/mapline，只回 FAILED + 告警，
    // 不再执行（避免 UIEDC 10s 一轮的标定面板把坐标系反复重写）。
    virtual bool mapReferenceLocked() const = 0;

    // 差分帧是否新鲜（差分未启用时恒 true，判据不适用）。
    // ageMs 出参给"已多少 ms 没更新"的提示用，可为 nullptr。
    virtual bool rtkFixFresh(qint64 *ageMs) const = 0;

    // 定位解是否"差分成功"（KSXT 定位解状态 ≥ [Rtk] FixMinState，默认只认固定解）。
    // 帧新 ≠ 解好：单点解的位置有米级漂移，不能拿来走路径。
    // 差分未启用 / 非串口源 / FixMinState=0 时恒 true。
    virtual bool rtkPosFixed(qint64 *ageMs) const = 0;
    // 地图标定（mapreset / mapline）成功后，把 Scale 与 refYaw 直接写给融合，
    // 现场不再依赖"4 个停点解 k/α"。由 Router 在标定成功分支里调用。
    virtual void applyMapCalibToFusion() = 0;

    // 直线标定的行程监控（mapreset 起 → mapline 止）。
    // 现场标定的动作是"从 00 点向东走 N 米"，但 N 到底是多少只能靠实测：
    // 终端全程报里程计走了多少米、路径多长、直线度、方位，收尾再把你报的米数
    // 和里程计读数对比，直接告诉 k 是偏大还是偏小。endLineTrace 需要终点坐标
    // 才能算 k，所以带上 targetMapX/targetMapY。
    virtual void beginLineTrace() = 0;
    virtual void endLineTrace(double targetMapX, double targetMapY) = 0;

    // 行程监控算出的"干净位移矢量"（相对参考点，已剔除里程计跳变帧）。
    // 直线标定应该用它来算 k 与方位：狗端 odom 在行走中会整体跳 0.6~3m，
    // (当前局部点 - 参考点) 会被污染，k 会算出 1.4x 之类的假值。
    // 返回 false 表示当前没有可用的行程数据（未标定或数据不足）。
    virtual bool lineTraceDisplacement(double *vLocalX, double *vLocalY) const = 0;

    // 取消某任务"待发布的到点复核结果"。
    // 现场口径：任何新任务都要立刻接管，旧任务直接作废。旧任务若正卡在
    // "等静置锚点再决定报 ARRIVED / 补一段"的窗口里，新任务一来它就不该再
    // 冒出迟到的到达结果——这里把它按取消处理并落一条结束事件。
    virtual bool cancelPendingArrive(quint32 taskId, const QString &why) = 0;
};

#endif  // COMMAND_HOST_H
