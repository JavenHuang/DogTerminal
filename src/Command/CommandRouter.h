#ifndef COMMAND_ROUTER_H
#define COMMAND_ROUTER_H

#include <QByteArray>

#include "Command/CommandHost.h"

class TerminalConfig;
class Navigator;
class AttitudeExecutor;
class MapTransform;
class YawStabilizer;
class DogClientBase;
class ReportService;
struct MotionState;

// ============================================================
// 下行指令处理器：报文解析 + 前置条件校验 + 下发
//
// 本类只做"一条指令进来 → 校验 → 驱动某个执行器"这件事，
// 不持有链路、定时器、控制权等运行状态，也不读时钟。
// 前置条件用到的三个运行标志（控制权、速度直控、任务活跃）以引用注入，
// 保证与主控制器看到的是同一份状态，而不是副本。
// ============================================================
class CommandRouter
{
public:
    CommandRouter(const TerminalConfig &cfg, Navigator &navigator, AttitudeExecutor &attitude,
                  MapTransform &map, YawStabilizer &yaw, DogClientBase *&dog,
                  bool &controlAcquired, bool &velCtrlActive, ReportService &report,
                  double &velFwd, double &velTurn, double &velShift, CommandHost &host,
                  MotionState &state);

    void handleAttitudeCmd(const QByteArray &body);
    void handleMoveCmd(const QByteArray &body);
    // 整段路径指令：一次给一条完整航迹，终端自己逐点推进
    void handleMovePathCmd(const QByteArray &body);
    void handleRotateCmd(const QByteArray &body, bool absolute);
    void handleMapCalibCmd(const QByteArray &body);
    void handleVelocityCmd(const QByteArray &body);
    void handleStopCmd(const QByteArray &body);
    void handleParamCmd(const QByteArray &body);

    // 速度直控被拒的统一出口：2s 节流，避免服务器高频连发把终端刷满
    void rejectVelocityCmd(const QString &reason);

    // 任务准入：状态包停推 ≠ 失联。差分仍在、控制权还在、且没到硬失联容差时，
    // 控制道照样能下发，任务就不该被挡回去（挡回去服务端会判"任务被拒"再重发）。
    bool dogReadyForTask() const;

private:
    const TerminalConfig &_cfg;
    Navigator &_navigator;
    AttitudeExecutor &_attitude;
    MapTransform &_map;
    YawStabilizer &_yaw;
    DogClientBase *&_dog;
    bool &_controlAcquired;
    bool &_velCtrlActive;
    ReportService &_report;
    // 速度直控最近一次下发量：控制节拍按 20Hz 续发，替代依赖服务器重发
    double &_velFwd;
    double &_velTurn;
    double &_velShift;
    CommandHost &_host;
    // 姿态快照：mapreset / mapline 用的局部坐标必须与导航同一份
    // （原始 odom.position 会在行走中整体跳 0.6~3m，会把参考点与尺度算歪）
    MotionState &_st;

    // 速度直控被拒的日志/反馈节流：服务器常以 10~50Hz 连发 VelocityCmd，
    // 链路掉线时每帧都会打一行"狗未就绪"，把现场终端刷满屏。
    qint64 _lastVelRejectMs = 0;
    int _velRejectCount = 0;

    // 启动静默期：UIEDC 把任务以 MQTT retained 消息发到 cmd 主题，终端一订阅
    // 就会立刻收到"上一次会话留下的最后一个任务"，直接开跑（现场表现为
    // "终端程序一启动狗自己就走了"）。启动后 StartupIgnoreMs 内收到的路径/单点
    // 任务一律丢弃，只打日志，不启动导航。
    qint64 _bootMs = 0;
    bool _startupIgnoreLogged = false;

    // 标定配套动作静默窗口：UIEDC 的标定面板固定流程是
    //   ①MapCalib(0x15, MC_RESET) ②AttitudeCmd(action=1 站立) ③RotateCmd(绝对, 地图0°朝东)
    // 终端本次启动已自动标定完成 → ①被拒，但②③仍会照常执行：现场 17:23:35
    // "收到 CALIBRATION(忽略) → 收到姿态 action=1 → 旋转启动 地图yaw=0.00°"，
    // 狗从 7° 自己转到 -57.5°，加上原地旋转的 creep 前进量，白走约 1m。
    // 这里把"被拒的标定"之后 15s 内收到的配套动作一并忽略，直到窗口结束。
    qint64 _calibTailUntilMs = 0;

    // 差分定位解门槛：_host.rtkPosFixed() 不成立时拒绝任务并回 REJECTED。
    // 返回 true = 放行。what 只用于日志/反馈文案（"单点移动"/"整段路径"…）。
    bool rtkFixGate(const QString &what, quint32 taskId);
};

#endif  // COMMAND_ROUTER_H
