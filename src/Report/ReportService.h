#ifndef REPORT_SERVICE_H
#define REPORT_SERVICE_H

#include <QtGlobal>
#include <QByteArray>
#include <QString>

#include "Protocol/DogProtocol.h"   // DogState / TerminalStatus / MoveResult

struct MotionState;

class TerminalConfig;
class MqLink;
class MapTransform;
class Navigator;
class YawStabilizer;
class RtkPoseTracker;
class DogClientBase;

// ============================================================
// 上行上报服务
//
// 职责（只有这一件事）：把终端当前状态打包成协议消息，按三条路由键发出去。
//   state.<id>      位置/朝向/电量/执行状态（1 Hz，StateReport）
//   heartbeat.<id>  终端状态机心跳（1 Hz）
//   feedback.<id>   任务反馈（按事件，不周期发）
//
// 明确不负责：控制台诊断打印（见 Report/StatePrinter）、导航决策、命令解析。
// 依赖以引用/指针引用注入，本类不持有也不销毁这些对象；
// 指针用"引用指针"是为了能在连接建立/断开后看到最新的 _dog/_mq，而不是抓着构造时的空指针。
// ============================================================
class ReportService
{
public:
    ReportService(const TerminalConfig &cfg, MqLink *&mq, MapTransform &map, YawStabilizer &yaw,
                  RtkPoseTracker &rtk, DogProtocol::TerminalStatus &status, DogClientBase *&dog,
                  Navigator &navigator, bool &controlAcquired, bool &velCtrlActive,
                  MotionState &state, const bool &rtkFixed);
    ~ReportService() = default;

    ReportService(const ReportService &) = delete;
    ReportService &operator=(const ReportService &) = delete;

    // 状态机推进：连接/控制权/执行中 → 四态，变化时打一条日志
    void update();

    void publishState();
    void publishHeartbeat();
    void publishFeedback(quint32 taskId, DogProtocol::MoveResult result, const QString &message);

    // 任务结束：报文比普通反馈多一个剩余距离，且先刷新一帧位置再发
    void publishTaskResult(quint32 taskId, DogProtocol::MoveResult result,
                           double remainingDist, const QString &message);

    // 供任务反馈与调试取当前位置；纯计算，无副作用
    DogProtocol::DogState buildDogState() const;

    // 断链期暂存的任务反馈：链路就绪后补发（由 publishState 每拍顺带调用）
    void flushPendingFeedback();

private:
    void stashPendingFeedback(quint32 taskId, const QByteArray &packet);
    // 同任务的终态已经成功送出后，丢掉它的旧副本，避免补发出一条重复到达
    void dropPendingFeedbackFor(quint32 taskId);
    const TerminalConfig &_cfg;
    MqLink *&_mq;
    MapTransform &_map;
    YawStabilizer &_yaw;
    RtkPoseTracker &_rtk;
    DogProtocol::TerminalStatus &_status;
    DogClientBase *&_dog;
    Navigator &_navigator;
    bool &_controlAcquired;
    bool &_velCtrlActive;
    // 姿态快照：位置取它（已含抗跳变死推算与静置锚定修正），
    // 不直接读 odom.position，否则上报的地图位置和导航用的位置会是两套
    MotionState &_st;
    // 定位解是否达到可移动门槛（MainController 每拍刷新）。calibrated 与它绑定：
    // 服务端只看 status=3 + calibrated=true 才下发任务，所以"差分没固定"必须让
    // calibrated 为假，否则服务端会一直发任务、终端一直回 REJECTED。
    const bool &_rtkFixed;

    // calibrated 翻转日志（只在变的时候打一条，见 publishState）
    bool _calibLog = false;
    bool _hasCalibLog = false;

    // 断连占位保护：狗链路断了（isConnected() 翻假）或位姿还没成立时，
    // DogState 的位姿字段无人填充。旧实现会把"全 0"报文照发，服务端就把狗
    // 钉到地图原点 (0,0,0)。这里缓存最后一帧有效位姿，断连时回填它并保留
    // dogConnected=false，让服务端表现为"原地停住"而不是"跳到原点"。
    mutable DogProtocol::DogState _lastGoodState;
    mutable bool _hasLastGoodState = false;

    // 经纬度缓存（2026-12-09 坐标系定案：DogState.x/y 恒为经/纬，z 恒为 0）
    // 差分断流时不再退回"米制数值"——那会让服务端在地图上报出 (3.2, -11.4) 这种
    // 既不是经纬度、也不是它认的米制的数。断流时冻在最后一帧经纬度，
    // 狗本来也停住不动，比跳一段假坐标可接受。
    mutable double _lastGeoLon = 0.0;
    mutable double _lastGeoLat = 0.0;
    mutable bool _hasLastGeo = false;

    // 断链期任务反馈暂存（2026-12-09 现场：17:38:33 MQ 断链，17:38:45 狗到点，
    // 那条 ARRIVED 直接被 publish 丢掉，服务端一直等不到完成，终端就停在原地）。
    // 只留最后一条：终态"必须且只发一次"，堆多条旧任务反馈只会让服务端误判。
    bool _fbPending = false;
    quint32 _fbPendingTaskId = 0;
    QByteArray _fbPendingBody;
    qint64 _fbPendingMs = 0;
};

#endif  // REPORT_SERVICE_H
