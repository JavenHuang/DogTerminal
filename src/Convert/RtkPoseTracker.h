#ifndef RTK_POSE_TRACKER_H
#define RTK_POSE_TRACKER_H

#include <QByteArray>
#include <QString>
#include <QtGlobal>

#include <functional>

#include "Control/RtkJumpGate.h"
#include "Convert/RtkAnchor.h"
#include "Convert/RtkFrameReader.h"
#include "Convert/RtkFusion.h"   // RtkFusion::SrcNone/SrcRtk/SrcHold（对外返回值）
#include "Protocol/DogProtocol.h"   // AbsPoseCmd（串口通道直接送入）

struct MotionState;
class TerminalConfig;
class MapTransform;
class CalibPanel;

// ============================================================
// 差分(RTK)位姿跟踪器
//
// 职责（且只有这一件事）：把"服务器/差分模块给的绝对位姿"变成终端可用的位姿源。
//   · 收帧：取读取器读出的位姿，做接收周期/航向范围统计、是否断流判定
//   · 观测：位置/航向与里程计的偏差统计、Δψ 增量校核、首帧基线日志
//   · 融合：与里程计增量融合出局部位姿与地图位姿（RtkFusion 负责数学）
//   · 标定：k/α 与零位（b）的在线求解与 rtkcalib_<id>.ini 持久化
//   · 面板：1Hz 快照送 CalibPanel
//
// 已拆出的协作类（各自单一职责，不反向依赖本类）：
//   · RtkFrameReader：载荷(JSON/二进制) → AbsPoseCmd，含 ID 过滤与前几帧原样打印
//   · RtkJumpGate   ：单帧跳变门控（野值丢弃 / 真转向 / 模块重启 / 轴向错）
//
// 明确不负责：导航推进、上报打包、命令下发、地图参考的建立（只会在参考变更时被通知）。
// 依赖以引用注入，本类不持有也不销毁这些对象。
// ============================================================
class RtkPoseTracker
{
public:
    RtkPoseTracker(const TerminalConfig &cfg, MapTransform &map,
                   RtkFusion &fusion, MotionState &state);
    ~RtkPoseTracker() = default;

    RtkPoseTracker(const RtkPoseTracker &) = delete;
    RtkPoseTracker &operator=(const RtkPoseTracker &) = delete;

    // 标定面板（可空）：[Rtk] Enabled=false 时仍会创建，用于显示"纯里程计基线"
    void setPanel(CalibPanel *panel) { _panel = panel; }

    // ---- 两条外部判据（由 MainController 注入，本类不反向依赖它）----
    // ① 基准可用：定位解固定 + 双天线定向有效。为 false 时，静止期"判接收机
    //    重解、基准前移"和跳变门控的"3 帧放行"一律不许动基准 —— 单点解的
    //    1~4m 误差被写进地图基准，就是 12-17 现场"每次停车跳 3~4m"的来源。
    void setFixGate(std::function<bool()> fn)
    {
        _fixGate = std::move(fn);
        _jump.setFixGate(_fixGate);
    }
    // ② 控制权在狗端（functionMode != sdk，遥控/被接管）：状态包的 vx/Δ 恒 0，
    //    "狗没动"这个判据整体不成立，静止期分支必须停用，交给跳变门控按
    //    "超门限就丢"处理（固定解下连续 3 帧才算真位移）。
    void setDogControlGate(std::function<bool()> fn) { _dogCtrlGate = std::move(fn); }

    // 断流告警（只告警不干预；阈值 = max(配置值, 3 个实测平均周期)）
    void checkStale();

    // 收一帧差分位姿（MQ 通道载荷不带本终端协议头，故无时间戳参数）
    void onFrame(const QByteArray &body);

    // 串口 NMEA 通道（[Rtk] Source=serial）已经换算好的位姿：跳过载荷解析，
    // 其余流程（跳变门控/融合/标定/面板）与 onFrame 完全一致。
    void onAbsPose(const DogProtocol::AbsPoseCmd &cmd);

    // 融合位姿：局部坐标（导航用）/ 地图坐标（上报用）
    bool fusedLocalPose(double *lx, double *ly, double *lyaw, int *src) const;
    bool fusedMapPose(double *mx, double *my, double *myaw, int *src) const;

    // 当前导航位姿来源（RtkFusion::SrcNone / SrcRtk / SrcHold）
    int poseSrc() const { return _navPoseSrc; }
    void setPoseSrc(int src) { _navPoseSrc = src; }

    // 地图参考变更：融合偏移属旧参考，必须清空；重启判据的里程计基准也一并作废
    void onMapRefReset();

    // 真正生效的航向零位：mapreset 时把当时的差分 yaw 记成零位，之后
    // mapYaw = 差分yaw - 零位。面板/上报只认这个值，不再显示融合模块里那套
    // "b/α"（融合在 UseForPose=false 时不参与位姿，显示出来只会误导现场）。
    void setMapYawZero(double rad, bool valid) { _mapYawZeroRad = rad; _mapYawZeroValid = valid; }
    double mapYawZeroRad() const { return _mapYawZeroRad; }
    bool mapYawZeroValid() const { return _mapYawZeroValid; }

    // 任务边界同步：导航开始/结束时各喂一次，融合只在边沿吸附（段内不跟踪）
    void setNavActive(bool active);

    // 标定持久化路径（rtkcalib_<id>.ini，与 mapcalib 同目录）
    QString calibPath() const;

    // ---- 静置锚点（[Rtk] AnchorMode=rest）----
    // 只产"停稳后的差位置中值"，不产生位姿流；要不要修正、怎么换算成局部
    // 由 MainController 决定（见 MainControllerPose::applyRtkAnchor）。
    bool takeAnchor(double *x, double *y, int *frames, double *spread);
    QString anchorText() const { return _anchor.describe(); }
    qint64 lastAnchorFrameMs() const { return _anchor.lastFrameMs(); }

    // ---- 最近一帧差分位姿（已通过跳变门控）----
    // 给"差分位置跟随"用：数值变了才代表跨了格点，没变就是同格冻结。
    // 返回 false 表示还没收到过可用的帧（或被门控挡住，值保持在上一帧）。
    // yawRad：可选出参，地图系航向（0=正东，顺时针为正，rad）；不需要传 nullptr。
    bool lastFix(double *x, double *y, qint64 *recvMs, double *yawRad = nullptr) const;

    // 静止期判定"接收机重解"后置位：调用方据此把位姿重锚（基准前移、位姿不动），
    // 否则差分坐标整体平移的那一下会被当成狗走了 3m 直接写进位姿。
    bool takeStaticRebase()
    {
        const bool f = _staticRebasePending;
        _staticRebasePending = false;
        return f;
    }

    // 诊断：是否已收到过差分帧 / 最近一帧时刻（上报与打印用）
    bool seen() const { return _rtkSeen; }

    // ---- 原始大地坐标（串口通道专用）----
    // 串口 NMEA 源把接收机直出的 lat/lon/alt 原样挂进来，上报服务再把它们放进
    // DogState 的 x/y/z 带给服务端（不做 ENU 换算）。MQ 通道没有大地坐标。
    void setRawGeodetic(double lat, double lon, double alt)
    {
        _rawLat = lat;
        _rawLon = lon;
        _rawAlt = alt;
        _rawGeoValid = true;
    }
    bool rawGeodetic(double *lat, double *lon, double *alt) const
    {
        if (!_rawGeoValid)
            return false;
        *lat = _rawLat;
        *lon = _rawLon;
        *alt = _rawAlt;
        return true;
    }

    // 航向偏置是否已可用：AutoYawOffset=false 时恒为 true（直接用 ini 值）；
    // =true 时只有"启动静止窗口"跑完、自动标定锁定后才为 true。
    // 参考建立/导航都必须等它，否则整张地图的航向会偏一个安装角。
    bool yawOffsetLatched() const;
    // 航向不可信（差分与里程计绝对差 >20° 已持续 ≥1s）：导航侧据此限速 0.5m/s。
    // 见 _yawSuspectSinceMs 处的说明。
    bool yawSuspect() const { return _yawSuspect; }
    double yawOffsetDeg() const;   // 当前实际生效的偏置（自动标定值 或 ini 值）
    qint64 lastRecvMs() const { return _rtkRecvMs; }
    quint32 frames() const { return _rtkFrames; }
    quint32 badJumps() const { return _jump.badJumps(); }

private:
    const TerminalConfig &_cfg;
    MapTransform &_map;
    RtkFusion &_fusion;
    MotionState &_st;
    CalibPanel *_panel = nullptr;
    RtkFrameReader _reader;   // 载荷 → AbsPoseCmd
    RtkJumpGate _jump;        // 单帧跳变/重启门控
    RtkAnchor _anchor;        // 静置窗口取中值 → 锚点（只产点，不改位姿）

    // ---- 观测状态 ----
    bool   _rtkSeen = false;
    // 原始大地坐标（串口通道挂进来，上报服务写进 DogState 的 x/y/z）
    bool   _rawGeoValid = false;
    double _rawLat = 0.0;
    double _rawLon = 0.0;
    double _rawAlt = 0.0;
    bool   _mapYawZeroValid = false;   // mapreset 标定的航向零位是否就绪
    double _mapYawZeroRad = 0.0;       // mapreset 时的差分 yaw（之后差分角度减它）
    bool   _rtkOriginValid = false;
    quint32 _rtkFrames = 0;
    double _rtkX = 0.0;
    double _rtkY = 0.0;
    double _rtkYaw = 0.0;
    qint64 _rtkRecvMs = 0;
    // ---- 静止期差分跳变拦截 ----
    // 狗没动时出现的帧间大位移＝解状态切换/多路径，收进来会把锚点整体平移。
    int    _staticRejectRun = 0;      // 静止期连续超限帧数
    qint64 _staticLogMs = 0;          // 该日志节流
    bool   _staticRebasePending = false;  // 判"接收机重解"：位姿需保持不动地重锚
    bool   _lastMoving = true;        // 最近一帧的"狗在动"判据结果（诊断用）
    std::function<bool()> _fixGate;       // 基准可用判据（未注入 = 可用）
    std::function<bool()> _dogCtrlGate;   // 控制权在狗端判据（未注入 = 否）
    bool   _remoteMode = false;       // 上一帧的"遥控模式"判定（边沿处打一条日志）
    qint64 _staticDropLogMs = 0;      // "非固定解丢帧"日志节流
    qint64 _rtkStartMs = 0;
    qint64 _rtkLastInterMs = 0;
    qint64 _rtkMaxGapMs = 0;
    qint64 _lastRtkPrintMs = 0;
    bool   _rtkStaleWarned = false;
    double _rtkBiasSumDeg = 0.0;
    int    _rtkBiasCount = 0;
    // 常值偏差的低通值：只反映"当前"偏差。累计均值（_rtkBiasSumDeg 那一路）
    // 会被历史稀释——重新标定后正常了也长期停在高位，所以告警看这一路。
    double _rtkBiasLpfDeg = 0.0;
    bool   _rtkBiasWarned = false;   // α 松动告警的迟滞标志（回落一半以上才允许再报）
    int    _navPoseSrc = 0;
    double _rtkYawMinDeg = 1e9;
    double _rtkYawMaxDeg = -1e9;

    // ---- Δψ 增量校核（差分航向增量 vs 里程计航向增量）----
    double _rtkPrevRtkYawRad = 0.0;
    double _rtkPrevMapYawRad = 0.0;
    qint64 _rtkPrevCheckMs = 0;
    qint64 _rtkDpsiWarnMs = 0;

    // ---- 航向不可信判据（绝对差持续超限）· 2026-12-21 现场 ----
    // Δψ 校核只看增量、且窗口在真转时跳过，管不到 17:49 那种"绝对航向脱开
    // 半个直角、狗自己边转边走"的场面。这里对绝对差单独计时：
    // |差分(扣零位) − 里程计地图 yaw| > 20° 持续 ≥1.5s → _yawSuspect，
    // 由导航侧把现实速度压到 0.5m/s（Navigator::setYawSuspect）。
    // 口径与 TRACK 日志那一列"差=…/Y°"完全相同（yawZeroed − mapYaw），
    // 告警里的角度可以直接和现场日志对号。判据挂在 1Hz 打印节流之后，
    // 实际按 ~1Hz 采样评估，1.5s 持久化 ≈ 连续 2 个样本。
    qint64 _yawSuspectSinceMs = 0;
    bool   _yawSuspect = false;
    qint64 _yawSuspectLogMs = 0;   // 置位时刻（留作现场回溯用）

    // ---- 航向偏置自动标定（启动一次：靠"狗朝东摆放"这一物理前提）----
    bool   _yawOffAutoLatched = false;
    bool   _yawOffFixedLogged = false;   // 固定偏置模式只打一次口径日志
    double _yawOffAutoRad = 0.0;      // 锁定的偏置（rad，加在差分原值上）
    double _yawOffSinSum = 0.0;
    double _yawOffCosSum = 0.0;
    double _yawOffSpreadDeg = 0.0;    // 窗口内相对圆周均值的最大偏离
    int    _yawOffCount = 0;
    qint64 _yawOffStartMs = 0;
    qint64 _yawOffLastLogMs = 0;
};

#endif  // RTK_POSE_TRACKER_H
