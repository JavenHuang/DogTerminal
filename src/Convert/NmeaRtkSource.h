#ifndef NMEA_RTK_SOURCE_H
#define NMEA_RTK_SOURCE_H

// ============================================================
// 串口 NMEA 差分源（[Rtk] Source=serial）
//
// 职责：从串口读 NMEA 行 → 校验 → 取 $KSXT 的经纬高/航向 → 用 [Rtk] CenterLat/
//      CenterLon/CenterAlt 做直角坐标换算（WorldCoordinateConverter 同款口径）
//      → 输出与 MQ 通道完全同口径的 AbsPoseCmd
//      （x 东、y 南、z 相对高差，yaw 度、0=正东、顺时针；y 轴极性见 [Rtk] NmeaYSign）。
//
// 为什么单独一层：RtkPoseTracker 及其下游（融合/地图/导航/上报）只认 AbsPoseCmd，
// 只要在它前面把"经纬度"变成"平面坐标"，下游一行都不用改，也不用重新验证导航。
//
// 不做的事：不解析 RTCM（字节原样转发用 writeBytes），不做融合，不建地图参考。
//
// 串口读法：非阻塞 fd + QSocketNotifier，跟事件循环同线程，不额外起线程；
//          读到的字节先进 _carry，按 '\n' 切行 —— 串口会粘包/拆包，绝不能把
//          一次 read 当成一帧。
// ============================================================

#include <QByteArray>
#include <QList>
#include <QObject>
#include <QString>
#include <functional>

#include "Protocol/DogProtocol.h"

class TerminalConfig;
class QSocketNotifier;
class QTimer;

class NmeaRtkSource : public QObject
{
public:
    explicit NmeaRtkSource(const TerminalConfig &cfg, QObject *parent = nullptr);
    ~NmeaRtkSource() override;

    // 打开串口并开始收；失败不退出程序，会按 ReopenMs 周期重试（串口可能后上电）
    bool start();
    void stop();

    // 当前串口/中心点的可读描述，启动日志用
    QString describe() const;

    // RTCM 下发（定位模块的 RTCM 输入口）：由 MainController 把 MQ(rtcm) 收到的
    // 字节流原样喂进来。不解码、不限速，调用方自己按波特率控制；写不进返回 false。
    bool writeBytes(const QByteArray &data);

    // 解析出一帧位姿（10Hz 量级），由 MainController 直接转给 RtkPoseTracker::onAbsPose
    std::function<void(const DogProtocol::AbsPoseCmd &)> onPose;
    // 串口层事件（打不开/断线重连/持续解析失败），只用于日志
    std::function<void(const QString &)> onError;

    // 最近一帧 KSXT 的原始大地坐标（未做任何换算）。返回 false 表示还没收到过帧。
    bool rawGeodetic(double *lat, double *lon, double *alt) const
    {
        if (!_hasKsxt)
            return false;
        *lat = _kLat;
        *lon = _kLon;
        *alt = _kAlt;
        return true;
    }

    // ---------- KSXT 解状态（差分是否成功） ----------
    // KSXT 第 11/12 位（0 基 10/11）：定位解状态、定向解状态。
    //   0=未定位/未定向  1=单点  2=RTK 浮点  3=RTK 固定  （-1=还没收到该字段）
    // 双天线定向（航向）与定位（位置）是两套解：现场日志里常见"定向已固定、
    // 定位仍是单点"（RTCM 没喂进来时位置只能单点，米级漂移），所以必须分开看，
    // 移动类任务只认定位状态。
    int posFixState() const { return _posFixState; }      // 定位解状态
    int headFixState() const { return _headFixState; }    // 定向解状态
    int posFixSats() const { return _posSats; }           // 定位天线参与解算星数
    qint64 fixStateMs() const { return _fixStateMs; }     // 解状态最后更新时间（本机 ms）

private:
    void onActivated();
    void readAvailable();
    void closePort();
    bool openPort();
    void scheduleReopen();
    void handleLine(const QByteArray &line);
    void parseGnsh(const QList<QByteArray> &f);
    void parseKsxt(const QList<QByteArray> &f);
    void emitPose();
    void logStats(qint64 now);
    // 原始帧日志（[Rtk] NmeaLog）：把"本机收帧时刻 / NMEA UTC / 帧间隔 dt / lag"
    // 拼成公共前缀，后面各自追加经纬高或 ENU、解状态等字段。
    QString framePrefix(const char *tag, qint64 localMs, double secOfDay, qint64 dtMs) const;

    const TerminalConfig &_cfg;
    int _fd = -1;
    QSocketNotifier *_notifier = nullptr;
    QTimer *_reopenTimer = nullptr;
    QByteArray _carry;               // 未成行的残留

    // 最近一句（时间用本机收到时刻，NMEA 里的 UTC 只用于排序，不参与时间同步）
    bool   _hasKsxt = false;
    double _kLat = 0.0, _kLon = 0.0, _kAlt = 0.0, _kYawDeg = 0.0;
    qint64 _kMs = 0;
    double _kSecOfDay = -1.0;        // KSXT 里的 UTC 秒（hhmmss.ss → 秒）
    qint64 _lastKFrameMs = 0;        // 上一帧 KSXT 的本机时刻，用来算 dt
    bool   _hasGnsh = false;
    double _gLat = 0.0, _gLon = 0.0, _gAlt = 0.0;
    qint64 _gMs = 0;
    double _gSecOfDay = -1.0;
    qint64 _lastGFrameMs = 0;
    QByteArray _gFix;                // GNSH 解状态字段（如 AAAAN）
    int    _gSats = 0;
    double _gHdop = -1.0;
    // 接收机时钟修正量：现场实测 KSXT/GNSH 的时间戳比本机 UTC 落后约 11h44m（
    // 接收机 RTC 未对时）。绝对延迟因此不可得，但"相对基线"的抖动仍然有效，
    // 首帧算出的 lag 就当基线，之后报 dlag=lag−基线。
    mutable double _clockBaseLagMs = 1e9;
    int    _yawInvalid = 0;          // KSXT 航向无效(0.00)累计帧数，用于日志与恢复提示
    // KSXT 解状态（-1 = 该帧没带这个字段，还没收到过）
    int    _posFixState = -1;        // 定位解状态：0 未定位 / 1 单点 / 2 浮点 / 3 固定
    int    _headFixState = -1;       // 定向解状态：同上
    int    _posSats = 0;             // 定位天线参与解算星数
    int    _headSats = 0;            // 定向天线参与解算星数
    qint64 _fixStateMs = 0;          // 解状态最后更新时刻（本机 ms）
    int    _fixChangeN = 0;          // 解状态变化计数（日志提示用）
    bool   _dirInit = false;         // 行进方向校核：上一秒位移基准
    int    _dirTick = 0;             // 行进方向校核：10 帧 = 1 s
    double _dirE = 0.0;              // 行进方向校核：基准点 e
    double _dirN = 0.0;              // 行进方向校核：基准点 n

    qint64 _lastPoseMs = 0;
    qint64 _lastStatMs = 0;
    qint64 _lastRawLogMs = 0;        // 原始整句回显：KSXT 上次打印时刻
    qint64 _lastRawGnshMs = 0;       // 原始整句回显：GNSH 上次打印时刻
    qint64 _lastReopenLogMs = 0;
    quint64 _lines = 0;
    quint64 _badChecksum = 0;
    // 接收机"命令前缀透传"句子的计数（现场 2026-12-18 查清）：
    // 接收机把输入口收到的 NMEA（源头混在 RTCM 里的 $GNRMC）加上 "command," 前缀
    // 原样吐到输出口，前缀插在 "$" 与句子名之间而校验和按原文算，必然校验失败。
    // 这是已知噪声，不是线路误码，所以单独计数、不混进 _badChecksum。
    quint64 _cmdEcho = 0;
    quint64 _badFields = 0;
    quint64 _poses = 0;
    quint64 _gnshOnly = 0;
    quint64 _firstLines = 0;         // 前几行原样打印，现场核对字段用
    double  _lastSepM = -1.0;        // KSXT 与 GNSH 的平面差（天线基线诊断）
};

#endif  // NMEA_RTK_SOURCE_H
