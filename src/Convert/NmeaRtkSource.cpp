// ============================================================
// 串口 NMEA 差分源 —— 实现
//
// 一句 KSXT 进来的一条路径：
//   串口字节 → 按 '\n' 切行（_carry 缓存半行）→ 验校验和 → 拆逗号
//   → 取 经度/纬度/高程/航向 → 直角坐标(相对 CenterLat/Lon/Alt，用工程共用的
//     WorldCoordinateConverter：x 东、y 南、z 天) → AbsPoseCmd
//   → onPose 回调 → RtkPoseTracker::onAbsPose（下游与 MQ 通道完全一致）
//
// 位置取 KSXT 而不是 GNSH：
//   KSXT 带姿态、带时间戳，是主解；GNSH 只用来做"两句是否同一根天线"的交叉检查
//   （实测两句平面差 3~3.8m 且随航向旋转，是双天线的典型特征）。
//
// RTCM 入向：接收机是"一条串口双向"的 —— NMEA 从这条口出来，RTCM 也从这条口进。
// 服务器侧 UIEDC 从 TCP 取 RTCM 后发到 MQ(rtcm)，终端收到原样 writeBytes 写回同一串口；
// 本类不关心 RTCM 帧结构，只当字节流搬运。
//
// 串口不是流式的：一次 read 可能是半行，也可能是两行粘在一起，
// 所以必须先缓存再按行切，任何"一次 read 当一帧"的写法都会偶发解析失败。
// ============================================================
#include "Convert/NmeaRtkSource.h"

#include <QDateTime>
#include <QDebug>
#include <QList>
#include <QSocketNotifier>
#include <QTimer>
#include <QtGlobal>
#include <cmath>

#include "Config/TerminalConfig.h"
#include "Convert/WorldCoordinateConverter.h"

#if defined(Q_OS_UNIX)
#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace
{

// ---------------- 大地坐标 ↔ 直角坐标（2026-12-08 改为用工程共用类） ----------------
// 不再自己写 ECEF/ENU 换算：直接使用 WorldCoordinateConverter（与服务端同一份
// 实现、同一套口径）。它的口径是：
//     x = Δ经度 × cos(中心纬度) × 每度米数   → 东正
//     y = -Δ纬度 × 每度米数                  → **南正**（与地图/服务端 y 轴一致）
//     z = Δ高程
// 注意 y 是"南正"而不是"北正"：本工程的地图坐标（MapTransform.toMap 的
// x 东 / y 南）与服务端都是这个口径，之前按北正写出去，等于把差分位置
// 在南北方向镜像了一次。
struct GeoPoint
{
    double longitude = 0.0;
    double latitude = 0.0;
    double height = 0.0;

    GeoPoint() = default;
    GeoPoint(double lon, double lat, double h)
        : longitude(lon), latitude(lat), height(h) {}
};

struct Vec3d
{
    Vec3d() : _x(0.0), _y(0.0), _z(0.0) {}
    Vec3d(double x, double y, double z) : _x(x), _y(y), _z(z) {}
    double x() const { return _x; }
    double y() const { return _y; }
    double z() const { return _z; }
    double _x, _y, _z;
};

using WorldConverter = WorldCoordinateConverter<Vec3d, GeoPoint>;

// 相对中心点换算到地图直角坐标：e 东正、ySouth 南正、u 天正
void toMapLocal(double latDeg, double lonDeg, double h,
                double lat0, double lon0, double h0,
                double *e, double *ySouth, double *u)
{
    const WorldConverter conv(GeoPoint(lon0, lat0, h0));
    const Vec3d v = conv.toV3d(GeoPoint(lonDeg, latDeg, h));
    *e = v.x();
    *ySouth = v.y();
    *u = v.z();
}

// ddmm.mmmm / dddmm.mmmm → 十进制度（度=整数部分，分=小数部分）
bool dmToDeg(const QByteArray &v, double *out)
{
    bool ok = false;
    const double raw = v.trimmed().toDouble(&ok);
    if (!ok || raw < 0.0)
        return false;
    const double degPart = std::floor(raw / 100.0);
    const double minutes = raw - degPart * 100.0;
    if (minutes >= 60.0)          // 分不能到 60，到了就是字段错位
        return false;
    *out = degPart + minutes / 60.0;
    return true;
}

double norm360(double d)
{
    d = std::fmod(d, 360.0);
    if (d < 0.0)
        d += 360.0;
    return d;
}

// 时间字段 → UTC 当日秒。现场两种格式都出现过：
//   hhmmss.ss           （GGA/GNSH 惯例，6 位整数）
//   yyyymmddhhmmss.ss   （KSXT/部分固件，14 位整数，2026-12-08 现场实测）
// 逐字符切片而不是 toDouble，14 位小数在 double 里会丢秒的小数位。
bool nmeaTimeToSec(const QByteArray &v, double *out)
{
    const QString s = QString::fromLatin1(v).trimmed();
    const int dot = s.indexOf('.');
    const QString ip = (dot >= 0) ? s.left(dot) : s;
    const double frac = (dot >= 0) ? (QStringLiteral("0") + s.mid(dot)).toDouble() : 0.0;
    if (ip.size() != 6 && ip.size() != 14)
        return false;
    bool ok1 = false, ok2 = false;
    int hh = 0, mm = 0, ssInt = 0;
    if (ip.size() == 14)
    {
        hh = ip.mid(8, 2).toInt(&ok1);
        mm = ip.mid(10, 2).toInt(&ok2);
        ssInt = ip.mid(12, 2).toInt();
    }
    else
    {
        hh = ip.mid(0, 2).toInt(&ok1);
        mm = ip.mid(2, 2).toInt(&ok2);
        ssInt = ip.mid(4, 2).toInt();
    }
    if (!ok1 || !ok2 || hh > 23 || mm > 59 || ssInt > 60)
        return false;
    *out = hh * 3600.0 + mm * 60.0 + ssInt + frac;
    return true;
}

// NMEA 校验：'$' 与 '*' 之间所有字符异或，取 '*' 后两位十六进制
bool checksumOk(const QByteArray &line, QByteArray *payload)
{
    const int star = line.lastIndexOf('*');
    if (star < 1 || star + 3 > line.size())
        return false;
    quint8 cs = 0;
    for (int i = 1; i < star; ++i)
        cs ^= static_cast<quint8>(line.at(i));
    bool ok = false;
    const int want = line.mid(star + 1, 2).toInt(&ok, 16);
    if (!ok)
        return false;
    if (payload)
        *payload = line.mid(1, star - 1);
    return cs == static_cast<quint8>(want);
}

#if defined(Q_OS_UNIX)
bool baudToSpeed(int baud, speed_t *sp)
{
    switch (baud)
    {
    case 4800:    *sp = B4800;    return true;
    case 9600:    *sp = B9600;    return true;
    case 19200:   *sp = B19200;   return true;
    case 38400:   *sp = B38400;   return true;
    case 57600:   *sp = B57600;   return true;
    case 115200:  *sp = B115200;  return true;
    case 230400:  *sp = B230400;  return true;
#ifdef B460800
    case 460800:  *sp = B460800;  return true;
#endif
#ifdef B921600
    case 921600:  *sp = B921600;  return true;
#endif
    default:      return false;
    }
}
#endif

}   // namespace

NmeaRtkSource::NmeaRtkSource(const TerminalConfig &cfg, QObject *parent)
    : QObject(parent), _cfg(cfg)
{
}

NmeaRtkSource::~NmeaRtkSource()
{
    stop();
}

QString NmeaRtkSource::describe() const
{
    return QStringLiteral("%1@%2 中心点(%3, %4, %5m) 航向零点=%6 Y轴=%7 帧日志=%8")
        .arg(_cfg.rtkSerialPort)
        .arg(_cfg.rtkSerialBaud)
        .arg(_cfg.rtkCenterLat, 0, 'f', 7)
        .arg(_cfg.rtkCenterLon, 0, 'f', 7)
        .arg(_cfg.rtkCenterAlt, 0, 'f', 2)
        .arg(_cfg.rtkNmeaHeadingNorth ? QStringLiteral("北0") : QStringLiteral("东0"))
        // 语义以代码为准：NmeaYSign<0 → y = -ySouth（北正）；>0 → y = ySouth（南正）
        .arg(_cfg.rtkNmeaYSign < 0 ? QStringLiteral("北正(-n)") : QStringLiteral("南正(+n)"))
        .arg(_cfg.rtkNmeaLog >= 3 ? QStringLiteral("原句(每帧)")
                                  : (_cfg.rtkNmeaLog >= 2 ? QStringLiteral("KSXT+GNSH")
                                                          : (_cfg.rtkNmeaLog >= 1 ? QStringLiteral("KSXT")
                                                                                  : QStringLiteral("关"))));
}

bool NmeaRtkSource::start()
{
    if (_fd >= 0)
        return true;
    if (openPort())
        return true;
    scheduleReopen();
    return false;
}

void NmeaRtkSource::stop()
{
    if (_reopenTimer)
        _reopenTimer->stop();
    closePort();
}

void NmeaRtkSource::scheduleReopen()
{
    if (!_reopenTimer)
    {
        _reopenTimer = new QTimer(this);
        _reopenTimer->setSingleShot(true);
        connect(_reopenTimer, &QTimer::timeout, this, [this]() { start(); });
    }
    if (!_reopenTimer->isActive())
        _reopenTimer->start(_cfg.rtkSerialReopenMs);
}

void NmeaRtkSource::closePort()
{
    if (_notifier)
    {
        _notifier->setEnabled(false);
        delete _notifier;
        _notifier = nullptr;
    }
#if defined(Q_OS_UNIX)
    if (_fd >= 0)
    {
        ::close(_fd);
        _fd = -1;
    }
#endif
    _carry.clear();
}

bool NmeaRtkSource::openPort()
{
#if !defined(Q_OS_UNIX)
    if (onError)
        onError(QStringLiteral("本平台没有串口实现（仅 Linux）：[Rtk] Source=serial 无法使用"));
    return false;
#else
    speed_t sp = B115200;
    if (!baudToSpeed(_cfg.rtkSerialBaud, &sp))
    {
        if (onError)
            onError(QStringLiteral("不支持的波特率 %1（可选 9600/19200/38400/57600/115200/230400/460800/921600）")
                        .arg(_cfg.rtkSerialBaud));
        return false;
    }

    const QByteArray path = _cfg.rtkSerialPort.toLocal8Bit();
    _fd = ::open(path.constData(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (_fd < 0)
    {
        if (onError)
            onError(QStringLiteral("打开串口 %1 失败：%2（%3ms 后重试）")
                        .arg(_cfg.rtkSerialPort)
                        .arg(QString::fromLocal8Bit(::strerror(errno)))
                        .arg(_cfg.rtkSerialReopenMs));
        return false;
    }

    struct termios tio;
    if (::tcgetattr(_fd, &tio) != 0)
    {
        if (onError)
            onError(QStringLiteral("串口 %1 不是终端设备（tcgetattr 失败）：%2")
                        .arg(_cfg.rtkSerialPort)
                        .arg(QString::fromLocal8Bit(::strerror(errno))));
        closePort();
        return false;
    }

    ::cfmakeraw(&tio);                     // 关回显/关行缓冲/关字符转换，NMEA 必须原样收
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CSIZE;
    switch (_cfg.rtkSerialDataBits)
    {
    case 5:  tio.c_cflag |= CS5; break;
    case 6:  tio.c_cflag |= CS6; break;
    case 7:  tio.c_cflag |= CS7; break;
    default: tio.c_cflag |= CS8; break;
    }
    if (_cfg.rtkSerialStopBits == 2)
        tio.c_cflag |= CSTOPB;
    else
        tio.c_cflag &= ~CSTOPB;
    if (_cfg.rtkSerialParity == 1)
    {
        tio.c_cflag |= (PARENB | PARODD);
        tio.c_iflag |= INPCK;
    }
    else if (_cfg.rtkSerialParity == 2)
    {
        tio.c_cflag |= PARENB;
        tio.c_cflag &= ~PARODD;
        tio.c_iflag |= INPCK;
    }
    else
    {
        tio.c_cflag &= ~(PARENB | PARODD);
    }
    tio.c_cc[VMIN] = 0;                    // 非阻塞：有就返回，没有就 EAGAIN
    tio.c_cc[VTIME] = 0;
    ::cfsetispeed(&tio, sp);
    ::cfsetospeed(&tio, sp);
    if (::tcsetattr(_fd, TCSANOW, &tio) != 0)
    {
        if (onError)
            onError(QStringLiteral("配置串口 %1 失败：%2")
                        .arg(_cfg.rtkSerialPort)
                        .arg(QString::fromLocal8Bit(::strerror(errno))));
        closePort();
        return false;
    }
    ::tcflush(_fd, TCIOFLUSH);

    _notifier = new QSocketNotifier(_fd, QSocketNotifier::Read, this);
    connect(_notifier, &QSocketNotifier::activated, this, [this](int) { onActivated(); });

    qInfo().noquote() << QStringLiteral("[Nmea] 串口已打开：%1").arg(describe());
    return true;
#endif
}

void NmeaRtkSource::onActivated()
{
    readAvailable();
}

void NmeaRtkSource::readAvailable()
{
#if defined(Q_OS_UNIX)
    if (_fd < 0)
        return;
    bool fatal = false;
    char buf[512];
    for (int i = 0; i < 16; ++i)          // 最多 8KB/次，别一直占着事件循环
    {
        const ssize_t n = ::read(_fd, buf, sizeof(buf));
        if (n > 0)
        {
            _carry.append(buf, static_cast<int>(n));
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            break;
        if (n == 0)
            break;
        // 真错误（拔线/设备消失）：关掉等重开，程序不退出
        if (onError)
            onError(QStringLiteral("串口 %1 读失败：%2，%3ms 后重连")
                        .arg(_cfg.rtkSerialPort)
                        .arg(QString::fromLocal8Bit(::strerror(errno)))
                        .arg(_cfg.rtkSerialReopenMs));
        fatal = true;
        break;
    }
    if (fatal)
    {
        closePort();
        scheduleReopen();
        return;
    }
#endif

    // 按行切：串口会粘包/拆包，半行留在 _carry 里等下一批字节
    int start = 0;
    while (true)
    {
        const int nl = _carry.indexOf('\n', start);
        if (nl < 0)
            break;
        QByteArray line = _carry.mid(start, nl - start);
        start = nl + 1;
        if (line.endsWith('\r'))
            line.chop(1);
        if (!line.isEmpty())
            handleLine(line);
    }
    if (start > 0)
        _carry.remove(0, start);
    // 一直攒不出换行 = 不是 NMEA（波特率错/线序错），丢掉重来，别把内存吃满
    if (_carry.size() > 8192)
        _carry.clear();
}

void NmeaRtkSource::handleLine(const QByteArray &line)
{
    ++_lines;
    if (!line.startsWith('$'))
        return;                            // 半行/噪声，直接丢

    // 【现场 2026-12-18】接收机把输入口收到的 NMEA（源头混在 RTCM 流里的 $GNRMC）
    // 加了一个 "command," 前缀，原样透传到输出口：$command,GNRMC,...
    // 前缀插在 "$" 和句子名之间，而校验和是按原文算的 —— 这类句子必然 100% 校验失败。
    // 实测 1Hz、每轮 300~380 条，如果继续计入 _badChecksum 会把真正的坏帧淹没，
    // 所以单独计数（日志里的"回显"列），并保留接收机改坏句子的证据。
    if (line.startsWith("$command,"))
    {
        if (_cmdEcho == 0)
            qInfo().noquote()
                << QStringLiteral("[Nmea] 接收机透传 $command 句子（已知噪声，单独计数不再计入校验错）：%1")
                       .arg(QString::fromLatin1(line.left(60).toPercentEncoding()));
        ++_cmdEcho;
        return;
    }

    QByteArray payload;
    if (!checksumOk(line, &payload))
    {
        ++_badChecksum;
        // 前 5 条坏帧留原文：现场 12-08 出现 2% 校验错（137/6656），且这批日志里
        // 同一个串口还在被写 RTCM，需要看清坏的是哪一类句子（KSXT/GSV/回显二进制）
        if (_badChecksum <= 5)
            qWarning().noquote()
                << QStringLiteral("[Nmea] 校验错 #%1（本帧丢弃，原文前 80 字节）：%2")
                       .arg(_badChecksum)
                       .arg(QString::fromLatin1(line.left(80).toPercentEncoding()));
        return;
    }
    if (_firstLines < 3)
    {
        ++_firstLines;
        qInfo().noquote() << QStringLiteral("[Nmea] 首帧原样: %1").arg(QString::fromLocal8Bit(line));
    }

    // 原始整句回显。
    //   NmeaLog=raw(3)：每帧原样输出（含校验和、含 GSV/GGA 等全部句子），
    //     不节流、不做任何字段加工 —— 给人自己看或自己拿脚本解析。
    //   其它取值：按 RawLogSec（默认 10s）只回显 KSXT/GNSH，方便对照字段位置。
    const QList<QByteArray> f = payload.split(',');
    if (f.isEmpty())
        return;
    if (_cfg.rtkNmeaLog >= 3)
    {
        qInfo().noquote() << QStringLiteral("[NmeaRaw] %1").arg(QString::fromLocal8Bit(line));
    }
    else if (_cfg.rtkRawLogSec > 0 && _firstLines >= 3)
    {
        qint64 *lastMs = nullptr;
        if (f.at(0).endsWith("KSXT"))
            lastMs = &_lastRawLogMs;
        else if (f.at(0).endsWith("GNSH") || f.at(0).endsWith("GNS"))
            lastMs = &_lastRawGnshMs;
        if (lastMs)
        {
            const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
            if (*lastMs == 0 || (nowMs - *lastMs) >= qint64(_cfg.rtkRawLogSec) * 1000)
            {
                *lastMs = nowMs;
                qInfo().noquote() << QStringLiteral("[NmeaRaw] %1")
                                         .arg(QString::fromLocal8Bit(line));
            }
        }
    }
    if (f.at(0).endsWith("KSXT"))
        parseKsxt(f);
    else if (f.at(0).endsWith("GNSH") || f.at(0).endsWith("GNS"))
        parseGnsh(f);
}

void NmeaRtkSource::parseGnsh(const QList<QByteArray> &f)
{
    // $--GNSH,时间,纬度ddmm.mmmm,N,经度dddmm.mmmm,E,解状态,卫星数,HDOP,高程,高程异常,...
    if (f.size() < 10)
    {
        ++_badFields;
        return;
    }
    double lat = 0.0, lon = 0.0, alt = 0.0;
    if (!dmToDeg(f.at(2), &lat) || !dmToDeg(f.at(4), &lon))
    {
        ++_badFields;
        return;
    }
    if (f.at(3).startsWith('S'))
        lat = -lat;
    if (f.at(5).startsWith('W'))
        lon = -lon;
    bool ok = false;
    alt = f.at(9).toDouble(&ok);
    if (!ok)
    {
        ++_badFields;
        return;
    }
    _gLat = lat;
    _gLon = lon;
    _gAlt = alt;
    _gMs = QDateTime::currentMSecsSinceEpoch();
    _hasGnsh = true;
    ++_gnshOnly;

    // 解状态/卫星数/HDOP：精度诊断用（字段固定，短句不会越界，f.size()>=10 已判过）
    _gFix = f.at(6).trimmed();
    _gSats = f.at(7).trimmed().toInt();
    _gHdop = f.at(8).trimmed().toDouble();

    double sec = -1.0;
    nmeaTimeToSec(f.at(1), &sec);
    _gSecOfDay = sec;

    // == 2（ksxt/all 之外）：raw 模式只要原句，不再叠加字段视图
    if (_cfg.rtkNmeaLog == 2)
    {
        const qint64 dtMs = (_lastGFrameMs > 0) ? (_gMs - _lastGFrameMs) : -1;
        _lastGFrameMs = _gMs;
        qInfo().noquote()
            << QStringLiteral("[NmeaF] %1 lat=%2 lon=%3 alt=%4 fix=%5 sats=%6 hdop=%7")
                   .arg(framePrefix("GNSH", _gMs, sec, dtMs))
                   .arg(lat, 0, 'f', 7).arg(lon, 0, 'f', 7).arg(alt, 0, 'f', 3)
                   .arg(QString::fromLatin1(_gFix))
                   .arg(_gSats)
                   .arg(_gHdop >= 0.0 ? QString::number(_gHdop, 'f', 2) : QStringLiteral("--"));
    }
}

void NmeaRtkSource::parseKsxt(const QList<QByteArray> &f)
{
    // $KSXT,时间,经度(度),纬度(度),高程,航向,俯仰,横滚,...
    // 位置/航向只认 KSXT；第 6/7 位在不同固件里含义不一致，不拿来当姿态用。
    if (f.size() < 6)
    {
        ++_badFields;
        return;
    }
    bool okLon = false, okLat = false, okAlt = false, okYaw = false;
    const double lon = f.at(2).toDouble(&okLon);
    const double lat = f.at(3).toDouble(&okLat);
    const double alt = f.at(4).toDouble(&okAlt);
    double yaw = f.at(5).toDouble(&okYaw);
    if (!okLon || !okLat || !okAlt || !okYaw
        || std::fabs(lat) > 90.0 || std::fabs(lon) > 180.0)
    {
        ++_badFields;
        return;
    }

    // 【双天线失锁，固件给 0.00】直接采用会把地图航向从 X° 拽到 90-70=20°：
    // 12-08 17:41:12~13 现场就是这样把航向从 261° 拽到 20°（差 115°），
    // 随后还触发了一次 1m 锚定。这里按"沿用上一帧"处理，并计数告警。
    // 判据带 15° 余量：只有上一帧明显不是正北时，0.00 才被当无效值，
    // 避免狗真的朝正北时被误杀。
    if ((std::fabs(yaw) < 1e-6) && _hasKsxt && (std::fabs(_kYawDeg) > 15.0))
    {
        ++_yawInvalid;
        if ((_yawInvalid == 1) || ((_yawInvalid % 20) == 0))
            qWarning().noquote()
                << QStringLiteral("[Nmea] 差分航向无效（KSXT 第 6 位给 0.00）第 %1 帧，沿用上一帧 %2°")
                       .arg(_yawInvalid)
                       .arg(_kYawDeg, 0, 'f', 1);
        yaw = _kYawDeg;
    }
    else if (std::fabs(yaw) >= 1e-6)
    {
        if (_yawInvalid > 0)
            qInfo().noquote()
                << QStringLiteral("[Nmea] 差分航向恢复（无效帧累计 %1 帧）").arg(_yawInvalid);
        _yawInvalid = 0;
    }

    _kLat = lat;
    _kLon = lon;
    _kAlt = alt;
    _kYawDeg = yaw;
    _kMs = QDateTime::currentMSecsSinceEpoch();
    double sec = -1.0;
    nmeaTimeToSec(f.at(1), &sec);
    _kSecOfDay = sec;
    _hasKsxt = true;
    _lastPoseMs = _kMs;

    // ---------- KSXT 解状态（差分是否成功） ----------
    // 字段布局（0 基，与 KSXT 常见定义一致）：
    //   f[5]=方位角  f[6]=俯仰  f[7]=速度角  f[8]=速度(km/h)  f[9]=横滚
    //   f[10]=定位解状态  f[11]=定向解状态  f[12]=定向星数  f[13]=定位星数
    // 只在数值落在 0~3 时采用，避免不同固件字段错位时把噪声当状态。
    if (f.size() >= 14)
    {
        bool okPos = false, okHead = false;
        const int pos = f.at(10).trimmed().toInt(&okPos);
        const int head = f.at(11).trimmed().toInt(&okHead);
        const int oldPos = _posFixState;
        if (okPos && pos >= 0 && pos <= 3)
        {
            _posFixState = pos;
            _fixStateMs = _kMs;
        }
        if (okHead && head >= 0 && head <= 3)
            _headFixState = head;
        _headSats = f.at(12).trimmed().toInt();
        _posSats = f.at(13).trimmed().toInt();

        // 状态变化只打一条：现场最关心的是"RTCM 到了没（1→2/3）""双天线锁了没"。
        if (_posFixState != oldPos)
        {
            ++_fixChangeN;
            if (_posFixState >= 2)
                qInfo().noquote() << QStringLiteral(
                    "[Nmea] 定位解进入 RTK %1：状态=%2 星数=%3")
                    .arg(_posFixState == 3 ? QStringLiteral("固定")
                                           : QStringLiteral("浮点"))
                    .arg(_posFixState).arg(_posSats);
            else
                qWarning().noquote() << QStringLiteral(
                    "[Nmea] 定位解降级：状态=%1（0 未定位 / 1 单点，移动类任务会被拒绝）")
                    .arg(_posFixState);
        }
    }

    emitPose();
}

// 原始帧日志的公共前缀：本机收帧墙钟（UTC）、NMEA 里的 UTC、lag、帧间隔。
// lag = 本机 UTC 时刻 − NMEA UTC 时间，等于"卫星解算→串口→本进程"这条链的总延迟；
// 需要系统时钟已对时（NTP），否则 lag 只是一个固定偏置。
QString NmeaRtkSource::framePrefix(const char *tag, qint64 localMs, double secOfDay, qint64 dtMs) const
{
    const QDateTime utc = QDateTime::fromMSecsSinceEpoch(localMs, Qt::UTC);
    double lagMs = -1.0;
    const bool hasSec = (secOfDay >= 0.0);
    if (hasSec)
    {
        const QTime t = utc.time();
        const double nowSec = t.hour() * 3600.0 + t.minute() * 60.0 + t.second()
                              + t.msec() / 1000.0;
        double diff = nowSec - secOfDay;
        if (diff > 43200.0)  diff -= 86400.0;   // 跨零点
        if (diff < -43200.0) diff += 86400.0;
        lagMs = diff * 1000.0;
        // 首帧记基线：接收机时钟若没跟 UTC 对时，lag 里混着一个恒定偏置，
        // 只有减掉基线后的 dlag 才是"解算→串口→本进程"的真实抖动。
        if (_clockBaseLagMs > 1e8)
            _clockBaseLagMs = lagMs;
    }
    const bool hasDlag = hasSec && _clockBaseLagMs < 1e8;
    return QStringLiteral("%1 wall=%2 utc=%3 lag=%4 dlag=%5 dt=%6")
        .arg(QString::fromLatin1(tag))
        .arg(utc.toString(QStringLiteral("HH:mm:ss.zzz")))
        .arg(hasSec ? QString::number(secOfDay, 'f', 2) : QStringLiteral("--"))
        .arg(hasSec ? QString::number(lagMs, 'f', 0) : QStringLiteral("--"))
        .arg(hasDlag ? QString::number(lagMs - _clockBaseLagMs, 'f', 0) : QStringLiteral("--"))
        .arg(dtMs >= 0 ? QString::number(dtMs) : QStringLiteral("--"));
}

void NmeaRtkSource::emitPose()
{
    // 位置：用工程共用的 WorldCoordinateConverter（口径 x 东正、y 南正、z 天正）
    double e = 0.0, ySouth = 0.0, u = 0.0;
    toMapLocal(_kLat, _kLon, _kAlt,
               _cfg.rtkCenterLat, _cfg.rtkCenterLon, _cfg.rtkCenterAlt,
               &e, &ySouth, &u);

    // 航向：接收机惯例 0=正北顺时针；地图/服务端惯例 0=正东顺时针（南=90、西=180、北=270）。
    // 换算必须是 (270 + heading)，即"北(0) → 270、东(90) → 0。
    // 2026-12-08 18:00 现场定案：原来写的 90-heading 是镜像（把北映射成南、把
    // 右转算成左转），N/S 直线段的误差恰好对称看不出来，一转向就露馅。
    double yawDeg = _kYawDeg;
    if (_cfg.rtkNmeaHeadingNorth)
        yawDeg = 270.0 + yawDeg;
    yawDeg = norm360(yawDeg + _cfg.rtkNmeaHeadingOffsetDeg);

    DogProtocol::AbsPoseCmd cmd;
    cmd.diffId = _cfg.rtkDiffId;
    cmd.x = e;
    // y 轴极性：换算类给的就是"南正"（x 东、y 南），与地图/服务端一致，默认直接用。
    // 需要临时改成北正（历史口径）时把 [Rtk] NmeaYSign 写成 -1，代码不动。
    cmd.y = (_cfg.rtkNmeaYSign < 0) ? -ySouth : ySouth;
    cmd.z = u;         // 相对中心点的高差
    cmd.yawDeg = yawDeg;

    ++_poses;
    if (onPose)
        onPose(cmd);

    // 原始帧日志（[Rtk] NmeaLog=1/2）：一行一帧，可直接导进 Excel 算频率/精度/延迟
    // raw(3) 模式不打这里：那种模式只要未加工的原句。
    if (_cfg.rtkNmeaLog >= 1 && _cfg.rtkNmeaLog <= 2)
    {
        const qint64 dtMs = (_lastKFrameMs > 0) ? (_kMs - _lastKFrameMs) : -1;
        _lastKFrameMs = _kMs;
        qInfo().noquote()
            << QStringLiteral("[NmeaF] %1 lat=%2 lon=%3 alt=%4 e=%5 y=%6 u=%7 "
                              "yawRaw=%8 yawMap=%9 fix=%10 sats=%11 hdop=%12 sep=%13 "
                              "posFix=%14 headFix=%15")
                   .arg(framePrefix("KSXT", _kMs, _kSecOfDay, dtMs))
                   .arg(_kLat, 0, 'f', 7).arg(_kLon, 0, 'f', 7).arg(_kAlt, 0, 'f', 3)
                   .arg(e, 0, 'f', 3).arg(ySouth, 0, 'f', 3).arg(u, 0, 'f', 3)
                   .arg(_kYawDeg, 0, 'f', 2).arg(yawDeg, 0, 'f', 2)
                   .arg(_gFix.isEmpty() ? QStringLiteral("--") : QString::fromLatin1(_gFix))
                   .arg(_gSats)
                   .arg(_gHdop >= 0.0 ? QString::number(_gHdop, 'f', 2) : QStringLiteral("--"))
                   .arg(_lastSepM >= 0.0 ? QString::number(_lastSepM, 'f', 2) : QStringLiteral("--"))
                   // 0 未定位 / 1 单点 / 2 RTK 浮点 / 3 RTK 固定（-1 表示这帧没带）
                   .arg(_posFixState).arg(_headFixState);
    }

    logStats(_kMs);

    // 【行进方向校核】每 1 s 一次、只在真的移动时打一行：
    // 把 1 s 位移方向换算成地图 yaw（0=东顺时针），和同一个 yawMap 比。
    // 直线摇控前进/后退时，这个"差"应当稳定在 0° 附近（±15° 内）；
    // 如果稳在 ±150~180°，就是天线基线朝向与狗头方向反了，改 NmeaHeadingOffsetDeg。
    // 有这个就能在不下车的情况下判断航向偏置配对没配对，不必再靠离线复算日志。
    if (!_dirInit)
    {
        _dirInit = true;
        _dirE = e;
        _dirN = ySouth;          // 存的是 y（南正），名字沿用 _dirN
        _dirTick = 0;
    }
    else if (++_dirTick >= 10)
    {
        _dirTick = 0;
        const double de = e - _dirE;
        const double dy = ySouth - _dirN;
        _dirE = e;
        _dirN = ySouth;
        const double len = std::sqrt(de * de + dy * dy);
        if (len > 0.25)
        {
            const double kDegPerRad = 180.0 / 3.14159265358979323846;
            // 位移已经在"x 东、y 南"的地图口径里，直接 atan2(dy, dx) 就是地图角
            // （0=正东、顺时针；南=+90、北=270），不用再绕北向做一次换算。
            const double dirMap = norm360(std::atan2(dy, de) * kDegPerRad);
            double diff = yawDeg - dirMap;
            while (diff > 180.0) diff -= 360.0;
            while (diff < -180.0) diff += 360.0;
            qInfo().noquote()
                << QStringLiteral("[Nmea] 行进校核 方向=%1° yawMap=%2° 差=%3° 步长=%4m fix=%5")
                       .arg(dirMap, 0, 'f', 1).arg(yawDeg, 0, 'f', 1).arg(diff, 0, 'f', 1)
                       .arg(len, 0, 'f', 2)
                       .arg(_gFix.isEmpty() ? QStringLiteral("--") : QString::fromLatin1(_gFix));
        }
    }
}

void NmeaRtkSource::logStats(qint64 now)
{
    if (_lastStatMs != 0 && (now - _lastStatMs) < 5000)
        return;
    _lastStatMs = now;

    // 两句差多少：正常情况下天线基线是个固定值且随航向转；如果两个值都在变、
    // 长度也不稳，说明有一句不是同一台设备的解，位置不能混用。
    double sep = -1.0;
    if (_hasKsxt && _hasGnsh && qAbs(now - _gMs) < 500)
    {
        double e1 = 0.0, y1 = 0.0, u1 = 0.0, e2 = 0.0, y2 = 0.0, u2 = 0.0;
        toMapLocal(_kLat, _kLon, _kAlt,
                   _cfg.rtkCenterLat, _cfg.rtkCenterLon, _cfg.rtkCenterAlt, &e1, &y1, &u1);
        toMapLocal(_gLat, _gLon, _gAlt,
                   _cfg.rtkCenterLat, _cfg.rtkCenterLon, _cfg.rtkCenterAlt, &e2, &y2, &u2);
        sep = std::sqrt((e1 - e2) * (e1 - e2) + (y1 - y2) * (y1 - y2));
        _lastSepM = sep;
    }

    if (!_hasKsxt)
    {
        qWarning().noquote()
            << QStringLiteral("[Nmea] 收到 %1 行但还没有 KSXT 姿态句：位置没有航向可用，"
                              "%2 句只作校验。请确认接收机已开启 KSXT 输出")
                   .arg(_lines).arg(_gnshOnly);
        return;
    }

    qInfo().noquote()
        << QStringLiteral("[Nmea] %1 行/%2 校验错/%3 回显/%4 字段错/%5 帧  sep=%6m")
               .arg(_lines)
               .arg(_badChecksum)
               .arg(_cmdEcho)
               .arg(_badFields)
               .arg(_poses)
               .arg(sep >= 0.0 ? QString::number(sep, 'f', 2) : QStringLiteral("--"));
}

bool NmeaRtkSource::writeBytes(const QByteArray &data)
{
#if !defined(Q_OS_UNIX)
    Q_UNUSED(data);
    return false;
#else
    if (_fd < 0 || data.isEmpty())
        return false;
    int off = 0;
    while (off < data.size())
    {
        const ssize_t n = ::write(_fd, data.constData() + off, static_cast<size_t>(data.size() - off));
        if (n > 0)
        {
            off += static_cast<int>(n);
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            return false;      // 发送缓冲满：交给调用方重排，绝不在这里阻塞读线程
        return false;
    }
    return true;
#endif
}
