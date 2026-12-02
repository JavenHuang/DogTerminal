#include "MapTransform.h"

#include <cmath>

namespace
{

const double kPi = 3.14159265358979323846;
const double kRadToDeg = 180.0 / kPi;

double radStd(double rad)
{
    while (rad > kPi)
        rad -= 2.0 * kPi;
    while (rad <= -kPi)
        rad += 2.0 * kPi;
    return rad;
}

}  // namespace

MapTransform::MapTransform()
    : _hasRef(false)
    , _refX(0.0)
    , _refY(0.0)
    , _refYaw(0.0)
    , _scale(1.0)
{
}

void MapTransform::resetReference(double localX, double localY, double localYaw)
{
    _refX = localX;
    _refY = localY;
    _refYaw = radStd(localYaw);
    _scale = 1.0;
    _hasRef = true;
}

bool MapTransform::calibrateLine(double localX, double localY,
                                 double targetMapX, double targetMapY,
                                 QString *message)
{
    return calibrateLineEx(localX, localY, targetMapX, targetMapY, true, nullptr, message);
}

bool MapTransform::calibrateLineEx(double localX, double localY,
                                   double targetMapX, double targetMapY,
                                   bool apply, CalibGrade *grade, QString *message)
{
    if (!_hasRef)
    {
        if (grade)
            *grade = CalibRejected;
        if (message)
            *message = QStringLiteral("尚未建立参考，无法直线标定");
        return false;
    }
    return calibrateLineVD(localX - _refX, localY - _refY,
                           targetMapX, targetMapY, apply, grade, message);
}

// 位移矢量版本：lineLen 与方位全部由外部给的干净位移决定，
// 不再依赖 (当前局部点 - 参考点)——后者会被狗端里程计跳变污染。
bool MapTransform::calibrateLineVD(double vLocalX, double vLocalY,
                                   double targetMapX, double targetMapY,
                                   bool apply, CalibGrade *grade, QString *message)
{
    if (grade)
        *grade = CalibRejected;

    if (!_hasRef)
    {
        if (message)
            *message = QStringLiteral("尚未建立参考，无法直线标定");
        return false;
    }

    const double dx = vLocalX;
    const double dy = vLocalY;
    const double lineLen = std::sqrt(dx * dx + dy * dy);
    if (lineLen < _params.minLineDist)
    {
        if (message)
            *message = QStringLiteral("局部位移仅 %1m，小于门限 %2m")
                           .arg(lineLen, 0, 'f', 2)
                           .arg(_params.minLineDist, 0, 'f', 2);
        return false;
    }

    const double dMx = targetMapX - _params.originX;
    const double dMy = targetMapY - _params.originY;
    const double mapLen = std::sqrt(dMx * dMx + dMy * dMy);
    if (mapLen < 1e-6)
    {
        if (message)
            *message = QStringLiteral("终点与地图原点重合，无法拟合尺度");
        return false;
    }

    const double k = mapLen / lineLen;
    if (k < _params.scaleMin || k > _params.scaleMax)
    {
        if (message)
            *message = QStringLiteral("尺度 %1 超出允许范围 [%2, %3]")
                           .arg(k, 0, 'f', 3)
                           .arg(_params.scaleMin, 0, 'f', 2)
                           .arg(_params.scaleMax, 0, 'f', 2);
        return false;
    }

    // 局部位移方向 -> 以当前参考朝向推算的地图角（0=东，顺时针为正）
    // odom 系与 IMU 系同轴（真狗数据验证：前进时机体位移方位角=IMU yaw），无 90° 偏置
    const double thetaL = std::atan2(dy, dx);
    const double predHeading = radStd(thetaL + _refYaw);
    // 目标位移方向：地图角 = atan2(南分量, 东分量)
    // （地图 y 轴与 yaw 同向：南=+y、+90°，所以 y 直接取正）
    const double desHeading = std::atan2(dMy, dMx);
    const double phi = radStd(desHeading - predHeading);

    const double absPhi = std::fabs(phi);
    if (absPhi > _params.coarseHeadingErrRad)
    {
        if (message)
            *message = QStringLiteral("残余朝向误差 %1° 超出上限 ±%2°（确认是从参考点直线走出的）")
                           .arg(phi * kRadToDeg, 0, 'f', 2)
                           .arg(_params.coarseHeadingErrRad * kRadToDeg, 0, 'f', 1);
        return false;
    }

    // 分档：残余角在精确档内→采信尺度；否则按粗标定处理，只修参考朝向
    const bool precise = (absPhi <= _params.maxHeadingErrRad);
    if (grade)
        *grade = precise ? CalibExact : CalibCoarse;

    if (apply)
    {
        _refYaw = radStd(_refYaw + phi);
        _scale = precise ? k : 1.0;
    }

    if (message)
    {
        QString head;
        if (!apply)
            head = precise ? QStringLiteral("预检通过(精确档)：") : QStringLiteral("预检通过(粗标定档)：");
        else
            head = precise ? QStringLiteral("精确标定完成：") : QStringLiteral("粗标定完成：");
        *message = head
                   + QStringLiteral("位移 %1m，尺度 %2，残余朝向 %3°")
                         .arg(lineLen, 0, 'f', 2)
                         .arg(precise ? k : 1.0, 0, 'f', 3)
                         .arg(phi * kRadToDeg, 0, 'f', 2);
    }
    return true;
}

void MapTransform::toMap(double localX, double localY, double localYaw,
                         double *mapX, double *mapY, double *mapYaw) const
{
    if (!isActive())
    {
        if (mapX) *mapX = localX;
        if (mapY) *mapY = localY;
        if (mapYaw) *mapYaw = localYaw;
        return;
    }

    const double dx = localX - _refX;
    const double dy = localY - _refY;
    const double r = std::sqrt(dx * dx + dy * dy) * _scale;
    const double thetaL = std::atan2(dy, dx);
    // 地图角：0=东，顺时针为正。局部系是地图系绕原点旋转 -refYaw，所以
    //   heading = thetaL + refYaw（纯旋转，不要再取反）
    const double heading = radStd(thetaL + _refYaw);

    // 【位置轴 y 与差分同向：x 东、y 南】
    // 差分 yaw 口径（用户口径，2026-11-30 日志二次核实）：0=东、顺时针为正、
    // 南=+90、北=-90。yaw 顺时针意味着 heading=+90° 时位移落在 y 增大方向
    //（向南），所以 sin 项取正，与 yaw 口径同向。
    //
    // 2026-11-30 17:26–17:30 日志的判决性证据（原来写成 -sin + 取反 yaw，就是
    // "路线走反"的直接原因）：
    //   · 17:28 任务：服务端 y 从 -11.33 走到 -2.15（Δ+9.18），
    //     狗实际 y 从 -11.33 走到 -13.35（Δ-2.02）—— 走的正好是反方向；
    //   · 17:26:59–17:27:03 稳态直线段（turnJoy=0、vx 0.6、差分 yaw 稳定 100°）：
    //     差分位移 Δ=(-0.75,+3.31)，方位角 atan2(+3.31,-0.75)=102.7°，
    //     与差分 yaw 100° 只差 2.7° —— y 轴与 yaw 同向（南=+ y），
    //     而旧代码按"y 朝北 + yaw 取反"算出 257°，差了 180°；
    //   · 后果：目标方位被镜像 180°，PP 把狗往反方向拧，而航向反馈
    //     localYaw=refYaw-mapYaw 又是镜像的 → 误差越拧越大 → 满舵打圈。
    if (mapX) *mapX = _params.originX + r * std::cos(heading);
    if (mapY) *mapY = _params.originY + r * std::sin(heading);
    if (mapYaw) *mapYaw = localYawToMapYaw(localYaw);
}

void MapTransform::toLocal(double mapX, double mapY, double mapYaw,
                           double *localX, double *localY, double *localYaw) const
{
    if (!isActive())
    {
        if (localX) *localX = mapX;
        if (localY) *localY = mapY;
        if (localYaw) *localYaw = mapYaw;
        return;
    }

    // 与 toMap 互逆：位置轴 x 东、y 南，heading 是罗盘角（顺时针、90°=南），
    // 两者同向，直接 atan2(+dy, dx)：
    //   toMap:   dx =  r*cos(h),  dy =  r*sin(h)
    //   toLocal: h  = atan2(+dy, dx)
    const double dxm = mapX - _params.originX;
    const double dym = mapY - _params.originY;
    const double rMap = std::sqrt(dxm * dxm + dym * dym);
    // 地图角（0=东，顺时针为正）
    const double heading = std::atan2(dym, dxm);
    // 局部系内方向（逆时针为正）；纯旋转：theta = heading - refYaw
    const double thetaL = radStd(heading - _refYaw);
    const double r = (_scale > 1e-9) ? (rMap / _scale) : rMap;

    if (localX) *localX = _refX + r * std::cos(thetaL);
    if (localY) *localY = _refY + r * std::sin(thetaL);
    if (localYaw) *localYaw = mapYawToLocalYaw(mapYaw);
}

double MapTransform::localYawToMapYaw(double localYaw) const
{
    return radStd(localYaw + _refYaw);
}

double MapTransform::mapYawToLocalYaw(double mapYaw) const
{
    return radStd(mapYaw - _refYaw);
}

QString MapTransform::describe() const
{
    if (!_hasRef)
        return QStringLiteral("未建立参考");
    return QStringLiteral("参考局部(%1, %2) 原点(%3, %4) refYaw=%5° scale=%6")
        .arg(_refX, 0, 'f', 2)
        .arg(_refY, 0, 'f', 2)
        .arg(_params.originX, 0, 'f', 2)
        .arg(_params.originY, 0, 'f', 2)
        .arg(_refYaw * kRadToDeg, 0, 'f', 2)
        .arg(_scale, 0, 'f', 3);
}
