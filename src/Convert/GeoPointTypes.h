#ifndef GEO_POINT_TYPES_H
#define GEO_POINT_TYPES_H

#include <cmath>

#include "Convert/WorldCoordinateConverter.h"

// ============================================================
// 经纬度 ↔ 地图米制 的唯一换算入口（2026-12-09 坐标系定案）
//
// 全终端对外只用经纬度：
//   上行（DogState）：x=经度、y=纬度、z=0（单位 度）
//   下行（MOVE_CMD / MOVE_PATH_CMD）：x=经度、y=纬度（单位 度）
// 内部仍用米制做控制（速度 m/s、半径 m、加速度 m/s²，用"度"没法算），
// 而这里的米制不是另一套坐标，就是经纬度的一次线性投影：
//   原点 = [Rtk] CenterLat / CenterLon / CenterAlt
//   x 东正、y 南正、z 天正，每度米数与 WorldCoordinateConverter 完全同一份实现
//   （纬度恒定 111194.9m、经度按中心纬度 cos 缩短）
// 因此"经纬度 → 地图米"只有这一次换算，后面 MapTransform 的 refYaw/镜像
// 只是把米制从"绝对东/南"转到狗 odom 局部系，不再引入第二套绝对坐标。
//
// 注意 NmeaRtkSource.cpp 内的 GeoPoint/Vec3d 是同一口径的私有版本，
// 改动本文件时两边必须一致（同模板、同原点、同字段序）。
// ============================================================
struct GeoPoint
{
    double longitude = 0.0;
    double latitude = 0.0;
    double height = 0.0;

    GeoPoint() = default;
    GeoPoint(double lon, double lat, double h)
        : longitude(lon), latitude(lat), height(h) {}
};

struct GeoVec3
{
    GeoVec3() : _x(0.0), _y(0.0), _z(0.0) {}
    GeoVec3(double x, double y, double z) : _x(x), _y(y), _z(z) {}
    double x() const { return _x; }
    double y() const { return _y; }
    double z() const { return _z; }
    double _x, _y, _z;
};

using GeoWorldConverter = WorldCoordinateConverter<GeoVec3, GeoPoint>;

// 经纬高 → 地图米制（e 东正 / ySouth 南正 / u 天正）
inline void geoToMapMeters(double lonDeg, double latDeg, double h,
                           double lon0, double lat0, double h0,
                           double *e, double *ySouth, double *u)
{
    const GeoWorldConverter conv(GeoPoint(lon0, lat0, h0));
    const GeoVec3 v = conv.toV3d(GeoPoint(lonDeg, latDeg, h));
    if (e) *e = v.x();
    if (ySouth) *ySouth = v.y();
    if (u) *u = v.z();
}

// 地图米制 → 经纬高（geoToMapMeters 的严格逆运算）
inline void mapMetersToGeo(double e, double ySouth, double u,
                           double lon0, double lat0, double h0,
                           double *lonDeg, double *latDeg, double *h)
{
    const GeoWorldConverter conv(GeoPoint(lon0, lat0, h0));
    const GeoPoint p = conv.toWorld(GeoVec3(e, ySouth, u));
    if (lonDeg) *lonDeg = p.longitude;
    if (latDeg) *latDeg = p.latitude;
    if (h) *h = p.height;
}

// 经纬度合法性：度值本身有界，且不能是"米制数值误当经纬度"（±90/±180 之外的
// 一定是米，而 ±7、±12 这种地图米制数值落在合法区间内，靠这一条分不出来 ——
// 那种情况由口径开关 Map/ServerCoord 决定，不在这里猜）。
inline bool geoDegValid(double lonDeg, double latDeg)
{
    return std::isfinite(lonDeg) && std::isfinite(latDeg)
           && lonDeg >= -180.0 && lonDeg <= 180.0
           && latDeg >= -90.0 && latDeg <= 90.0;
}

#endif  // GEO_POINT_TYPES_H
