#ifndef WORLDCOORDINATECONVERTER_H
#define WORLDCOORDINATECONVERTER_H

#include <cmath>

template <typename Vector3DT, typename  WorldCdnT>
class WorldCoordinateConverter
{
public:
    using WorldCdn = WorldCdnT;
    using Vector3D = Vector3DT;

    // 构造一个坐标转化器，使用指定的世界坐标作为原点
    explicit WorldCoordinateConverter(const WorldCdn& origin = {std::nan(""), std::nan(""), std::nan("")})
        : _origin{origin}, _mPerDegLongitude{makeMPerDegLongitude(origin.latitude)}
    {}

    bool isValid() const
    {
        return !std::isnan(_origin.longitude);
    }

    // 将世界坐标转化为直角坐标
    Vector3D toV3d(const WorldCdn& worldCdn) const
    {
        double lonDiff = worldCdn.longitude - _origin.longitude;
        double latDiff = worldCdn.latitude - _origin.latitude;
        double heightDiff = worldCdn.height - _origin.height;
        return Vector3D(lonDiff * _mPerDegLongitude, -latDiff * MPerDeg, heightDiff);
    }

    // 将直角坐标转化为世界坐标
    WorldCdn toWorld(const Vector3D& v3d) const
    {
        double lonDiff = v3d.x() / _mPerDegLongitude;
        double latDiff = -v3d.y() / MPerDeg;
        double heightDiff = v3d.z();
        return {_origin.longitude + lonDiff, _origin.latitude + latDiff, _origin.height + heightDiff};
    }

    WorldCdn origin() const
    {
        return _origin;
    }

private:

    // 每度所对应的距离米，对于纬度，该值恒定；对于经度，该值仅在赤道附近有效
    static constexpr double MPerDeg = 40'030'173 / 360.0;
    static constexpr double EarthRadius = 6378137.0;
    static constexpr double Pi = 3.1415926535897932384626;

    // 根据纬度，计算实际的经度的每度所对应的距离米
    double makeMPerDegLongitude(double latitude)
    {
        return std::cos(latitude / 180 * Pi) * MPerDeg;
    }

    // 原点
    WorldCdn _origin;

    // 在原点附近，经度的每度所对应的距离米
    double _mPerDegLongitude;
};

#endif // WORLDCOORDINATECONVERTER_H
