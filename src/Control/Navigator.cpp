#include "Navigator.h"

#include <QDateTime>
#include <QDebug>
#include <cmath>

using DogProtocol::radStd;

static const double PI = 3.14159265358979323846;
static constexpr double kRad2Deg = 57.29577951308232;   // rad→deg 全文件共用

// ============================================================
// 【航向口径统一 · "走反"修正 2026-12-03】
//
// 位姿 yaw 是"0=东、顺时针为正"口径（MainControllerPose：yaw = -imu.rpy[2]）。
// 2026-12-03 现场手转 360° 实测：狗顺时针转，raw rpy yaw 由 166.7° 递减到 171.7°
// （累计 -354.9°），而喂给导航的 yaw 由 13.6° 递增绕过 +360°（累计 +354.9°）——
// 两者数值相等、符号相反，确认 yaw 是顺时针刻度。
//
// 而 std::atan2(dy, dx) 是"0=东、逆时针为正"。两者差一次镜像：
// 狗顺时针偏 60°，atan2 算 -60°，yaw 报 +60°。
// 于是 headingErr = targetYaw - yaw 被翻符号，PP 朝反方向纠偏：航向自检显示
// "已对准（残差 -1.7°）"，位置却越走越远（17:27 段 remaining 12.56m→16.14m
// 单调增、路径误差 13.17m 一直超限、修偏角被钉在 -5° 上限）。
//
// 2026-12-03 17:42 日志的判决性实测（改 -1 之后的那两次跑，正是在这份日志里）：
//   · 17:42:50 段：狗局部位姿(16.37,-11.09)、航向 40.6°，目标(19.23,-12.90)，
//     实际走到的下一点是 (17.94,-9.98) → 位移(+1.57,+1.11)，方位 atan2(+dy,dx)=+35.3°
//     ≈ 航向 40.6°。用 atan2(-dy,dx) 得 -35.3°，与航向差 76° —— 镜像。
//   · 该段"横距"一直贴死在 -1.80m（CteMaxM 上限）不动、剩余距离 8.8→11 反弹，
//     就是"段方向被镜像 70° 左右、狗沿着错误方向走"的直接后果。
// 结论：本地系与地图系同为 x=东、y 同向（位置经 toMap 纯旋转即可对上差分，
// 实测残差 0.05~0.13m），航向同为顺时针 → 方位角必须用 atan2(+dy,dx)。
// kNavBearingSense = -1 是"y 朝北"的旧口径留下的，会让每一段都朝镜像方向走。
//
// 处理：所有"目标方位角 vs 当前 yaw"的求差，统一用 navBearing()；
// 横距（cte）本来就按 x=东、y 同向、顺时针推的，不受本项影响。
// 回退：把 kNavBearingSense 改回 -1.0。
// ============================================================
static constexpr double kNavBearingSense = 1.0;
static inline double navBearing(double dy, double dx)
{
    return std::atan2(kNavBearingSense * dy, dx);
}

Navigator::Navigator(QObject *parent)
    : QObject(parent)
    , _phase(Phase_Idle)
    , _taskId(0)
    , _targetX(0)
    , _targetY(0)
    , _maxSpeed(0)
    , _arriveRadius(0)
    , _arriveStopRadius(0.30)
    , _approachMs(0)
    , _timeoutMs(0)
    , _startMs(0)
    , _remainingDist(0)
{
}

double Navigator::clamp(double v, double lo, double hi) const
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

double Navigator::applyAxisDeadzone(double v) const
{
    // v==0 表示控制器确实不想动（停车/到位），必须保持 0，不能抬成最小量
    if (std::fabs(v) < 1e-4)
        return 0.0;
    if (std::fabs(v) >= _params.minAxisOut)
        return v;
    return v > 0.0 ? _params.minAxisOut : -_params.minAxisOut;
}

double Navigator::applyAxisDeadzoneTurn(double v) const
{
    // 转向轴用更低的门限：0.22 会把"想修正 3°"的舵量放大成"转 20°"，
    // 直线上表现为左右摆头、轨迹呈锯齿。转向本身灵敏度高，0.06 足够驱动。
    if (std::fabs(v) < 1e-4)
        return 0.0;
    if (std::fabs(v) >= _params.minAxisOutTurn)
        return v;
    return v > 0.0 ? _params.minAxisOutTurn : -_params.minAxisOutTurn;
}

// ============================================================
// 统一速度平滑出口：两种模式只在这里区分
// - Cruise：硬切，直接返回 vDesRaw；更新 _vDesPrev/时间戳让 Profile 模式不炸
// - Profile：每帧变化量不超过 maxAccel * dt（加速）或 maxDecel * dt（减速）
//   起步从 0 逐步加速到 vDesRaw，收油逐步衰减
// ============================================================
double Navigator::smoothVDes(double vDesRaw, qint64 now)
{
    // 【2026-11-29 修：dt 下限不得放大成 0.05】
    // 原写法 dt<10ms 一律当 50ms 用。而导航一拍的状态包路径实测约 113Hz
    // （[Link] 10s 体检 1133 帧 → 每 8.8ms 一次），每次都命中这个分支：
    // 每拍按 maxAccel*0.05 = 0.075m/s 加速，真实只过了 8.8ms →
    // 等效加速度 1.5 × (50/8.8) ≈ 8.5m/s²，0→2m/s 只要 0.24s，
    // 起步瞬间满速，四足 step 一冲就打滑（现场"起步就走偏、不走直线"）。
    // 现在只夹真实最小值 5ms：8.8ms 的拍就按 8.8ms 算，加速回到标定的 1.5m/s²。
    // dt 上限 1.0s 保留：断流恢复时不让一拍的加速量爆掉整条斜坡。
    double dt = 0.05;  // 仅首帧（_lastUpdateMs=0）用的名义周期，下一拍就被真实间隔覆盖
    if (_lastUpdateMs > 0)
    {
        dt = (now - _lastUpdateMs) / 1000.0;
        if (dt < 0.005) dt = 0.005;
        if (dt > 1.0)   dt = 1.0;
    }
    _lastUpdateMs = now;

    double vDesSmoothed;
    if (_params.speedMode == SpeedMode_Cruise || _alignCreepActive)
    {
        // 匀速硬切：vDesRaw 想变多少就变多少。
        // 原地对准/换点转正同样硬切：creep 前进量本来就压在腿足的 walk 门限上，
        // 再按 maxAccel(1.5) 从 0 爬坡，前 3 拍只有 0.075~0.11m/s，
        // 狗端进不了 walk 步态 → 转向轴打满 0.727 也只是原地打滑
        // （现场实证：12s 只转 26.6°，而 `机体系速度 vx 0.00`）。
        vDesSmoothed = vDesRaw;
    }
    else  // SpeedMode_Profile
    {
        // 三段式：加速用 maxAccel，减速用 maxDecel（收油比加速快）
        const double absDelta = (vDesRaw > _vDesPrev)
                                    ? _params.maxAccel * dt
                                    : _params.maxDecel * dt;
        vDesSmoothed = _vDesPrev + clamp(vDesRaw - _vDesPrev, -absDelta, absDelta);
    }
    _vDesPrev = vDesSmoothed;
    return vDesSmoothed;
}

void Navigator::startPath(quint32 taskId, const QVector<QPointF> &localPoints,
                          double maxSpeed, double arriveRadius, double passRadius,
                          qint64 timeoutMs)
{
    if (localPoints.isEmpty())
    {
        qWarning() << "[Navigator] 整段路径为空，忽略 task" << taskId;
        return;
    }

    // 复用点对点导航的全部状态初始化，然后把目标换成路径首点
    start(taskId, localPoints.first().x(), localPoints.first().y(),
          maxSpeed, arriveRadius, timeoutMs);

    _pathMode = true;
    _path = localPoints;
    _pathIdx = 0;
    _passRadius = (passRadius > 0.0) ? passRadius : _params.pathPassRadius;
    // 首帧 update() 拿到真实位姿后裁掉“已经走过的前导点”
    _pathTrimPending = true;
    _remainingDist = pathRemainingDist(_path.first().x(), _path.first().y());
    // 到点前瞻的状态不能从段与段之间漏下来（见 start() 里的说明）
    _closeV = 0.0;
    _prevDistValid = false;
    _prevDistMs = 0;
    _alignKickMs = 0;
    _alignNoMoveMs = 0;
    // 分段直线模式：段方向等首帧真实位姿到了再锁（start() 里拿不到可靠位姿）
    _legInit = false;
    _legNeedAlign = _params.pathLegMode;
    _legAlignMs = 0;
    _legAlignLogged = false;
    _pathTurnAlign = false;
    _alignStartLogged = false;
    _alignDoneLogged = false;

    qInfo().noquote() << QStringLiteral(
        "[Navigator] 启动路径任务 %1：%2 点 首点(%3, %4) 末点(%5, %6) "
        "限速%7 末点半径%8 过点判据%9 超时%10ms")
        .arg(taskId)
        .arg(_path.size())
        .arg(_path.first().x(), 0, 'f', 2).arg(_path.first().y(), 0, 'f', 2)
        .arg(_path.last().x(), 0, 'f', 2).arg(_path.last().y(), 0, 'f', 2)
        .arg(_maxSpeed, 0, 'f', 2).arg(_arriveRadius, 0, 'f', 2)
        .arg(_passRadius, 0, 'f', 2).arg(_timeoutMs);
}

double Navigator::pathRemainingDist(double localX, double localY) const
{
    if (!_pathMode || _path.isEmpty())
        return 0.0;

    const int last = _path.size() - 1;
    const int idx = qBound(0, _pathIdx, last);
    double sum = std::hypot(_path.at(idx).x() - localX,
                            _path.at(idx).y() - localY);
    for (int i = idx; i < last; ++i)
    {
        sum += std::hypot(_path.at(i + 1).x() - _path.at(i).x(),
                          _path.at(i + 1).y() - _path.at(i).y());
    }
    return sum;
}

// 验收指标"路径误差"：当前位置到整条路径折线的最短距离（点到线段）。
// 与"当前段横距"不同：过弯时后者会因段切换跳变，前者连续，才能当验收读数。
double Navigator::pathDeviation(double x, double y) const
{
    if (!_pathMode || _path.isEmpty())
        return std::hypot(x - _targetX, y - _targetY);
    if (_path.size() == 1)
        return std::hypot(x - _path.first().x(), y - _path.first().y());
    double best = 1e9;
    for (int i = 0; i + 1 < _path.size(); ++i)
    {
        const double ax = _path.at(i).x(), ay = _path.at(i).y();
        const double vx = _path.at(i + 1).x() - ax;
        const double vy = _path.at(i + 1).y() - ay;
        const double l2 = vx * vx + vy * vy;
        double t = (l2 > 1e-9) ? ((x - ax) * vx + (y - ay) * vy) / l2 : 0.0;
        t = clamp(t, 0.0, 1.0);
        const double d = std::hypot(x - (ax + t * vx), y - (ay + t * vy));
        if (d < best)
            best = d;
    }
    return best;
}

bool Navigator::advancePath(double localX, double localY, double localYaw, bool &turned)
{
    turned = false;
    (void)localYaw;   // 转正判据已改用路径夹角，不再依赖当前朝向
    if (!_pathMode)
        return false;

    bool advanced = false;
    // 【简单版过点闸门放宽到 1.2m】18:13 这跑：狗体走向比体轴偏 ~4°，
    // 一段 10m 走下来横向偏了 1.4m；而 0.40/0.80 的过点判据要求"离点 0.8m 内"，
    // 于是狗从终点旁边 1.4m 平行走过去，既不算过点也不算到达 —— 剩余距离
    // 从 1.03m 一路涨到 6.16m，观感就是"绕着终点跑掉"。横向 1.2m 以内、
    // 或沿段方向已经越过 2m，就认过点，宁可切角也不能跑飞。
    const bool simpleLeg = (_params.steeringMode == Steering_SimpleLeg);
    const double latGate = simpleLeg ? 1.20 : 0.80;
    const double alongFree = simpleLeg ? 2.00 : 1e9;
    while (_pathIdx + 1 < _path.size())
    {
        const QPointF &cur = _path.at(_pathIdx);
        const double d = std::hypot(cur.x() - localX, cur.y() - localY);

        // 过点判据：距离够近，或沿上一段行进方向的投影已经越过该点
        bool passed = false;
        if (_pathIdx > 0)
        {
            const QPointF &prev = _path.at(_pathIdx - 1);
            const double segX = cur.x() - prev.x();
            const double segY = cur.y() - prev.y();
            // 【距离闸门】投影越界只在"离该点还不算远"时才认。
            // 原实现纯看投影：狗被定位跳变甩到 1m 开外（现场 [Rtk] 差=1.34m/92.3°、
            // 偏移=冻结(残差1.26m)）时，横向偏移也会让投影为正 → 立刻切点，
            // 而下一个点方位角在狗身后 → PP 掉头，于是 dist 0.57→1.05→1.59→1.97
            // 一路走远，位姿一跳回来又切下一代点 → 观感"走过终点又回头"。
            // 加 0.80m 闸门（> _passRadius 0.40，不影响正常短段切点）。
            const double slSeg = std::hypot(segX, segY);
            // 【2026-12-04】过点门限不能大于段长本身：段长 0.50m 时 0.80m 的闸门
            // 让狗"刚进这段就算过了这个点"，一串 1m 点被瞬间连切，路径直接被抹直。
            // 门限压到不超过 0.60×段长（下限 0.35m，别比到达半径还小）。
            const double passedGate = qMin(qMax(_passRadius, 0.80),
                                           qMax(0.35, 0.60 * slSeg));
            double alongSeg = 0.0;
            double latSeg = 0.0;
            if (slSeg > 1e-6)
            {
                alongSeg = ((localX - cur.x()) * segX + (localY - cur.y()) * segY) / slSeg;
                latSeg = std::fabs(((localX - cur.x()) * (-segY)
                                    + (localY - cur.y()) * segX) / slSeg);
            }
            passed = (d <= passedGate && alongSeg >= 0.0)
                     || (alongSeg >= 0.0 && latSeg <= latGate
                         && d <= qMax(passedGate + 0.60, 0.90))
                     || (alongSeg >= alongFree);
        }
        else if (_path.size() >= 2)
        {
            // 【首点过点判据 2026-11-30 18:42 现场】首点没有"上一段"可投影，原实现只认
            // d <= _passRadius(0.40m)。task2 首次接近首点时最近只有 0.47m，差 7cm 没切点，
            // 冲过去以后目标一直在身后 → PP 满舵绕圈；而绕圈半径 v/ω=1.2/0.9≈1.33m
            // 大于到达半径 1.0m，永远进不去，绕了 40s 直到人工取消。
            // 改用"沿本段方向是否已越过首点"：越过（along>=0）即切，横向只认 0.80m 以内。
            const QPointF &nxt = _path.at(1);
            const double sx0 = nxt.x() - cur.x();
            const double sy0 = nxt.y() - cur.y();
            const double sl0 = std::hypot(sx0, sy0);
            if (sl0 > 1e-6)
            {
                const double along = ((localX - cur.x()) * sx0
                                      + (localY - cur.y()) * sy0) / sl0;
                const double lat = ((localX - cur.x()) * (-sy0)
                                    + (localY - cur.y()) * sx0) / sl0;
                passed = ((along >= 0.0) && (std::fabs(lat) <= latGate))
                         || (along >= alongFree);
            }
        }
        if (!(d <= _passRadius || passed))
            break;
        ++_pathIdx;
        advanced = true;
        const QPointF &nxt = _path.at(_pathIdx);
        _targetX = nxt.x();
        _targetY = nxt.y();
        _softArrivedReported = false;
        // 换点后 dist 会突跳（从"到上个点"变成"到下个点"），
        // 不清掉接近速度就会算出假前瞻，下一个点可能一开局就被判"到了"。
        _closeV = 0.0;
        _prevDistValid = false;
        _alignKickMs = 0;
    _alignNoMoveMs = 0;   // 换点会进对准段，起转脉冲计时重来

        // 转正判据：用"两段路径的夹角"，不是"当前朝向 vs 下一点方位角"。
        // 后者会被走偏污染——狗被推到一侧时方位角凭空变大，现场出现过
        // 矩形直角被判成 144.5° 的假掉头，结果每条边都停一次。
        // 路径夹角只取决于下发航点本身，与狗当时偏多少无关。
        // _pathIdx==1（起点后的第一次换点）没有上一段，取 0 = 不停车直接切。
        double dYaw = 0.0;
        if (_pathIdx >= 2)
        {
            const QPointF &pp = _path.at(_pathIdx - 2);
            const QPointF &cc = _path.at(_pathIdx - 1);
            const double d1x = cc.x() - pp.x();
            const double d1y = cc.y() - pp.y();
            const double d2x = _targetX - cc.x();
            const double d2y = _targetY - cc.y();
            if (std::hypot(d1x, d1y) > 1e-6 && std::hypot(d2x, d2y) > 1e-6)
                dYaw = std::fabs(radStd(std::atan2(d2y, d2x) - std::atan2(d1y, d1x)));
        }
        // 现场口径：移动期间不停车；只有"到下一个点的转向角过大"
        // （两段路径夹角过小、需要大角度掉头）时，才停一次转正再继续导航。
        // 其余换点直接切。PurePursuit 下同样生效——brakeScale 只负责小转角
        // 的平滑降速，压不住 90° 以上的掉头。
        // 【分段直线模式】换段后方向必须重新锁定（下一次 updateLeg 里用当时的
        // 位姿重算），停车与否也由 _legNeedAlign 自己决定，不再走 _pathTurnAlign。
        if (_params.pathLegMode)
        {
            _legInit = false;
            qInfo().noquote() << QStringLiteral(
                "[Leg] 换点 %1/%2 → (%3, %4)：夹角 %5°，由分段直线重新锁方向")
                .arg(_pathIdx).arg(_path.size())
                .arg(_targetX, 0, 'f', 2).arg(_targetY, 0, 'f', 2)
                .arg(dYaw * kRad2Deg, 0, 'f', 1);
            return advanced;
        }
        const bool needStop = (dYaw > _params.pathTurnStopRad);
        if (needStop)
        {
            // 大转角：停一次，原地（带 creep，四足 v=0 原地转打滑最严重）
            // 转正后再走，由 _pathTurnAlign 压速 + PD 对准，误差回到容差即交还。
            _phase = Phase_Align;
            _vDesPrev = 0.0;
            _pathTurnAlign = true;
            _pathTurnAlignMs = QDateTime::currentMSecsSinceEpoch();
            turned = true;
            qInfo().noquote() << QStringLiteral(
                "[Navigator] 换点 %1/%2 (%3, %4)：转角 %5° > %6°，停车转正")
                .arg(_pathIdx).arg(_path.size())
                .arg(_targetX, 0, 'f', 2).arg(_targetY, 0, 'f', 2)
                .arg(dYaw * kRad2Deg, 0, 'f', 1)
                .arg(_params.pathTurnStopRad * kRad2Deg, 0, 'f', 1);
        }
        else
        {
            qInfo().noquote() << QStringLiteral(
                "[Navigator] 换点 %1/%2 (%3, %4)：转角 %5° ≤ %6°，不停车直接切")
                .arg(_pathIdx).arg(_path.size())
                .arg(_targetX, 0, 'f', 2).arg(_targetY, 0, 'f', 2)
                .arg(dYaw * kRad2Deg, 0, 'f', 1)
                .arg(_params.pathTurnStopRad * kRad2Deg, 0, 'f', 1);
        }
    }
    return advanced;
}

// ============================================================
// 分段直线模式：进入新的一段
// 段方向只用"进入段那一刻的位姿 → 目标点"算一次，之后整段不再用位置算方向。
// 位置是带链路延迟（<1s）的真值，段内反复用它算方向正是 Pure Pursuit 出错的地方。
// ============================================================
void Navigator::beginLeg(double localX, double localY, double yaw)
{
    _legInit = true;
    // 段线用「上一航点 → 当前航点」这条理想线段，而不是"狗此刻位置 → 航点"。
    // 用实际位置当段起点会把上一段残留的横向偏移整体继承下来，
    // 一个直角接一个直角地累加，最终整条路径整体平移出去（超过 1m 指标）。
    if (_pathMode && _pathIdx > 0)
    {
        _legStartX = _path.at(_pathIdx - 1).x();
        _legStartY = _path.at(_pathIdx - 1).y();
    }
    else
    {
        _legStartX = localX;
        _legStartY = localY;
    }
    _legAlignMs = 0;
    _legAlignLogged = false;
    _legCtlYawValid = false;
    _legYawRateEst = 0.0;
    _legYawPrevMs = 0;
    _simpleAlignOkN = 0;    // 新段：对准到位计数/越限计数清零
    _simpleErrBigN = 0;
    _simpleAlignDoneMs = 0;
    _simpleRateF = 0.0;
    _legRateLead = 0.0;     // 新段：前瞻用的慢速转速清空
    _legMinDist = 1e9;      // 新段：最近距离（过点判定用）
    _legSlip = 0.0;         // 新段：侧滑角从零开始估
    _trkRefMs = 0;          // 新段：轨迹方向采样基准重置
    _legCourseValid = false;   // 新段：航迹角重新采样（上一段的不能带过来）
    _legCourseMs = 0;
    _simpleTrOut = 0.0;        // 新段：直行舵量斜坡从零开始
    _legPassFixN = 0;
    // 【2026-12-21 19:00 现场 · 本段"离目标过远"门限必须按段重算】
    // 原来这两个只在 startPath 清一次：5 点路径里 _startDist 一直停在
    // "第 1 段起点到第 1 点的 1.29m"，门限被算成 3.87m。第 2 段一换点
    // dist 就跳成 10.9m（本来是正常的段长），2s 后必然误判"偏离目标过远"。
    // 每段进入时清零，让下面的门限按"本段起点距离"来定。
    _startDist = 0.0;
    _escapeSinceMs = 0;
    _latGuardSinceMs = 0;   // 横距硬门：新段重新给 3 次纠偏配额
    _latGuardFixN = 0;
    _arriveHoldMs = 0;      // 新段：到点停稳计时
    _approachMs = 0;        // 新段：到位逼近计时从零开始
    _yawHistCount = 0;      // 新段：差分航向转速的样本窗口从零开始（防止跨段拿旧样本）
    _yawHistLast = 1e9;
    _legAlignSign = 0;
    _legSignHoldN = 0;
    _cteIntRad = 0.0;      // 换段清零：上一段的积分不能带进新方向
    _cteIntMs = 0;
    _phase = Phase_Move;

    const double dx = _targetX - _legStartX;
    const double dy = _targetY - _legStartY;
    const double len = std::hypot(dx, dy);
    if (len > 1e-3)
        _legHeading = navBearing(dy, dx);
    else
        _legHeading = yaw;   // 已经站在目标点上：沿用当前朝向，下一拍 advancePath 会切点

    // 偏差必须按"体轴目标"算，不能按段方向算：体轴目标 = 段方向 − β。
    // 现场"每 3m 又找一次方向"就是这个漏了 β —— β≈10° 时每个航点都判成
    // 偏差 10°>3°，于是每段都停车重对准，对完还是歪的，反复绕圈。
    // 【简单版不用 β】β 估计在现场已炸（实测 153°，采用 -2.4°），而且
    // _crabRad 会被掺进对准目标 —— [LegAlign] 偏差从 23.0° 瞬间跳到 -92.7°
    // 就是这样来的。简单版直接按段方向对准，不掺 β。
    const double legTgt = _legHeading
                          - ((_params.legCrabComp
                              && _params.steeringMode != Steering_SimpleLeg)
                                 ? _crabRad : 0.0);
    const double err = radStd(legTgt - yaw);
    _legNeedAlign = std::fabs(err) > _params.legAlignTolRad;

    qInfo().noquote() << QStringLiteral(
        "[Leg] 第 %1/%2 段：方向 %3° · 段线(%4, %5)→(%6, %7) · 长 %8m · "
        "当前位姿(%9, %10) · 偏差 %11° · %12")
        .arg(_pathIdx + 1).arg(_path.size())
        .arg(_legHeading * kRad2Deg, 0, 'f', 1)
        .arg(_legStartX, 0, 'f', 2).arg(_legStartY, 0, 'f', 2)
        .arg(_targetX, 0, 'f', 2).arg(_targetY, 0, 'f', 2)
        .arg(len, 0, 'f', 2)
        .arg(localX, 0, 'f', 2).arg(localY, 0, 'f', 2)
        .arg(err * kRad2Deg, 0, 'f', 1)
        .arg(_legNeedAlign ? QStringLiteral("先原地对准") : QStringLiteral("直接直行"));
}

// ============================================================
// 分段直线模式：段内控制
//   ① 对准段：只用陀螺航向做 P+D（差分延迟不影响航向环）
//   ② 直行段：速度 = 下发值（开环），航向 = 段方向 P+D + 横距慢修正
//   ③ 近点收油：距航点 legNearSlowM 内线性压到 legNearSpeedMps
// 段方向只在进段时锁一次：位置是延迟真值，段内反复用它算方向就是 Pure
// Pursuit 出错的原因。
// ============================================================
// ============================================================
// 【简单版段控制器 2026-12-04】用户口径：段首把方向转正，然后直着走，到点停。
//
// 12-04 17:41 现场日志给出的三条硬数据：
//  ① 航向在直行段每秒摆动 ±30°（110/117/144/139/81/95/128/110/72°），
//     平均比段方向（≈90°）偏 +20°，6.5m 走下来横距就 1.8m —— 就是"兜圈"。
//     原因在输出级：SpinDampK=1.0 是"单位增益阻尼"，KpHoldYaw 只有 1.2，
//     闭环平衡点被推到 |err|≈20~25°（1.2·err = 1.0·yawRate 才有输出），
//     于是狗必须偏到 25° 才肯转，转过去又因 1s 延迟冲过头，形成极限环。
//  ② 对准一次要 13.8s（86.7°→无），turnJoy 在 +0.55/−0.55 之间来回踢，
//     方向锁在过冲后把输出锁成 0（只刹车不反打），越等越偏 —— "小碎步"。
//  ③ 到达判定用 1.0s 速度外推的位姿 + arriveRadius=1.0m，
//     在真值离终点还有 2.41m 时就报"剩余 0.949m 已到达"。
//
// 这一版只保留最必要的东西：
//   ① 段首原地转正：刹车曲线 √(2a|err|)，上限 0.40rad/s，连续 2 拍到 3° 或 6° 内停转即完成；
//   ② 直行：同一套刹车曲线，上限 0.35rad/s，3° 死区；
//   ③ 航向用状态包陀螺做阻尼/前瞻，绝对航向先过 τ=0.7s 低通（差分 1Hz 台阶）；
//   ④ 横距只折成 ≤12° 的航向偏置（等价于"稍微朝端点瞄一点"），不做前视点、
//      不做 β、不做横距积分；横距不会被开环走飞，也不会画弧兜圈。
// ============================================================
void Navigator::updateLegSimple(double localX, double localY, double yaw, double yawRate,
                                double dist, double &vDes, double &turnRate, qint64 now)
{
    if (!_legInit)
    {
        beginLeg(localX, localY, yaw);
        _simpleAlignMs = 0;         // 新段：对准计时/日志从头算
        _simpleAlignBeginMs = 0;
        _simpleAlignLogged = false;
    }
    // ============================================================
    // 【角速度来源 · 2026-12-04 18:22 现场改口径】
    // 原实现用差分 yaw 的 0.25s 差分当转速。这份日志揭穿了它：差分是 8Hz 帧、
    // 但内容只有 1Hz 真更新（70s 内 57 个新帧 + 34 个重复帧，平均 996ms 一帧），
    // 0.25s 窗口一旦跨在台阶上就除出恒定假转速 —— 18:23:16~21 连续 5 秒
    // yawRate=-41.2°/s、yaw 从 171.7° 被"带着"转到 -57.2°，对准段十几秒白烧。
    // 状态包陀螺虽然也是 1Hz 采样，但它是"速率"量：日志里 -41.2°/s 与 yaw 每秒
    // 变化 -41.2° 完全吻合，保持 1 秒仍然有效，做阻尼/前瞻比台阶差分稳得多。
    // ============================================================
    double gz = yawRate;
    if (!std::isfinite(gz))
        gz = 0.0;
    gz = clamp(gz, -1.2, 1.2);

    // ============================================================
    // 【控制航向做一阶低通，时间常数 = CtrlLeadSec】
    // 差分航向单帧会跳 30~60°（步态摆动 + 双天线安装点不在旋转中心 + 1Hz 采样），
    // 直接拿它闭环＝每秒追一次台阶，现场就是"原地左右拧 + 走起来总停"。
    // τ=0.7s 的 EMA 把 1Hz 台阶压到原幅度 ~20%（±30° → ±6°），
    // 而恒速转动带来的 0.7s 滞后由下面的前瞻原样补回来，净滞后≈0。
    // ============================================================
    double dtS = (_simpleSlewMs > 0) ? (now - _simpleSlewMs) / 1000.0 : 0.05;
    if (dtS <= 0.0 || dtS > 0.50)
        dtS = 0.05;
    _simpleSlewMs = now;

    // 【12-04 差分升到 10Hz】转速改用差分航向自己算：
    // 状态包陀螺仍是 1Hz，拿它做阻尼/判"是不是停转了"，用的永远是上一秒的均值；
    // 差分现在 10Hz、内容真在变，最近 ~0.25s 两帧差分就是真转速。
    // 样本不够（刚起步、差分掉帧）时退回陀螺，EMA 仍按 1Hz 的 0.40s 压台阶。
    double rateRtk = 0.0;
    bool haveRateRtk = false;
    {
        const bool isNewFix = (_yawHistCount == 0)
                              || (std::fabs(radStd(yaw - _yawHistLast)) > (0.05 * PI / 180.0));
        if (isNewFix)
        {
            _yawHistMs[_yawHistHead] = now;
            _yawHistYaw[_yawHistHead] = yaw;
            _yawHistHead = (_yawHistHead + 1) % kYawHistN;
            if (_yawHistCount < kYawHistN)
                ++_yawHistCount;
            _yawHistLast = yaw;
        }
        for (int k = 1; k < _yawHistCount; ++k)
        {
            const int idx = (_yawHistHead - 1 - k + 2 * kYawHistN) % kYawHistN;
            const qint64 dtMs = now - _yawHistMs[idx];
            if (dtMs > 600)
                break;                  // 太旧的样本不可信（中途断过流）
            if (dtMs >= 150)
            {
                rateRtk = radStd(yaw - _yawHistYaw[idx]) / (dtMs / 1000.0);
                haveRateRtk = true;
                break;
            }
        }
    }
    if (haveRateRtk)
    {
        const double aR = dtS / (0.12 + dtS);
        _simpleRateF += (clamp(rateRtk, -1.2, 1.2) - _simpleRateF) * aR;
    }
    else
    {
        const double aR = dtS / (0.40 + dtS);
        _simpleRateF += (gz - _simpleRateF) * aR;
    }

    if (!_legCtlYawValid)
    {
        _legCtlYaw = yaw;
        _legCtlYawValid = true;
    }
    {
        const double tau = qMax(0.10, _params.ctrlLeadSec);
        const double a = dtS / (tau + dtS);
        _legCtlYaw = radStd(_legCtlYaw + radStd(yaw - _legCtlYaw) * a);
    }

    // 前瞻只用可信转速（>1.5°/s）：噪声量级的转速外推会把 0.7s 放大成假误差
    // ============================================================
    // 【前瞻转速单独慢滤波 · 2026-12-08 现场】
    // 上面 _simpleRateF 是 0.12s 的快滤波，给阻尼用没问题；但拿它做前瞻会把
    // 步态摆动原样抬回航向里：现场差分航向按 1Hz 摆 ±20~25°（行进校核 差 -28~+21°），
    // 快滤波算出的转速就是 ±40°/s，0.25s 前瞻 = ±10°，正好把低通压掉的摆动又补回来，
    // 于是 [LegS] 航向偏差每秒从 -11.7° 跳到 +23.8°、turn 从 -0.55 打到 +0.35 来回甩，
    // 速度档 1.20/0.40 每秒一换 —— 这就是"转弯摇杆过大 + 走走停停"。
    // 前瞻改用 0.60s 慢滤波：真实持续转动照样被补回来，1Hz 摆动在慢滤波里几乎抵消。
    const double rateSample = haveRateRtk ? clamp(rateRtk, -1.2, 1.2) : gz;
    {
        const double aL = dtS / (0.60 + dtS);
        _legRateLead += (rateSample - _legRateLead) * aL;
    }
    const double rateForLead =
        (std::fabs(_legRateLead) > (1.5 * PI / 180.0)) ? _legRateLead : 0.0;
    const double leadRad = clamp(_params.ctrlLeadSec * rateForLead,
                                 -20.0 * PI / 180.0, 20.0 * PI / 180.0);
    // 带前瞻的控制航向（用于算偏差）；不带前瞻的 _legCtlYaw 只用于判"真跑歪了"
    const double ctlYaw = radStd(_legCtlYaw + leadRad);
    _legYawPrevMs = now;

    // ============================================================
    // 【横距闭环：只折成一个很小的航向偏置】2026-12-04 18:13 这跑的硬数据：
    //   航向偏差全程在 ±10° 内、平均值≈0（控制环没问题），
    //   但横距 -0.56 → -0.62 → -0.79 → -0.92 → -1.39 → -1.61m 单调放大。
    // 说明"体轴朝向对、实际走向不对"：狗体实际走向比体轴偏 ≈4°
    // （同一条日志里差分自己就报了「航向常值偏差 当前=-3.4° 累计均值=-3.2°」）。
    // 只锁段方向是开环，这种常值偏置永远补不回来，只能看着横距一路涨。
    // 修法保持简单：把"到段线的横向偏差"折成一个 ≤12° 的航向偏置
    // —— 等价于"稍微朝着端点瞄一点"，不做前视点、不画弧、不积分。
    // 偏置角随剩余距离收缩（atan(cte/dist)），越接近终点瞄得越准，
    // 常值偏置造成的漂移在终点处收敛到 0，正好补掉差分那 3.5° 的航向零位漂移。
    const double segDx = _targetX - _legStartX;
    const double segDy = _targetY - _legStartY;
    const double segLen = std::hypot(segDx, segDy);
    double cteNow = 0.0;
    if (segLen > 0.30)
        cteNow = ((localX - _legStartX) * (-segDy) + (localY - _legStartY) * segDx)
                 / segLen;
    const double cteBias = clamp(-std::atan2(cteNow, qMax(dist, 1.0)),
                                 -12.0 * PI / 180.0, 12.0 * PI / 180.0);

    // ============================================================
    // 【侧滑角 β · 2026-12-08 18:40 现场】
    // 12.30m 那段：航向偏差全程 ±5°（机头确实对准了段方向），但横距一路单调涨到
    // -0.71 → 1.25 → 1.47 → 1.59m，最后从末点旁边 1.46m 掠过。
    // 同期 `行进校核`：方向=282.7° yawMap=270.4°（差 -12.3）、方向=233.0 yawMap=206.9
    // （差 -26.1）、方向=302.0 yawMap=271.8（差 -30.1）——
    // **狗是斜着走的：机头对段方向，实际轨迹比机头偏 12~30°**。
    // 只锁机头是开环，这种侧滑永远补不回来（横距闭环 ±12° 的折角也被它吃掉）。
    // 修法：实测"轨迹方向 − 机头方向"= 侧滑角 β，把它反向加进目标航向，
    // 也就是"机头故意朝线外侧一点，让轨迹落回线上"。β 用 0.35m 位移一采样、
    // 限幅 ±25°、EMA 平滑，慢速（<0.35m/1.5s 采样不出来）时不更新，保持上一值。
    // ============================================================
    {
        if (_trkRefMs == 0)
        {
            _trkRefX = localX;
            _trkRefY = localY;
            _trkRefMs = now;
        }
        const double ddx = localX - _trkRefX;
        const double ddy = localY - _trkRefY;
        const double dd = std::hypot(ddx, ddy);
        const double dtk = static_cast<double>(now - _trkRefMs) / 1000.0;
        if (dd >= 0.35)
        {
            if (dtk <= 1.5)
            {
                const double trackYaw = std::atan2(ddy, ddx);
                const double b = radStd(trackYaw - _legCtlYaw);
                if (std::fabs(b) < (35.0 * PI / 180.0))
                    _legSlip += (b - _legSlip) * 0.25;
                // 【2026-12-22 现场】把同一段位移的"航迹角"单独存下来。
                // 它和体轴航向的差就是上面那个 β；但 β 再补回去也补不准 ——
                // 因为 β 是拿"已经滞后 0.7s 的 _legCtlYaw"当参照算的，
                // 步态摆动在 0.35m 窗口内的相位差全部混进 β（日志 β 在 -3~+13° 乱跳）。
                // 直接用航迹角做反馈就没有这个问题：机身怎么摆都不影响它。
                // 【2026-12-23 17:32 现场 · 单样本不能当反馈量】
                // 0.35m 一采 @1.35m/s = 0.26s，而机身行走时 ±30°/s、以步态频率摆，
                // 蛇形波长只有 ~1m —— 0.35m 窗口正好落在摆动内部，算出的航迹角
                // 本身就有 ±18° 的假波动（同日 [Nmea] 行进校核：1.3m 尺度只 ±5°）。
                // 12-22 把这 ±18° 直接灌进闭环，[LegS] 航向偏差 P90 从 16.6° 涨到 20.7°、
                // 20% 的拍子舵量贴顶 0.299 —— 控制器在追自己的摆动。
                // 改成 α=0.25 环回 EMA：等效窗口 ≈1.4m、滞后 ≈0.5s（长过一个步态周期），
                // 噪声降到 ±5°，真实航向偏差照样跟得上（腿长 2~12m，0.5s 只走 0.7m）。
                if (!_legCourseValid)
                    _legCourse = trackYaw;
                else
                    _legCourse = radStd(_legCourse + radStd(trackYaw - _legCourse) * 0.25);
                _legCourseMs = now;
                _legCourseValid = true;
            }
            _trkRefX = localX;
            _trkRefY = localY;
            _trkRefMs = now;
        }
        _legSlip = clamp(_legSlip, -25.0 * PI / 180.0, 25.0 * PI / 180.0);
    }

    // ============================================================
    // 【直行反馈量 · 2026-12-22 现场】
    // 旧：err = 段方向 + 横距偏置 − β − 体轴航向(LPF 0.7s)。
    //     体轴航向测的就是步态摆动：这跑 [LegS] 里 turn 打到 0.30 上限的占 21%，
    //     而 |turn|=0.0 那 156 拍实测 gyro 范围仍是 [-51,+37]°/s —— 舵量再压也不
    //     会让它更"直"，因为机身自己在摆。控制器每秒追一次，狗看起来就左扭右扭。
    //     同一条日志的 `行进校核`（0.35m 位移尺度）却只有 -0.4~-9.7°：真实走向是稳的。
    // 新：直行段直接用航迹角做反馈，机身摆动不进控制环；β 也就不需要了。
    //     对准段（_legNeedAlign）仍用体轴航向 —— 原地转的时候没有位移，没有航迹角。
    //     航迹角样本超过 1.2s 没更新（慢速/停住）自动退回旧口径。
    // ============================================================
    const bool courseFb = _params.straightUseCourse
                          && _legCourseValid
                          && !_legNeedAlign
                          && ((now - _legCourseMs) <= 1200);
    const double hdgFb = courseFb ? _legCourse : ctlYaw;
    const double err = radStd(_legHeading + cteBias
                              - (courseFb ? 0.0 : _legSlip) - hdgFb);   // >0 = 需要右转
    // 纯段方向的偏差：只用来判"是不是真的跑歪了要停车重转"。
    // 用带偏置/带前瞻的 err 判会被顶过门限，反而变成没必要的停车。
    const double errBody = radStd(_legHeading - _legCtlYaw);
    // ---------- ① 段首原地转正 ----------
    if (_legNeedAlign)
    {
        _phase = Phase_Align;
        _alignCreepActive = true;    // 只保留微量前进维持 walk 步态
        if (_simpleAlignMs == 0)
        {
            _simpleAlignMs = now;
            _simpleAlignBeginMs = now;   // 累计止损用的起点（不被超时重置）
            _simpleAlignLogged = false;
            _simpleKickMs = 0;
            _simpleAlignAccumRad = 0.0;  // 本次对准的累计转角（硬止损用）
            // 对准起点位姿：对准"应该原地转"，结束时报一次真实平移量。
            // 12-17 现场那次是 1.02m（0.25m/s 起转量 × 8s），现场只有这个数
            // 才能判断"转身画圈"是参数问题还是腿足侧移。
            _alignStartX = localX;
            _alignStartY = localY;
            _alignStartValid = true;
        }
        if (!_simpleAlignLogged)
        {
            _simpleAlignLogged = true;
            qInfo().noquote() << QStringLiteral(
                "[LegS] 段%1 原地转正：偏差 %2° → 段方向 %3°（无前视/无β，横距只折 ≤12° 偏置）")
                .arg(_pathIdx + 1)
                .arg(err * kRad2Deg, 0, 'f', 1)
                .arg(_legHeading * kRad2Deg, 0, 'f', 1);
        }

        // 转向用「刹车曲线」而不是固定 P 增益：想要的转速 = √(2·a·|偏差|)，
        // a=0.15rad/s² 是保守的角减速度（含停转滞后）。偏差越小、转速越低，
        // 到点前自然减速，不会像 ±0.55/±0.714 那样"满舵踢过去再反踢回来"。
        // 分档上限只是别把大偏差当小偏差猛打，不再参与收敛。
        // 1 单位 turnJoy ≈ 50°/s（实测 0.605→30°/s、0.785→40°/s）。
        // 【12-04 17:28 实测】turnJoy 0.409 → 22.5°/s（≈55°/s 每单位），
        // 而 tr 被下面那行 clamp 死在 ±0.45，等于转速上限只有 ~22°/s：
        // 90° 要 6.1s、176° 要 7.8s，一趟下来对准吃掉 30% 时间。
        // 转速现在由 10Hz 差分算、阻尼也准了，上限放到 0.85rad/s（≈0.77 杆 →40°/s）。
        const double aerr = std::fabs(err);
        double cap = 0.10;                                  // ≈5.7°/s
        if (aerr >= (15.0 * PI / 180.0))
            cap = 0.80;                                     // ≈40°/s
        else if (aerr >= (4.0 * PI / 180.0))
            cap = 0.35;                                     // ≈18°/s
        double want = std::sqrt(2.0 * 0.15 * aerr);
        want = qMin(want, cap);
        if (aerr > (3.0 * PI / 180.0))
            want = qMax(want, 0.10);      // 腿足起步死区：不给够力原地不走
        double tr = (err >= 0.0) ? want : -want;
        tr -= 0.30 * _simpleRateF;          // 阻尼：正在转就少给点，别冲过头
        tr = clamp(tr, -0.85, 0.85);
        if (aerr < (0.6 * PI / 180.0))
            tr = 0.0;

        // 【起转】腿足静止摩擦大，P 律算出来的 0.1~0.2rad/s 推不动：
        // 12-04 两次现场都是"指令已发 2~4s、狗一动不动"（位置 0.03m、
        // 角速度 -1.7°/s），进 walk 之后才开始转。这里把转速和前进量一起抬，
        // 一转起来（转速 >3°/s）分支立刻失效。18:13 这跑对准用了 8.9s，
        // 其中 4s 全耗在这个起步死区里。
        const bool stuckStart = (aerr > (10.0 * PI / 180.0))
                                && (std::fabs(_simpleRateF) < (3.0 * PI / 180.0))
                                && ((now - _simpleAlignMs) > 1000)
                                && ((now - _simpleAlignMs) < 6000);  // 只管前 6s，之后交给 20s 硬止损
        if (stuckStart)
        {
            want = qMax(want, 0.45);
            tr = (err >= 0.0) ? want : -want;
            if ((now - _simpleKickMs) > 2000)
            {
                _simpleKickMs = now;
                qInfo().noquote() << QStringLiteral(
                    "[LegS] 段%1 转不动（转速 %2°/s）：转速/前进一起抬，破起步死区")
                    .arg(_pathIdx + 1)
                    .arg(_simpleRateF * kRad2Deg, 0, 'f', 1);
            }
        }
        // ============================================================
        // 【对准期前进量 · 2026-12-04 18:51 现场】
        // 原来给 0.22~0.45m/s，狗是绕着半径 0.7~1.7m 的弧转的：18:51:10→20
        // 原地掉头 196°，横向画出去 1.4m —— 用户看到的"转身不是原地转"，
        // 以及"冲出终点 2m"（下一个任务一来就先走 1.5~2m 再转），都是它。
        // 降到 0.06m/s：r = v/ω = 0.06/0.35 ≈ 0.17m，视觉上就是原地转。
        // 只有确实转不动（stuckStart）才临时抬到 0.15m/s 破腿足死区。
        // 注意：不能直接给 0 —— 这台固件 forward=0 时给舵不转（此前实测证伪）。
        // 【2026-12-17 现场】抬到 0.25 且管 12s 时，转 158° 用了 8s、期间真实
        // 平移 1.02m（差分实测 地图(0.55,-2.38)→(-0.26,-3.00)），起步横距直接
        // -0.59m。破死区只要"能起步"，0.15 就够：同样 6s 的窗口把最坏位移
        // 从 3.0m 压到 0.9m，转起来（>3°/s）后立刻掉回 0.06。
        // ============================================================
        vDes = stuckStart ? 0.15 : 0.06;
        // ============================================================
        // 【转正画弧硬上限 · 2026-12-22 现场】
        // 这跑 51 次转正，位移和转角几乎成正比：±45° 平移 0.24~0.48m，
        // 125~135° 平移 0.70~0.94m —— 折成速度就是恒定 ~0.20m/s，正好是
        // "起转前进 0.15m/s × (反复转不动被踢的那几秒) + 0.06m/s 常驻"。
        // 也就是说不是原地转，是"边走边画弧"：每换一个点，狗先偏出去 0.8m，
        // 直行段再拿横距去追（这就是"走不直/到不了点"的另一半来源）。
        // 这里用实测量（对准起点到当前位姿）卡死：超过 alignMaxDriftM(0.35m)
        // 就只保留最小维持量 0.06（不能给 0：固件 forward=0 时给舵不转），
        // 转向照旧，绝对不再往上加。
        // ============================================================
        if (_alignStartValid)
        {
            const double driftNow = std::hypot(localX - _alignStartX, localY - _alignStartY);
            if (driftNow > _params.alignMaxDriftM)
                vDes = 0.06;
        }
        // 快到位且还在同向转：先给反向刹车，别让 1Hz 的陀螺残值把狗带过头
        if (!stuckStart && aerr < (8.0 * PI / 180.0)
            && std::fabs(_simpleRateF) > (6.0 * PI / 180.0)
            && ((err > 0.0) == (_simpleRateF < 0.0)))
            tr = (_simpleRateF > 0.0) ? -0.15 : 0.15;
        turnRate = tr;

        // 【2026-12-11】累计转角 = |实际转速| × 本拍时间。对准时如果已经转掉
        // 200°，说明不是在收敛而是在绕圈（19:08 现场就是绕目标连转多圈，
        // 15s 超时后重新计时继续转）。到这里直接放行交回直行，别再烧时间。
        _simpleAlignAccumRad += std::fabs(_simpleRateF) * dtS;

        const bool inTol = aerr <= (3.0 * PI / 180.0);
        const bool calm = std::fabs(_simpleRateF) <= (8.0 * PI / 180.0);
        if (inTol && calm)
            ++_simpleAlignOkN;
        else
            _simpleAlignOkN = 0;
        const bool timeout = (_params.alignStartTimeoutMs > 0)
                             && ((now - _simpleAlignMs) > _params.alignStartTimeoutMs);
        // 残差 ≤6° 且基本停转也认（1Hz 反馈下卡 3° 容易永远蹭不进去）
        const bool closeEnough = aerr <= (6.0 * PI / 180.0)
                                 && std::fabs(_simpleRateF) <= (4.0 * PI / 180.0);
        const bool forceGo = timeout && (std::fabs(err) <= (10.0 * PI / 180.0));
        const bool spinOut = _simpleAlignAccumRad > (200.0 * PI / 180.0);
        if ((_simpleAlignOkN >= 2) || closeEnough || forceGo || spinOut)
        {
            _legNeedAlign = false;
            _phase = Phase_Move;
            _alignCreepActive = false;
            _simpleAlignDoneMs = now;   // 停车重转冷却计时起点
            _simpleErrBigN = 0;
            vDes = 0.0;
            turnRate = 0.0;
            _simpleAlignOkN = 0;
            qInfo().noquote() << QStringLiteral("[LegS] 段%1 转正完成：残差 %2° 用时 %3s%4")
                .arg(_pathIdx + 1)
                .arg(err * kRad2Deg, 0, 'f', 1)
                .arg((now - _simpleAlignMs) / 1000.0, 0, 'f', 1)
                .arg(spinOut ? QStringLiteral("（累计已转 %1° 仍未对准，放行直行）")
                                  .arg(_simpleAlignAccumRad * kRad2Deg, 0, 'f', 0)
                             : (forceGo ? QStringLiteral("（超时放行）") : QString()));
            _simpleAlignMs = 0;
            _simpleAlignAccumRad = 0.0;
            if (_alignStartValid)
            {
                const double drift = std::hypot(localX - _alignStartX, localY - _alignStartY);
                if (drift >= 0.10)
                    qWarning().noquote() << QStringLiteral(
                        "[LegS] 段%1 对准期间平移 %2m（对准本应原地转；>0.3m 先查起转前进量与"
                        "腿足侧移，横距由直行段修正吸收）")
                        .arg(_pathIdx + 1).arg(drift, 0, 'f', 2);
            }
            _alignStartValid = false;
        }
        else if (timeout)
        {
            _simpleAlignMs = now;   // 残差 >10°：不放行，重新计时继续转
            qWarning().noquote() << QStringLiteral(
                "[LegS] 转正超时但残差 %1°（>10°）：继续对准").arg(err * kRad2Deg, 0, 'f', 1);
        }

        // 【硬止损】对准累计超过 20s 还没转正：不许再往前蹭。
        // 起转阶段会刻意给 0.45m/s 和 0.35rad/s，如果狗是真的转不动
        // （被卡住/腿坏了），不设上限就会一路往前跑出去。
        if (_legNeedAlign && (now - _simpleAlignBeginMs) > 20000)
        {
            vDes = 0.0;
            turnRate = 0.0;
            if ((now - _simpleKickMs) > 2000)
            {
                _simpleKickMs = now;
                qWarning().noquote() << QStringLiteral(
                    "[LegS] 段%1 对准累计 %2s 仍未转正（残差 %3°）：停车等待，不再前进")
                    .arg(_pathIdx + 1)
                    .arg((now - _simpleAlignBeginMs) / 1000.0, 0, 'f', 0)
                    .arg(err * kRad2Deg, 0, 'f', 1);
            }
        }
        return;
    }

    // ---------- ② 直行：只锁段方向 ----------
    _alignCreepActive = false;
    _phase = Phase_Move;

    // ============================================================
    // 【收油曲线 · 2026-12-04 18:51 现场】
    // 原来"最后 1.5m 线性收到 0.70"在 1.5m 处仍给 1.5m/s，根本刹不住：
    // 18:51:07 判到达时差分剩 0.39m、真值还有 1.20m，狗以 1.4m/s 又走了 3m，
    // 冲出终点 2.4m。改成物理刹车曲线 v = √(2·a·(d−0.30))，a=1.0m/s²：
    //   1.5m→1.55  1.0m→1.18  0.6m→0.77  0.4m→0.45  0.30m→0
    // 到点那一刻速度已经很低，滑行只剩 0.2~0.3m。
    // 【12-04 17:28 校准】到点残差实测 0.195~0.399m（都在半径内、没有过冲），
    // 说明这条曲线偏保守：a 从 1.0 提到 1.5，1.5m 内才明显收油，
    // 10m 段省掉约 1s。若出现冲过终点，先把它调回 1.0。
        // 多段路径按"到终点"的距离收油（同 distJudge 的口径），不在中间点停车。
        // 【2026-12-22 17:47 现场 · a 1.5 → 0.9】末段只有 0.81m 时，原曲线还允许
        // 1.2m/s（d=0.51 → √(2·1.5·0.51)=1.24），而实测速度是 1.44m/s（见 FullStickMps），
        // 0.30m 到达半径根本进不去 —— 17:47:34 就是"掠过末点：最近 0.63m"收场。
        // a=0.9：同样 0.81m 处只给 0.96m/s，1.2m 处 1.34 → 更早收油，末段不再冲过去。
        // ============================================================
        double v = _maxSpeed;
        double dToEnd = dist;
        {
            if (_pathMode && !_path.isEmpty())
                dToEnd = std::hypot(_path.last().x() - localX, _path.last().y() - localY);
        // 【2026-12-11 现场】收油零点原来硬编码 0.30m，而补段任务的到达半径是 0.10m：
        // 于是狗在 0.30~0.43m 区间仍按 √(2ad) 给 0.6m/s，配上 60° 航向偏差就是
        // 半径 0.7m 的圈 —— 绕着目标转，永远进不了 0.10m（19:08:25 那 30 秒）。
        // 现在零点跟着本段自己的到达半径走：进半径之前一定先把速度收到 0。
        const double stopM = qMax(0.05, _arriveRadius);
        const double d = qMax(0.0, dToEnd - stopM);
        v = qMin(_maxSpeed, std::sqrt(2.0 * 0.9 * d));
        if (dToEnd < stopM)
            v = 0.0;
    }

    // ============================================================
    // 【拐角限速 · 边走边转】路径中点的拐角不是终点，上面的收油曲线按"到终点"算，
    // 不作用于它，于是狗会以 1.4m/s 冲进直角弯：边走边转时半径 = v/ω，
    // 1.4 ÷ 0.7 ≈ 2m，切角 2m。这里离当前航点 CornerSlowDist 内、
    // 且下一步要拐 > CornerSlowDeg 就压到 CornerSlowSpeed：
    // 0.45 ÷ 0.7 ≈ 0.64m 半径，切角约 0.6m，还在 1m 口径内。
    // ============================================================
    if (_pathMode && (_pathIdx + 1) < _path.size() && dist < _params.cornerSlowDistM)
    {
        const QPointF &nxt = _path.at(_pathIdx + 1);
        const double d2x = nxt.x() - _targetX;
        const double d2y = nxt.y() - _targetY;
        if (std::hypot(d2x, d2y) > 1e-6)
        {
            const double turnAng = std::fabs(radStd(std::atan2(d2y, d2x) - _legHeading));
            if (turnAng > _params.cornerSlowRad)
                v = qMin(v, _params.cornerSlowMps);
        }
    }

    // ============================================================
    // 【满杆实测地速 · 诊断】12-04 17:28 这跑：vDes=2.00、forwardJoy 已经打满 1.0，
    // 差分实测地速只有 1.30~1.44m/s —— 终端这边再没有可加的余量了。
    // FullStickMps=1.8 是标称值，狗端满杆到底给多少必须实测，这里 3s 打一条。
    // ============================================================
    if (v >= (0.98 * _maxSpeed) && _maxSpeed > 0.2 && (now - _simpleSatMs) > 3000)
    {
        _simpleSatMs = now;
        qInfo().noquote() << QStringLiteral(
            "[LegS] 满杆实测 %1m/s（请求 %2m/s，标称满杆 %3m/s，摇杆 %4）")
            .arg(std::fabs(_vMeasMps), 0, 'f', 2)
            .arg(v, 0, 'f', 2)
            .arg(_params.fullStickMps, 0, 'f', 2)
            .arg(qMin(1.0, v / qMax(0.2, _params.fullStickMps)), 0, 'f', 2);
    }

    // 航向：同一套刹车曲线，上限 0.35（≈20°/s）——高速 walk 步态狗自己会转
    // （现场实测 ≈20°/s），上限压太低就压不住自旋，只能"偏 20°→停车重对准"，
    // 又变成小碎步。小偏差时曲线自己给低转速，不会来回摆。
    // 这是"单位增益阻尼"(SpinDampK=1.0)的反面：那个把闭环平衡点推到
    // |err|≈20~25°（1.2·err = 1.0·yawRate 才有输出），狗只能"偏到 25° 才转"，
    // 日志里 yaw 每秒 ±30° 就是这么来的。这里 1° 偏差也会给 1° 的修正。
    const double aerr = std::fabs(err);
    double want = std::sqrt(2.0 * 0.15 * aerr);
    want = qMin(want, _params.moveTurnCapRad);
    if (aerr > (3.0 * PI / 180.0))
        want = qMax(want, 0.06);
    if (aerr < (6.0 * PI / 180.0))
        want = qMin(want, 0.10);            // 小偏差只轻修，别把噪声换成舵量
    double tr = (err >= 0.0) ? want : -want;
    // 【2026-12-22】阻尼项：用航迹角反馈时，_simpleRateF（体轴转速）里 90% 是
    // 步态摆动，再按 0.30 减下去等于又把摆动灌回舵量，所以降到 0.10 只压真实转动。
    tr -= (courseFb ? 0.10 : 0.30) * _simpleRateF;   // 压掉左右摆
    tr = clamp(tr, -_params.moveTurnCapRad * 1.15, _params.moveTurnCapRad * 1.15);
    // 死区 3°：航向真值 1Hz、步态摆动 ±6°，再往下修就是在追噪声
    if (aerr < (3.0 * PI / 180.0))
        tr = 0.0;

    // ============================================================
    // 【2026-12-23 17:32 现场 · 直行舵量斜坡】上面 want 曲线在 3° 小偏差处
    // 就有 0.125 的舵量（√(2·0.15·θ)），是"刹车曲线"的固有高增益。
    // 只要反馈量还剩一点步态摆动，这条高增益就会把舵量在 ±0.1~0.26 之间
    // 每秒甩一次，机身看着就是"左扭右扭、越修越扭"——舵量不能比摆动更快。
    // 这里给直行舵加 0.012/帧（20Hz → 0.24/s）的斜坡：打满 0.26 要 1.1s，
    // 慢过步态周期，摆动进不了舵量。对准段（上面 _legNeedAlign 分支）不受影响，
    // 原地转正照样满舵。
    // ============================================================
    {
        const double slewStep = 0.012;
        if (tr > _simpleTrOut + slewStep)
            tr = _simpleTrOut + slewStep;
        else if (tr < _simpleTrOut - slewStep)
            tr = _simpleTrOut - slewStep;
        _simpleTrOut = tr;
    }

    // 【停车重转判据 2026-12-04】门限由 Nav/MoveTurnStopDeg 决定（默认 35°），
    // 且要求连续 3 拍都在门限外、距上次转正完成已过 4s 才允许停。
    // 想"边走边转"就把门限放到 >90°：直角弯不再停车，只有接近掉头才停。
    const bool bigErr = std::fabs(errBody) > _params.moveTurnStopRad;
    if (bigErr)
        ++_simpleErrBigN;
    else
        _simpleErrBigN = 0;
    const bool cooldownOk = (_simpleAlignDoneMs == 0)
                            || ((now - _simpleAlignDoneMs) > 4000);
    if (bigErr && _simpleErrBigN >= 3 && cooldownOk)
    {
        _legNeedAlign = true;
        _simpleAlignMs = 0;
        _simpleAlignLogged = false;
        _simpleAlignOkN = 0;
        _simpleErrBigN = 0;
        vDes = 0.0;
        turnRate = 0.0;
        _simpleTrOut = 0.0;     // 停车了：斜坡归零，重启后从零爬
        qWarning().noquote() << QStringLiteral(
            "[LegS] 航向偏差 %1° 连续 3 拍 > %2°：停车转正（不走弧线）")
            .arg(errBody * kRad2Deg, 0, 'f', 1)
            .arg(_params.moveTurnStopRad * kRad2Deg, 0, 'f', 1);
        return;
    }
    if (std::fabs(errBody) > (15.0 * PI / 180.0))
        v = qMin(v, qMax(0.30, _params.cornerSlowMps));   // 大偏差：限速边走边收

    // 【2026-12-11 现场】离目标 0.6m 内、航向还差 20° 以上时只准小步走。
    // 原来这一段仍给 0.6m/s + 满舵，半径 = v/ω ≈ 0.7m，就是"快到目标点原地转好几圈"
    // （19:08:25.872 实测 vx=0.64、yawRate=-40.6°/s）。0.12m/s 配 0.85rad/s，
    // 半径≈0.14m，一次就能进 0.18m 的补段半径。
    if ((dToEnd < 0.60) && (aerr > (20.0 * PI / 180.0)))
        v = qMin(v, 0.12);

    vDes = qMax(0.0, v);
    turnRate = tr;

    // 1Hz 诊断：段方向 / 偏差 / 横距（只用于验收，不参与控制）
    if ((now - _simpleLogMs) >= 1000)
    {
        _simpleLogMs = now;
        qInfo().noquote() << QStringLiteral(
            "[LegS] 段%1/%2 段方向%3° 航向偏差%4° 横距%5m 剩余%6m vDes=%7 turn=%8 gyro=%9°/s β=%10° fb=%11 航迹角=%12°")
            .arg(_pathIdx + 1).arg(_path.size())
            .arg(_legHeading * kRad2Deg, 0, 'f', 1)
            .arg(err * kRad2Deg, 0, 'f', 1)
            .arg(cteNow, 0, 'f', 2)
            .arg(dist, 0, 'f', 2)
            .arg(vDes, 0, 'f', 2)
            .arg(turnRate, 0, 'f', 3)
            .arg(_simpleRateF * kRad2Deg, 0, 'f', 1)
            .arg(_legSlip * kRad2Deg, 0, 'f', 1)
            .arg(courseFb ? QStringLiteral("C") : QStringLiteral("B"))
            .arg(_legCourseValid ? _legCourse * kRad2Deg : 0.0, 0, 'f', 1);
    }
}

void Navigator::updateLeg(double localX, double localY, double yaw, double yawRate,
                          double dist, double &vDes, double &turnRate, qint64 now)
{
    if (_params.steeringMode == Steering_SimpleLeg)
    {
        updateLegSimple(localX, localY, yaw, yawRate, dist, vDes, turnRate, now);
        return;
    }

    if (!_legInit)
        beginLeg(localX, localY, yaw);

    // ---------- ⓪ 航向驯服 ----------
    // 控制律不用会跳的绝对航向：_legCtlYaw 单拍最多走 10°（20Hz 下 200°/s 上限，
    // 远高于物理可能的转向速度，只挡数据跳变）；角速度用狗体陀螺（见下方）。
    if (!_legCtlYawValid)
    {
        _legCtlYaw = yaw;
        _legCtlYawValid = true;
        _legYawPrevMs = now;
    }
    double rawStep = radStd(yaw - _legCtlYaw);
    const double kSlewStep = 10.0 * PI / 180.0;
    rawStep = clamp(rawStep, -kSlewStep, kSlewStep);
    _legCtlYaw = radStd(_legCtlYaw + rawStep);
    {
        // 【角速度估计 2026-12-03 定案】控制律的 D 项与"停转判定"一律用狗体陀螺
        // （状态包 yawRate），不再用"逐拍航向差分"。
        // 17:43:01 现场实测同一时刻两个来源：派生值 -87.1°/s（一次 35ms 的密拍 +
        // rawStep 被 10° 钳位，除出 -282°/s 再低通），状态包 34.2°/s。D 项被
        // -87 顶成 +0.61 舵量，狗从 11° 一路过冲到 -26°，再花 3s 转回来 ——
        // 16:42:57 的 120° 对准共 6.3s，其中 4s 全耗在这个过冲/回摆里。
        // 派生值还有个致命弱点：航向是"差分延迟校核后的值"，1s 前的差分航向
        // 落下来时会把 yaw 往回拉 10°，派生角速度立刻反号，D 项跟着反打。
        // 陀螺没有这些问题（物理量、同拍、不分快慢拍），只在它明显为 0 时才认为停转。
        const double gyro = yawRate;
        const double dtA = (now - _legYawPrevMs) / 1000.0;
        if (std::fabs(gyro) > (0.3 * PI / 180.0))
        {
            _legYawRateEst = (std::fabs(_legYawRateEst) <= 1e-6)
                                 ? gyro
                                 : (0.5 * _legYawRateEst + 0.5 * gyro);
        }
        else if (dtA >= 0.08 && dtA < 0.5
                 && std::fabs(_legYawRateEst) <= (3.0 * PI / 180.0))
        {
            // 陀螺基本为 0 时只接受"小到能信"的派生值，且夹到物理上限，
            // 用来把收敛尾巴上的残余角速度抹平（不会把跳变放大成舵量）
            const double rDer = clamp(rawStep / dtA,
                                      -70.0 * PI / 180.0, 70.0 * PI / 180.0);
            _legYawRateEst = 0.6 * _legYawRateEst + 0.4 * rDer;
        }
        else if (std::fabs(gyro) <= (0.3 * PI / 180.0))
        {
            _legYawRateEst = 0.7 * _legYawRateEst;   // 陀螺说没转：往 0 收
        }
        _legYawPrevMs = now;
    }

    // ---------- ① 段首原地对准 ----------
    if (_legNeedAlign)
    {
        // 体轴目标 = 段方向 − β。β 是"体轴朝对了、实际却走歪"的量，对准时就要
        // 预先偏 −β，否则每段起步先歪出去，再由横距修正慢慢拉回来。
        const double alignTgt = _legHeading
                                - (_params.legCrabComp ? _crabRad : 0.0);
        // 标记为 Align：主控的 isAligning() 会因此容忍差分短时断流
        _phase = Phase_Align;
        if (_legAlignMs == 0)
        {
            _legAlignMs = now;
            if (!_legAlignLogged)
            {
                _legAlignLogged = true;
                qInfo().noquote() << QStringLiteral(
                    "[Leg] 原地对准开始：偏差 %1°（容差 %2°，已扣偏航角β=%3°）")
                    .arg(radStd(alignTgt - yaw) * kRad2Deg, 0, 'f', 1)
                    .arg(_params.legAlignTolRad * kRad2Deg, 0, 'f', 1)
                    .arg(_crabRad * kRad2Deg, 0, 'f', 1);
            }
        }

        const double err    = radStd(alignTgt - _legCtlYaw);
        const double errRaw = radStd(alignTgt - yaw);          // 仅用于"是否到位"判定
        // 方向锁：反号必须持续 2 拍且反向偏差 >8° 才换向，否则视为过冲，只刹车
        // 门槛不能太高：航向测量跳变（步态冲击 20° 左右）会导致偏差瞬间反号，
        // 若门槛 20° + 3 拍，偏差回落时方向锁死不换向，errCtl=0 → 狗不转 → 永远对不准。
        //
        // 【死区修复】方向锁门槛(8°) > 对准容差(3°)，中间 5° 形成死区：
        //   过冲 5° + 停转 → 方向锁锁住(errCtl=0) → 不转向 → 永远停在容差外。
        // 修复：已停转(|yawRate|<3°/s)且偏差超容差时，立刻换向——都停稳了就不是
        // 过冲振荡，而是真的停在对侧，必须反方向修正才能进容差。
        const double absErr = std::fabs(err);
        const bool stopped = std::fabs(_legYawRateEst) < (3.0 * PI / 180.0);
        const int signNow = (err >= 0.0) ? 1 : -1;
        if (_legAlignSign == 0)
            _legAlignSign = signNow;
        if (signNow == _legAlignSign)
        {
            _legSignHoldN = 0;
        }
        else if ((++_legSignHoldN >= 2 && absErr > (8.0 * PI / 180.0))
                 || (stopped && absErr > _params.legAlignTolRad))
        {
            _legAlignSign = signNow;
            _legSignHoldN = 0;
        }
        // 只保留"锁定方向"的分量：反号时给 0（刹车），绝不瞬间反打
        const double errCtl = (_legAlignSign > 0) ? qMax(0.0, err) : qMin(0.0, err);

        // 腿足 forward=0 时不执行转向，必须保留最小前进量维持 walk 步态
        vDes = (_params.rotateCreepHoldFwd > 0.0)
                   ? _params.rotateCreepHoldFwd
                   : qMin(_params.rotateCreepFwd, 0.22);
        _alignCreepActive = true;

        // 角速度上限随剩余偏差收缩：>30° 用 45°/s，进容差前线性降到 10°/s
        const double absCtl = std::fabs(errCtl);
        const double band   = 30.0 * PI / 180.0;
        const double rateCap = 45.0 * PI / 180.0;
        double rateLim = (absCtl >= band) ? rateCap
                                          : (rateCap - (rateCap - 10.0 * PI / 180.0)
                                                        * (1.0 - absCtl / band));
        rateLim = qMin(rateLim, _params.maxTurnRate);
        if (rateLim < 0.0)
            rateLim = 0.0;

        double tr = clamp(_params.kpAlign * errCtl - _params.kdAlign * _legYawRateEst,
                          -rateLim, rateLim);
        // 起转补偿：静摩擦大，PD 算出的 0.05~0.1rad/s 推不动
        const double kickRate = _params.rotateKickJoy * _params.joyTurnScale;
        if (_params.rotateKickJoy > 0.0
            && absCtl > _params.rotateKickBandDeg * PI / 180.0
            && std::fabs(_legYawRateEst) < (25.0 * PI / 180.0)
            && std::fabs(tr) < kickRate)
        {
            tr = (errCtl >= 0.0 ? 1.0 : -1.0) * kickRate;
        }
        // 微动补偿：接近容差时 PD 输出可能低于转向死区，狗不转 → 永远对不准。
        // 偏差超过容差、且角速度几乎为 0 时，把舵量抬到死区以上，确保能微动。
        // 用死区×1.2，刚好能克服静摩擦，又不会过冲太多。
        if (absCtl > _params.legAlignTolRad
            && std::fabs(_legYawRateEst) < (5.0 * PI / 180.0)
            && std::fabs(tr) < _params.minAxisOutTurn * _params.joyTurnScale * 1.2
            && errCtl != 0.0)
        {
            tr = (errCtl > 0.0 ? 1.0 : -1.0)
                 * _params.minAxisOutTurn * _params.joyTurnScale * 1.2;
        }
        turnRate = tr;

        // 5Hz 对准过程日志：现场排查"转不动/来回摆"全靠这条
        if (now - _legDbgMs >= 200)
        {
            _legDbgMs = now;
            qInfo().noquote() << QStringLiteral(
                "[LegAlign] 段%1 偏差%2°(原始%3°) 角速度%4°/s 舵量%5 方向锁%6 "
                "限速率%7°/s vDes=%8")
                .arg(_pathIdx + 1)
                .arg(err * kRad2Deg, 0, 'f', 1)
                .arg(errRaw * kRad2Deg, 0, 'f', 1)
                .arg(_legYawRateEst * kRad2Deg, 0, 'f', 1)
                .arg(tr, 0, 'f', 3)
                .arg(_legAlignSign > 0 ? QStringLiteral("+") : QStringLiteral("-"))
                .arg(rateLim * kRad2Deg, 0, 'f', 1)
                .arg(vDes, 0, 'f', 2);
        }

        // 到位：真实剩余角进容差且基本停转（否则惯性会带过去）
        const bool inTol = std::fabs(errRaw) <= _params.legAlignTolRad;
        const bool calm = std::fabs(_legYawRateEst) <= (8.0 * PI / 180.0);
        const bool timeout = (_params.alignStartTimeoutMs > 0)
                             && ((now - _legAlignMs) > _params.alignStartTimeoutMs);
        // 超时不无条件放行：残差 >25° 继续对准，由服务端任务超时兜底
        const bool allowTimeout = timeout
                                  && (std::fabs(errRaw) <= (25.0 * PI / 180.0));
        if (timeout && !allowTimeout)
        {
            _legAlignMs = now;     // 重置计时，继续对准
            _legAlignLogged = false;
            qWarning().noquote() << QStringLiteral(
                "[Leg] 对准超时但残差仍有 %1°（>25°）：不放行，继续原地对准")
                .arg(errRaw * kRad2Deg, 0, 'f', 1);
        }
        else if ((inTol && calm) || allowTimeout)
        {
            _legNeedAlign = false;
            _phase = Phase_Move;
            _alignCreepActive = false;
            vDes = 0.0;
            turnRate = 0.0;
            qInfo().noquote() << QStringLiteral(
                "[Leg] 对准完成：残差 %1°（容差 %2°）用时 %3s%4")
                .arg(errRaw * kRad2Deg, 0, 'f', 1)
                .arg(_params.legAlignTolRad * kRad2Deg, 0, 'f', 1)
                .arg((now - _legAlignMs) / 1000.0, 0, 'f', 1)
                .arg(allowTimeout ? QStringLiteral("（超时放行）") : QString());
            _legAlignMs = 0;
        }
        return;
    }

    // ---------- ② 直行 ----------
    _alignCreepActive = false;
    _phase = Phase_Move;

    // 速度：开环直给下发值，只在"需要减速"的航点前收油。
    // 需要减速 = 终点，或下一段要转超过 25°（直角弯必须减，近似直线的折点不减，
    // 否则每 2m 收一次油，看起来就是一卡一卡，也不满足"走起来后速度与下发一致"）。
    bool needSlow = true;
    if (_pathMode && (_pathIdx + 1) < _path.size())
    {
        const double ex = _path.at(_pathIdx + 1).x() - _targetX;
        const double ey = _path.at(_pathIdx + 1).y() - _targetY;
        if (std::hypot(ex, ey) > 0.20)
        {
            const double turn = std::fabs(radStd(navBearing(ey, ex) - _legHeading));
            needSlow = (turn > (25.0 * PI / 180.0));
        }
    }
    vDes = _maxSpeed;
    // 【2026-12-04 密集路径限速】UIEDC 下发的点间距只有 0.5~1.1m（18:43 那跑：
    // 1.95/1.03/0.50/1.08/2.94m）。满杆 1.4m/s 时 1 秒冲过一段，而 30° 的折角
    // 在 1m 内需要 40~50°/s 转向，狗实测只有 20~30°/s —— 物理上跟不上，于是
    // 每段都被"越过换点"吃掉（0.5m 的段还没有 0.80m 的过点门限大，进段即算过点），
    // 5 个点被抹成一条直线，横距从 1.06 涨到 3.85m。
    // 口径：每段至少给它 1.8s 走完，短段自然降到 0.45~0.8m/s，转弯来得及。
    const double legLenM = std::hypot(_targetX - _legStartX, _targetY - _legStartY);
    if (legLenM > 0.20)
        vDes = qMin(vDes, qMax(0.45, legLenM / 1.8));
    if (needSlow && _params.legNearSlowM > 0.05 && dist < _params.legNearSlowM)
    {
        const double k = clamp(dist / _params.legNearSlowM, 0.0, 1.0);
        vDes = _params.legNearSpeedMps + (_maxSpeed - _params.legNearSpeedMps) * k;
    }
    if (vDes < 0.0)
        vDes = 0.0;

    // ============================================================
    // 航向安全阀（2026-12-02 现场日志）
    // 满杆 vDes=2.0 时狗体步态自旋 35~58°/s，转向打满也压不住，航向偏差
    // 从 -1° 一路跑到 -65.5°，越走越歪（17:24:04~06 连续 12 拍）。
    // 口径：航向没跟上就不许按巡航速度跑
    //   |偏差| > 25° → 停走、回对准段
    //   |偏差| > 12° → 压到爬行速度，等航向回收
    // 正常直行（偏差 <5°）不触发，不影响巡航速度与下发值一致。
    // ============================================================
    const double hdgErrAbs = std::fabs(radStd(_legHeading - _legCtlYaw));
    if (hdgErrAbs > (25.0 * PI / 180.0))
    {
        qWarning().noquote() << QStringLiteral(
            "[Leg] 航向偏差 %1° 超过 25°：停车重新对准（本拍 vDes=%2 不执行）")
            .arg(hdgErrAbs * kRad2Deg, 0, 'f', 1)
            .arg(vDes, 0, 'f', 2);
        _legNeedAlign = true;
        _legAlignMs = 0;
        _legAlignSign = 0;
        _legSignHoldN = 0;
        _legAlignLogged = false;
        vDes = 0.0;
        turnRate = 0.0;
        return;
    }
    if (hdgErrAbs > (12.0 * PI / 180.0))
        vDes = qMin(vDes, 0.40);

    // 横距：当前位置到「段起点 → 目标点」直线的有符号垂距，正值 = 狗在段线右侧
    // （本地系 x=东、y=南，航向顺时针为正，θ+90° 指向狗体右侧）
    const double sx = _targetX - _legStartX;
    const double sy = _targetY - _legStartY;
    const double segLen = std::hypot(sx, sy);
    double cte = 0.0;
    if (segLen > 0.30)
    {
        cte = ((localX - _legStartX) * (-sy) + (localY - _legStartY) * sx) / segLen;
        cte = clamp(cte, -_params.cteMaxM, _params.cteMaxM);
    }

    // 横距 → 期望航向修偏角：狗在右侧要左转（航向减小），所以取负。
    // 用 atan2(横距, v) 归一化：速度越快，同样的横距只需要更小的修偏角。
    double cteAng = clamp(-_params.legCteGain * std::atan2(cte, qMax(vDes, 0.30)),
                          -_params.legCteMaxRad, _params.legCteMaxRad);

    // ---- 横距积分：吃掉"持续侧偏"的稳态误差 ----
    // 纯 P 对常值侧偏（步态不对称、地面横坡）只能压到一个固定偏差上，路径会
    // 一直贴着一条偏移线走（这正是"每段重新对准还是歪"的另一半原因）。
    // 只在 |横距|≤3m 时积分（大偏差先靠 P 拉回，避免饱和），限幅 ±2°。
    if (_params.legCteKi > 0.0 && std::fabs(cte) < 3.0)
    {
        const qint64 dtI = (_cteIntMs > 0) ? (now - _cteIntMs) : 0;
        if (dtI > 0 && dtI < 1000)
            _cteIntRad = clamp(_cteIntRad - _params.legCteKi * cte * (dtI / 1000.0),
                               -_params.legCteIntMaxRad, _params.legCteIntMaxRad);
    }
    _cteIntMs = now;
    // P+积分 合计限幅到 LegCteMaxDeg(=5°)：修正量本身不突破验收的 ±5°
    // （β 是物理偏航角，单独前馈，不计入修正量）
    const double cteCorr = clamp(cteAng + _cteIntRad,
                                 -_params.legCteMaxRad, _params.legCteMaxRad);
    // 体轴目标 = 段方向 + 横距修正 − 偏航角β：前两项让"路径"对，
    // 最后一项让"实际前进方向"也对（β≠0 时体轴必须故意偏一点才能走直）。
    const double yawErr = radStd(_legHeading + cteCorr
                                 - (_params.legCrabComp ? _crabRad : 0.0)
                                 - _legCtlYaw);
    // 航向 P 项；角速度阻尼由外层 spinDampK（-K·yawRate）统一提供
    double tr = _params.kpHoldYaw * yawErr;
    tr = clamp(tr, -_params.legYawHoldMaxTurnRate, _params.legYawHoldMaxTurnRate);
    // 小误差死区：避免航向噪声来回打舵（±1.5° 以内不动）
    if (std::fabs(yawErr) < (1.5 * PI / 180.0))
        tr = 0.0;
    turnRate = tr;

    // 5Hz 诊断
    if (now - _legDbgMs >= 200)
    {
        _legDbgMs = now;
        qInfo().noquote() << QStringLiteral(
            "[LegDbg] 段%1/%2 控制误差%3° 航向偏差%4° 横距%5m 修偏角%6° 偏航角β%7° "
            "段方向%8° 剩余%9m vDes=%10 fwd=%11 turn=%12 yawRate=%13°/s")
            .arg(_pathIdx + 1).arg(_path.size())
            .arg(yawErr * kRad2Deg, 0, 'f', 1)
            .arg(radStd(_legHeading - _legCtlYaw) * kRad2Deg, 0, 'f', 1)
            .arg(cte, 0, 'f', 2)
            .arg(cteCorr * kRad2Deg, 0, 'f', 1)
            .arg(_crabRad * kRad2Deg, 0, 'f', 1)
            .arg(_legHeading * kRad2Deg, 0, 'f', 1)
            .arg(dist, 0, 'f', 2)
            .arg(vDes, 0, 'f', 2)
            .arg(_lastFwdJoy, 0, 'f', 3)
            .arg(_lastTurnJoy, 0, 'f', 3)
            .arg(yawRate * kRad2Deg, 0, 'f', 1);
    }

    // 1Hz 验收指标：横向误差(到当前段线)、路径误差(到整条折线)、航向误差(体轴 vs 段方向)
    // 三条直接对应验收口径，现场只看这一行就知道有没有达标。
    if (now - _accLogMs >= 1000)
    {
        _accLogMs = now;
        const double latErr = std::fabs(cte);
        const double pathErr = pathDeviation(localX, localY);
        const double hdgErrDeg = std::fabs(radStd(_legHeading - yaw)) * kRad2Deg;
        const bool ok = (latErr <= 1.0) && (pathErr <= 1.0) && (hdgErrDeg <= 5.0);
        qInfo().noquote() << QStringLiteral(
            "[Acc] 段%1/%2 横向误差=%3m(≤1) 路径误差=%4m(≤1) 航向误差=%5°(≤5) %6")
            .arg(_pathIdx + 1).arg(_path.size())
            .arg(latErr, 0, 'f', 2)
            .arg(pathErr, 0, 'f', 2)
            .arg(hdgErrDeg, 0, 'f', 1)
            .arg(ok ? QStringLiteral("达标") : QStringLiteral("超限"));
    }
}

void Navigator::start(quint32 taskId, double localX, double localY,
                      double maxSpeed, double arriveRadius, qint64 timeoutMs)
{
    _taskId = taskId;
    // 点对点任务：清掉整段路径状态，避免沿用上一条路径的航点下标
    _pathMode = false;
    _path.clear();
    _pathIdx = 0;
    _pathTurnAlign = false;
    _pathTurnAlignMs = 0;
    _pathTrimPending = false;
    // 实测地速历史随任务清零：上一任务的位置点不能拿来算本任务的地速
    _vSampleValid = false;
    _vMeasMps = 0.0;
    _targetX = localX;
    _targetY = localY;
    // 速度/到达半径：采用调用方传入的服务端下发值；
    // 传 0 表示服务端没给，回落终端配置默认值。
    // 【2026-11-27 口径变更】Nav/MaxLinearSpeed=0 → 不钳，服务端要 2m/s 就按 2m/s；
    // 非 0 时才作为第二道安全上限。两条都为空时兜底 1.0，避免 _maxSpeed=0 导致不动。
    _maxSpeed = (maxSpeed > 0.0) ? maxSpeed : _params.maxLinearSpeed;
    if (_params.maxLinearSpeed > 0.0 && _maxSpeed > _params.maxLinearSpeed)
        _maxSpeed = _params.maxLinearSpeed;
    if (_maxSpeed <= 0.0)
        _maxSpeed = 1.0;
    _arriveRadius = (arriveRadius > 0.0) ? arriveRadius : _params.arriveRadiusDefault;
    // 【到即停 · 2026-12-10】停车半径 = 到达半径，不再向 0.15m 贴点。
    // 依据：服务端判点口径是 1m（日志"按 1m 判点"），终端把服务端值钳到
    // Nav/ArriveRadiusMax(0.30) 后，在 0.30m 处停车、静稳后上报，实际落点
    // 0.33~0.40m，仍满足"末点到点误差 ≤0.40m"的验收口径，余量还有 0.6m。
    // 省掉的是原来 0.40→0.15 那段 0.12m/s 的 creep 贴点，每段约 1.5~2s；
    // 同时也让"逼近环"分支（arriveStopRadius < arriveRadius 才进）不再触发，
    // 那条分支正是 12-09 现场卡 47s 的地方，现在正常任务根本走不到。
    _arriveStopRadius = _arriveRadius;
    _approachMs = 0;
    _timeoutMs = timeoutMs;
    _startMs = QDateTime::currentMSecsSinceEpoch();
    _remainingDist = 0;
    _startDist = 0.0;
    _escapeSinceMs = 0;
    _lastWasRotate = false;     // 位置任务：到点复核要按目标点算残差（startPath 也走这里）
    _softArrivedReported = false;
    // 新任务不许继承上一段的接近速度/前瞻量：跨任务时 dist 会突然变大，
    // 残留的 _closeV 会算出一个假前瞻，让新任务一开局就判到点。
    _closeV = 0.0;
    _prevDistValid = false;
    _prevDistMs = 0;
    _alignKickMs = 0;
    _alignNoMoveMs = 0;
    _alignStallMs = 0;
    _alignStallLogMs = 0;
    // 状态机收敛：新任务抢占时统一重置平滑器缓存，避免上一任务的
    // 加减速状态残留到新方向上（典型 bug：反向大转向瞬间速度仍沿旧方向）
    _vDesPrev = 0.0;
    _lastUpdateMs = 0;
    // 摇杆增益：首次启动用配置值作初值，之后跨任务保留学到的值（平台属性）
    if (!_joyGainInit)
    {
        _joyGain = _params.joyLinearScale > 1e-3 ? _params.joyLinearScale : 1.0;
        _joyGainInit = true;
    }
    _lastFwdJoy = 0.0;
    _turnDirLock = 0;
    // 新任务不沿用上一段的位置/航向连续性状态：首帧只建立基准，不做穿越/跳变判定
    _prevPosValid = false;
    _navYawValid = false;
    _navYawLastMs = 0;
    _stuckSinceMs = 0;
    _stuckAlign = false;
    // ============================================================
    // 【补段 0ms 自灭 · 2026-12-09 现场】到点复核补段走的也是 start()：上一段的
    // _legInit 还是 true，第一拍跳过 beginLeg，直接拿上一段的 _legMinDist（0.76m）
    // 和新距离（1.46m）比，"掠过末点"判据当场命中 → 补段一步没走就硬结束，
    // 两次配额 200ms 烧光、上报失败，服务端停车重排白等 10s。
    // 这里把段状态复位成"未进段"，下一拍由 beginLeg 用当前位姿重新锁段。
    // ============================================================
    _legInit = false;
    _legMinDist = 1e9;
    _legPassFixN = 0;
    _latGuardSinceMs = 0;   // 横距硬门：新任务重新计数
    _latGuardFixN = 0;
    _legNeedAlign = _params.pathLegMode;
    _legAlignMs = 0;
    _legAlignLogged = false;
    _legCtlYawValid = false;
    _arriveHoldMs = 0;
    _arriveQuietMs = 0;
    _phase = Phase_Align;  // 先对准
    _alignStartLogged = false;
    _alignDoneLogged = false;
    _alignCreepActive = false;
    qInfo() << "[Navigator] 启动任务" << taskId
            << QString("目标(%1, %2) 限速%3 到达半径%4 超时%5ms SpeedMode=%6 SteeringMode=%7")
               .arg(localX, 0, 'f', 2).arg(localY, 0, 'f', 2)
               .arg(_maxSpeed, 0, 'f', 2).arg(_arriveRadius, 0, 'f', 2)
               .arg(_timeoutMs).arg(_params.speedMode == SpeedMode_Cruise ? "Cruise" : "Profile")
               .arg(_params.steeringMode == Steering_PurePursuit
                     ? "PurePursuit"
                     : (_params.steeringMode == Steering_SimpleLeg ? "SimpleLeg"
                                                                   : "AlignThenGo"));
}

void Navigator::startRotate(quint32 taskId, double currentYaw, double angleRad,
                            bool absolute, double maxTurnRate,
                            double toleranceRad, qint64 timeoutMs)
{
    _taskId = taskId;
    _rotateAbsolute = absolute;
    _rotateTargetYaw = angleRad;
    _rotateDelta = angleRad;
    _rotateAccum = 0.0;
    _rotatePrevRawYaw = currentYaw;
    _rotDbgPrevYaw = currentYaw;
    // 跳变抑制的基准：新任务从"这一帧的原始 yaw"起算，不带上一任务的平滑状态
    _rotSmoothYaw = currentYaw;
    _rotSmoothValid = true;
    _rotLastMs = 0;
    _rotDirLock = 0;
    // 旋转任务不参与直行用的位置/航向连续判定
    _prevPosValid = false;
    _navYawValid = false;
    _navYawLastMs = 0;
    _rotateMaxTurnRate = maxTurnRate > 0.0
        ? qMin(maxTurnRate, _params.maxTurnRate) : _params.maxTurnRate;
    _rotateTolerance = toleranceRad > 0.0
        ? toleranceRad : _params.headingToleranceRad;
    // 服务端常把容差下发成 20°，现场 task15 差 17.28° 就判"到位"（8 毫秒完成）。
    // 单条旋转命令按上限钳到 3°，否则 rotateTo 基本等于什么都不做。
    {
        const double tolMax = _params.rotateToleranceMaxDeg * PI / 180.0;
        if (tolMax > 0.0 && _rotateTolerance > tolMax)
            _rotateTolerance = tolMax;
    }
    _timeoutMs = timeoutMs;
    _startMs = QDateTime::currentMSecsSinceEpoch();
    _remainingDist = 0.0;
    // 纯旋转不改 _targetX/_targetY（还是上一段路径的末点）。
    // 打上标记，让 MainController 的到点复核跳过位置残差：
    // 12-21 18:58 task2150159655 旋转 1.62° 到位，却被拿残留末点算出
    // 7.22m 残差，报成 MR_FAILED。
    _lastWasRotate = true;
    _vDesPrev = 0.0;
    _lastUpdateMs = 0;
    _lastFwdJoy = 0.0;
    _phase = Phase_Rotate;

    qInfo() << "[Navigator] 启动旋转任务" << taskId
            << (absolute ? "绝对目标yaw=" : "相对增量=")
            << angleRad * 180.0 / PI << "° 当前原始yaw=" << currentYaw * 180.0 / PI
            << "° 限速=" << _rotateMaxTurnRate << "rad/s 容差="
            << _rotateTolerance * 180.0 / PI << "° 超时=" << _timeoutMs << "ms";
}

void Navigator::updateRotation(double localYaw, double yawRate, qint64 now)
{
    // ============================================================
    // 【航向跳变抑制】—— 只作用于旋转，不改其他环节的 yaw 口径
    //
    // 现场 08:01 那批（差分已自动标定、turnJoy 满舵 1.000、单次可达 58°/s）：
    //   task 650  rawYaw 100.77 → 111.17 → 102.45 → 105.48 → 123.32
    //   task 653  rawYaw 127.87 → 103.12 → 80.38 → 127.93 → 78.52
    // 单帧跳 20~48°，物理上不可能（58°/s × 200ms ≈ 11.6°）。remaining 跟着乱跳，
    // P 项符号来回翻，狗就原地左右拧 —— 现场描述"只有狗头来回转"。
    //
    // 这里不丢帧（差分仍是真值来源），只是"这一帧的绝对值不可信 → 用上一帧
    // 可信值 + 陀螺增量预测"。旋转只有 3~10s，陀螺零偏(0.2°/s)带来的累计误差
    // 远小于 25° 的跳变噪声，末端容差 5° 足够盖住。
    // 门限 = max(12°, |yawRate|*dt*1.5 + 3°)，正常转 58°/s 时门限 ≈ 12.4°，不误伤。
    // ============================================================
    double yaw = localYaw;
    bool yawGated = false;
    if (_rotSmoothValid && _rotLastMs > 0)
    {
        const qint64 dtMs = now - _rotLastMs;
        if (dtMs > 0 && dtMs < 500)
        {
            const double dtSec = dtMs / 1000.0;
            const double predYaw = radStd(_rotSmoothYaw + yawRate * dtSec);
            const double stepAbs = std::fabs(radStd(localYaw - _rotSmoothYaw));
            const double gate = qMax(12.0 * PI / 180.0,
                                     std::fabs(yawRate) * dtSec * 1.5 + 3.0 * PI / 180.0);
            if (stepAbs > gate)
            {
                yaw = predYaw;
                yawGated = true;
            }
        }
    }
    _rotLastMs = now;
    _rotSmoothYaw = yaw;
    _rotSmoothValid = true;

    double remaining = 0.0;
    if (_rotateAbsolute)
    {
        remaining = radStd(_rotateTargetYaw - yaw);
        // ============================================================
        // 【±180° 方向锁】radStd 把误差归一化到 (-π, π]，目标恰好在对侧时
        // 剩余角会在 ±π 处翻符号，turnJoy 随之从 -1 跳到 +1，狗原地左右拧。
        // 与移动阶段 _turnDirLock 同一口径：|剩余|>170° 时锁定初始方向，
        // 并把剩余角连续展开，转到 |剩余|<90° 后解除。
        // ============================================================
        if (std::fabs(remaining) > 170.0 * PI / 180.0)
        {
            if (_rotDirLock == 0)
                _rotDirLock = (remaining > 0.0) ? 1 : -1;
        }
        else if (std::fabs(remaining) < 90.0 * PI / 180.0)
        {
            _rotDirLock = 0;
        }
        if (_rotDirLock > 0 && remaining < 0.0)
            remaining += 2.0 * PI;
        else if (_rotDirLock < 0 && remaining > 0.0)
            remaining -= 2.0 * PI;
    }
    else
    {
        _rotateAccum += radStd(yaw - _rotatePrevRawYaw);
        remaining = _rotateDelta - _rotateAccum;
    }
    _rotatePrevRawYaw = yaw;
    _remainingDist = 0.0;

    const QString modeText = _rotateAbsolute ? QStringLiteral("绝对旋转")
                                             : QStringLiteral("相对旋转");
    if (std::fabs(remaining) <= _rotateTolerance)
    {
        finishHard(DogProtocol::MR_ARRIVED,
                   QStringLiteral("%1到位，原始yaw=%2°，剩余角度=%3°")
                       .arg(modeText)
                       .arg(localYaw * kRad2Deg, 0, 'f', 2)
                       .arg(remaining * kRad2Deg, 0, 'f', 2));
        return;
    }

    if (_timeoutMs > 0 && (now - _startMs) > _timeoutMs)
    {
        finishHard(DogProtocol::MR_TIMEOUT,
                   QStringLiteral("%1超时 %2ms，原始yaw=%3°，剩余角度=%4°")
                       .arg(modeText).arg(_timeoutMs)
                       .arg(localYaw * kRad2Deg, 0, 'f', 2)
                       .arg(remaining * kRad2Deg, 0, 'f', 2));
        return;
    }

    // 【2026-11-29 停转预测】位姿反馈带 0.5~1.3s 滞后（差分 τ + 帧龄）。
    // 原地转 30°/s 时，"看到还差 10°"到真正停下之间已经又转过 15~40°，
    // 只按当前 remaining 给 P 项，结局只有两种：永远差一点蹭不进容差，
    // 或者停下时早就过冲。把 P 项的输入换成"预测剩余"：
    //     remainingPred = remaining − yawRate × lead
    // 接近目标时预测剩余先变负 → P 项自然反号 → 提前收舵/反舵制动；
    // 到位判据仍用真实 remaining（不提前报到达，避免把"还没到"判成"到了"）。
    // lead = Nav/RotateStopLeadSec（默认 0.30s；位姿若确认 1Hz 调到 0.8）。
    const double rotLeadSec = (_params.rotateStopLeadSec > 0.0)
                                  ? _params.rotateStopLeadSec : 0.0;
    const double remainingPred = radStd(remaining - yawRate * rotLeadSec);
    double turnRate = clamp(_params.kpAlign * remainingPred - _params.kdAlign * yawRate,
                            -_rotateMaxTurnRate, _rotateMaxTurnRate);
    if (std::fabs(remaining) < _params.alignSlowBandRad)
    {
        const double slowLimit = qMin(_rotateMaxTurnRate, _params.alignSlowMaxTurnRate);
        turnRate = clamp(turnRate, -slowLimit, slowLimit);
    }
    double turnJoy = clamp(turnRate / _params.rotateTurnScale, -1.0, 1.0);

    // ---- 起转补偿（腿足静摩擦）----
    // 现场 2026-11-25 13:40：剩余 8.4°、turnJoy 只有 0.06 连发数秒，rawYaw 只挪 5°，
    // 观感就是"转向不动"。腿足静止时 0.06 舵量推不动，必须给到 0.5 量级才起得来。
    // 条件：还剩一段角度（> rotateKickBandDeg）、狗还没转起来（|yawRate| < 25°/s）、
    //       当前舵量小于起转下限 → 抬到 rotateKickJoy。
    // 一旦转起来（yawRate 上来）就不再抬，交回 P+D 收尾，避免冲过容差反复摆。
    if (_params.rotateKickJoy > 0.0
        && std::fabs(remaining) > (_params.rotateKickBandDeg * PI / 180.0)
        && std::fabs(yawRate) < (25.0 * PI / 180.0)
        && std::fabs(turnJoy) < _params.rotateKickJoy)
    {
        turnJoy = (remaining >= 0.0 ? 1.0 : -1.0) * _params.rotateKickJoy;
    }

    // 旋转轴用转向死区（0.06 量级），不能用前进轴的 0.22 —— 0.22 会把小角度
    // 修正强行放大成 0.22 舵量，贴到容差带里就是来回摆。
    turnJoy = applyAxisDeadzoneTurn(turnJoy);

    if (_params.debugLog && now - _dbgLastMs >= 200)
    {
        _dbgLastMs = now;
        // 方向自检：最近一帧 rawYaw 的实际变化方向 vs 指令方向。
        // 现场 15:25:41 出现过 turnJoy=+1.000（要求航向增大）而 rawYaw 从 -167°
        // 一路减小到 -178° —— 要么轴符号反，要么狗正被另一个下发源（仿真器
        // SimDownlink 也用 1/2/3 的任务号发旋转）同时控制。留这一列用来区分这两者。
        const double rawDYaw = radStd(localYaw - _rotDbgPrevYaw) * kRad2Deg;
        _rotDbgPrevYaw = localYaw;
        const bool dirOk =
            (std::fabs(rawDYaw) < 0.5) ? true : (rawDYaw * turnJoy > 0.0);
        qInfo().noquote() << QStringLiteral(
            "[NvRot] task=%1 mode=%2 rawYaw=%3° command=%4° accum=%5° "
            "remaining=%6° yawRate=%7°/s turnJoy=%8 dYaw=%9° 方向%10%11")
            .arg(_taskId)
            .arg(modeText)
            .arg(localYaw * kRad2Deg, 0, 'f', 2)
            .arg((_rotateAbsolute ? _rotateTargetYaw : _rotateDelta) * kRad2Deg, 0, 'f', 2)
            .arg(_rotateAccum * kRad2Deg, 0, 'f', 2)
            .arg(remaining * kRad2Deg, 0, 'f', 2)
            .arg(yawRate * kRad2Deg, 0, 'f', 2)
            .arg(turnJoy, 0, 'f', 3)
            .arg(rawDYaw, 0, 'f', 2)
            .arg(dirOk ? QStringLiteral("一致") : QStringLiteral("【反了】"))
            .arg(yawGated
                     ? QStringLiteral(" 跳变抑制→用%1°").arg(yaw * kRad2Deg, 0, 'f', 2)
                     : QString());
    }

    // 原地旋转时前进量给一个微量 creep，别给 0：现场实测 forward=0、turn=0.727
    // 连发 20 秒，狗只转了不到 1°（15:05:17→15:05:23），而同参数前一段 6 秒转了
    // 53.8°。狗端在"只有转向轴有值"时容易不进 walk / 停在下限步态，
    // 给 0.05 的前进量让它保持 walk。
    // 分档：起转用 rotateCreepFwd(0.25) 保证进 walk；陀螺角速度已经起来后
    // 收到 rotateCreepHoldFwd(0.22，仍高于 SetRemote 的 0.2 丢弃门限)，
    // 减少"转起来还在满速往前走"造成的位移（转 90° 会走 0.6m+）。
    const double creep =
        (std::fabs(yawRate) > (20.0 * PI / 180.0))
            ? qMin(_params.rotateCreepFwd, _params.rotateCreepHoldFwd)
            : _params.rotateCreepFwd;
    emit remoteCommand(creep, turnJoy);
}

void Navigator::cancel()
{
    abortWithReason(QStringLiteral("任务被取消"));
}

void Navigator::abortWithReason(const QString &reason)
{
    if (_phase == Phase_Idle)
        return;
    finishHard(DogProtocol::MR_FAILED, reason);
}

QVector<QPointF> Navigator::getPath()
{
    return _path;
}

// ============================================================
// 【航向不可信 → 限速】由 RtkPoseTracker 的持续航向不一致判据驱动。
// 只在边沿打日志（每 1s 一次的判据那边已经限流，这里再限一道避免刷屏）。
// 12-21 17:49 现场：09.73s 差分与里程计航向就差 37.2°，当时只有一句 W，
// 没有任何动作；狗随后 2 秒偏出 2.7m 撞障碍。这里把"航向对不上"变成动作。
// ============================================================
void Navigator::setYawSuspect(bool on)
{
    if (_yawSuspect == on)
        return;
    _yawSuspect = on;
    if (on)
    {
        qWarning().noquote() << QStringLiteral(
            "[Nav] 航向不可信（差分/里程计持续不一致）：现实速度压到 0.50m/s，"
            "转向照旧；恢复后自动放行");
    }
    else
    {
        qInfo().noquote() << QStringLiteral(
            "[Nav] 航向恢复一致：速度限制解除");
    }
}

// ============================================================
// 【失败冷却】上次"偏离目标过远/失败停车"之后 kAbortCooldownMs 内，
// 同一末点（≤tolM）的重发一律拒绝。
// 现场链条（12-08 17:25:16 → 17:25:19）：task3 偏离 21m 硬停车，
// 1s 后服务端发 task4（末点相同）→ 起步 → 用户 Ctrl-C。
// 冷却时长取 8s：够服务端把上一任务判完、也够现场人看清"它停了"。
// ============================================================
namespace { const qint64 kAbortCooldownMs = 8000; }

bool Navigator::abortCooldown(const QPointF &goal, qint64 nowMs, double tolM) const
{
    if (_abortMs <= 0)
        return false;
    if (nowMs - _abortMs > kAbortCooldownMs)
        return false;
    return std::hypot(goal.x() - _abortGoal.x(), goal.y() - _abortGoal.y()) <= tolM;
}

void Navigator::finishHard(DogProtocol::MoveResult result, const QString &message)
{
    const quint32 taskId = _taskId;
    const double remain = _remainingDist;
    _phase = Phase_Idle;
    emit stopRequested();
    emit finished(taskId, result, remain, message);
    qInfo() << "[Navigator] 任务" << taskId << "硬结束 result=" << result
            << "剩余距离=" << QString::number(remain, 'f', 3) << message;
}

void Navigator::finishSoft(DogProtocol::MoveResult result, const QString &message)
{
    const quint32 taskId = _taskId;
    const double remain = _remainingDist;
    _phase = Phase_SoftArrived;
    emit finished(taskId, result, remain, message);
    qInfo() << "[Navigator] 任务" << taskId << "软到达 result=" << result
            << "剩余距离=" << QString::number(remain, 'f', 3) << message
            << "(继续前进，等下一个任务抢占)";
}

// ============================================================
// 收油衰减（两种转向律共用）
// 从「到达半径 + 刹车距离」处开始线性降速，保留符号，并保证不低于
// minCreepSpeed（避免接近目标时完全不动）。
// ============================================================
void Navigator::applyArriveDecay(double &vDes, double dist) const
{
    // ============================================================
    // 【收油段的起点必须由刹车距离决定，不能由"到点半径 × 系数"决定】
    //
    // 原写法 decayStart = StopArriveRadiusMul × arriveRadius = 0.25 × 0.4 = 0.1m，
    // 比 arriveRadius（0.4m）本身还小 → denom 被兜底到 0.01 → decay 恒 = 0 →
    // mag 落到 minCreepSpeed。也就是说：**收油从来没有真正生效过**，
    // 狗一路踩着满速冲到圆边再急停 —— 这是"每次冲过终点"的机械原因之一。
    //
    // 现在：起点 = 到点半径 + 刹车距离( v·t响应 + v²/(2a) )，
    // 在 [arriveRadius, decayStart] 之间把速度从当前值线性压到 minCreepSpeed。
    // 1.4m/s、a=2.4 时：刹车距离 ≈ 0.83m，收油从 1.23m 开始 —— 1.4m/s 的狗
    // 从 1.23m 开始线性降到 0.25m/s，最后 0.4m 用 creep 收尾，停得住。
    // ============================================================
    // 【2026-11-29 刹车距离按下发速度算，不依赖实测】
    // 原来 vNow = _leadSpeed（odom 1 秒位移 / dist 帧间差）。状态包冻结或
    // 里程计不推进时它会是 0，brakeDist 只剩 0.09m —— 而 2m/s 以 a=2.4 刹停
    // 需要 0.83m，于是收油从 0.49m 才开始，实际冲过终点 0.5~0.7m。
    // 口径是"服务端下发多少就走多少"，刹车距离就该按下发值算。
    const double vNow = qMax(_leadSpeed, _maxSpeed);
    const double aDec = qMax(0.5, _params.maxDecel * 0.8);
    const double brakeDist = vNow * _params.arriveLeadSec
                           + vNow * vNow / (2.0 * aDec);

    const double distEff = dist - brakeDist;
    const double decayStart = _arriveRadius + brakeDist;
    if (dist >= decayStart || distEff <= 0.0)
        return;

    const double denom = qMax(decayStart - _arriveRadius, 0.01);
    const double decay = clamp((dist - _arriveRadius) / denom, 0.0, 1.0);
    const double sign  = (vDes >= 0.0) ? 1.0 : -1.0;
    double mag = std::fabs(vDes) * decay;
    if (mag < _params.minCreepSpeed)
        mag = _params.minCreepSpeed;
    vDes = sign * mag;
}

// ============================================================
// Pure Pursuit 转向律
// 核心：不设"原地对准"阶段，狗一直在前进中转向，消除腿足原地
// 旋转打滑（实测里程计单帧跳 1~2m 的根源）。
//
//   Ld    = clamp(K·vMax + LdMin, LdMin, LdMax)  且不超过当前距离
//   α     = 目标方位角 - 当前航向
//   ω     = 2·v·sin(α)/Ld                        （曲率 κ=2sinα/Ld）
//   v     ≤ ωmax·Ld/(2|sinα|)                    （转不过来先减速）
//
// 目标在后方时不再"掉头再走"，而是直接倒车接近（allowBackward 时），
// 倒车同样满足上述曲率约束（v 取负，ω 自动反号）。
// ============================================================
void Navigator::computePurePursuit(double dx, double dy, double yaw,
                                   double dist, double bodyVx,
                                   double &vDesRaw, double &turnRate,
                                   double yawRate)
{
    // ============================================================
    // 【横向偏差项 Stanley 预计算】
    //
    // Pure Pursuit 的几何缺陷：它只把"当前朝向"对准"目标方位"，不关心狗站在
    // 路径的哪一侧。狗若平行偏在路径左侧 0.5m 且航向正对路径，α 可能≈0，
    // 曲率律输出 ω≈0 —— 狗会一路平行偏下去，永远纠不回来。现场地图上
    // "整条路径整体平移"的一半是这个结构缺陷（另一半是参考朝向错 15° 与串源）。
    //
    // Stanley 项 turnRate += -k·atan2(e, v)：e 为横距（路径左侧为正），
    // 用 atan2 而不是线性，小偏差近似线性、大偏差自然饱和（≤90°），
    // 不会因为 1m 横距就甩出一个荒唐的舵量。
    // ============================================================
    double cteTurn = 0.0;
    if ((_params.kCte > 0.0) && _cteValid)
    {
        const double e = clamp(_cteM, -_params.cteMaxM, _params.cteMaxM);
        const double vFor = qMax(std::fabs(bodyVx), 0.30);
        cteTurn = -_params.kCte * std::atan2(e, vFor);
    }

    // --- 前视距离：按"实测速度"自适应，不能用限速 ---
    // 之前用的是 _maxSpeed（服务端下发的限速）。限速 2.0 而实际只跑 0.75 时，
    // ld 会算成 K·2.0+min=2.2 再被钳到 1.4，于是每拍都在瞄 1.4m 以外；
    // 而 1.4m 以 0.75m/s 实际要走 1.9 秒 —— 修正永远滞后半拍，轨迹走成弓。
    // 现在改为按实测 bodyVx 算，走到多快就瞄多远。
    const double vRef = qMax(std::fabs(bodyVx), 0.30);
    double ld = _params.ppLookaheadK * vRef + _params.ppLookaheadMin;
    ld = clamp(ld, _params.ppLookaheadMin, _params.ppLookaheadMax);
    // 短段/末段钳制：前视距离不得超过剩余距离的 80%（下限 0.70m）。
    // 原写法 0.60×dist 属 0.50：2 点路径上最后几米前视被压到 0.5，ω=2v·sinα/ld
    // 增益极高，狗一边走一边摆；而 0.80×dist 在 dist=1.0 时给 0.8m 前视，
    // 2m/s 只瞄 0.4s 前方，仍偏保守但不至于抖。
    ld = qMin(ld, qMax(dist * 0.80, 0.70));

    // --- 目标方位角 ---
    // 原写法 atan2(dy,dx) 是逆时针口径，与顺时针的 yaw 差一次镜像，alpha 反号
    // → 曲率律 w=2v·sin(alpha)/ld 把狗往反侧拧。统一走 navBearing（顺时针口径）。
    const double alpha = radStd(navBearing(dy, dx) - yaw);

    // --- 末段（到终点 ≤2.2m）：退出曲率律，直接朝终点低速直进 ---
    // 曲率律在末段只会让轨迹绕（前视点被压到 0.6m 以下，ω=2v sinα/ld 增益极高），
    // 2 点路径上表现为最后 1m 画一小段圆弧。改用航向 P 直进，末段走直线。
    // 【阈值 1.2 → 2.2m、系数 1.5 → 0.85，2026-11-30 18:42 现场】
    // 过冲以后会绕圈：满舵角速度 0.90rad/s，1.2m/s 时最小转弯半径 1.33m，
    // 比服务端到达半径 1.0m 还大 —— 一旦错过终点就再也进不去，只能无限绕。
    // 提前到 2.2m 收油，速度按 0.85·dist 线性压到 0.85m/s（半径 0.94m < 1.0m），
    // 并改用航向 P 直进，才能"绕得回来"、也才能把最后 1m 走直。
    if (dist <= 2.20)
    {
        const double vEnd = qMin(_maxSpeed, qMax(_params.minCreepSpeed, dist * 0.85));
        const bool revEnd = _params.allowBackward && std::fabs(alpha) > (PI / 2.0);
        vDesRaw = revEnd ? -vEnd : vEnd;
        turnRate = clamp(_params.kpHoldYaw * alpha - _params.kdAlign * yawRate,
                         -_params.ppTurnRateMax, _params.ppTurnRateMax);
        // 末段更要纠横距：否则最后 1m 平行偏着过去，停在终点旁边 0.5m
        turnRate = clamp(turnRate + cteTurn,
                         -_params.ppTurnRateMax, _params.ppTurnRateMax);
        return;
    }

    // --- 正后方且禁止倒车：曲率律会退化成"sinα≈0 → ω≈0 → 一直往前跑"，
    //     必须转向把目标拉回侧前方，再交给 Pure Pursuit ---
    // 【信任基线版 2026-11-30】原来这里 vDesRaw = alignCreepSpeed(0.25m/s)，
    // 是个"到这就掉到 0.25"的硬台阶 —— 2m/s 走着突然掉到 0.25，狗明显一顿。
    // 现在保持 1.0m/s 边走边满舵拧，只有到真掉头（>150°）才降到 0.40。
    if (!_params.allowBackward && std::fabs(alpha) > (135.0 * PI / 180.0))
    {
        vDesRaw  = (std::fabs(alpha) > (150.0 * PI / 180.0))
                       ? 0.40 : qMin(1.00, _maxSpeed);
        turnRate = (alpha >= 0.0 ? 1.0 : -1.0) * _params.maxTurnRate;
        return;
    }

    const double sinA  = std::sin(alpha);
    const double absSin = std::fabs(sinA);

    // --- 【2026-11-30 线速度严格等于服务端下发值】---
    // 现场口径：服务端下发 2m/s，狗就走 2m/s，只允许起步/终点收油。
    // 原来这里有三级压速（曲率反解 vMaxCurv、按 |sinα| 的 brakeScale、横距压速），
    // α 一大就把 2m/s 压到 minCreepSpeed(0.25m/s)，forwardJoy 只剩 0.08
    // （17 秒只走 7.4m）。而且走得越慢，PP 的横向修正量越小，反而更容易走歪。
    // 现在只保留一条"大角度保护"：航向偏差 >60° 时降到 0.80m/s 先把头转过来，
    // 其余一律按下发速度执行，横向偏差靠转向解决，不牺牲线速度。
    double vNom = _maxSpeed;
    if (std::fabs(alpha) > (75.0 / kRad2Deg))
    {
        // 曲率反解只在大角度兜底用，且下限 1.20（原来 0.80，α=90°、ld=1.2 时
        // 反解只有 0.54，2m/s 被砍到 0.8 再被蹦到 minCreep 0.25）。
        const double vTurn = _params.ppTurnRateMax * ld / (2.0 * absSin);
        vNom = clamp(vTurn, 1.20, _maxSpeed);
    }

    // --- 横距保护：只在越过 1m 指标 50% 以上才收油，且不低于 1.20m/s ---
    // 横距 1m 本来就是许可范围，不该因此把下发速度砍到 30%。
    if (_params.kCte > 0.0 && _cteValid && std::fabs(_cteM) > 1.50)
        vNom = qMin(vNom, 1.20);

    if (vNom < _params.minCreepSpeed)
        vNom = qMin(_params.minCreepSpeed, _maxSpeed);  // 至少给个能走起来的速度

    // --- 目标在后方：倒车接近（机尾对准），否则正向前进 ---
    const bool reverse = _params.allowBackward && std::fabs(alpha) > (PI / 2.0);
    const double vSigned = reverse ? -vNom : vNom;

    // --- 曲率律用"实际在走的速度" ---
    // ω = 2v·sinα/ld 里 v 必须是真实地速。用下发速度 2.0 而实际只走 0.6 时，
    // 每米转角放大 3.3 倍，ω 顶到 ppTurnRateMax、半径只有 0.67m → 打圈。
    // 优先用位置历史实测地速（_vMeasMps），没有历史时退回机体 vx。
    const double vAct = qMax((std::fabs(_vMeasMps) > 0.20) ? std::fabs(_vMeasMps)
                                                           : std::fabs(bodyVx),
                             0.25);
    const double vGeo = qMin(vNom, vAct);
    turnRate = clamp(2.0 * vGeo * sinA / ld,
                     -_params.ppTurnRateMax, _params.ppTurnRateMax);
    vDesRaw  = vSigned;

    // --- yawRate 阻尼：抑制"转过头再摆回来"的极限环 ---
    // 现场 15:02 段 turnJoy 每秒在 ±0.7 之间反复翻转，轨迹画成锯齿。
    // 纯 P 的曲率律没有阻尼项，腿足响应滞后时会过冲、误差反号、再反向拧。
    // 这里按实测角速度反向扣一点转向量，等效 PD。
    if (_params.ppYawDamp > 0.0)
    {
        // 【阻尼项必须先钳位】实测 yawRate 会到 ±45~55°/s（0.79~0.96 rad/s），
        // 乘 PpYawDamp=0.8 就是 0.70 rad/s —— 单独一项就超过 ppTurnRateMax(0.35)，
        // 于是 turnRate 完全被 yawRate 噪声支配：turnJoy 逐帧在 ±0.318
        // （= ppTurnRateMax/joyTurnScale = 0.35/1.1）反号，现场就是"直线往左拐往右拐"。
        // 钳到 ppTurnRateMax 的一半：阻尼最多占半程，压得住过冲，但不会顶满输出。
        const double damp = clamp(_params.ppYawDamp * yawRate,
                                  -_params.ppTurnRateMax * 0.5,
                                  _params.ppTurnRateMax * 0.5);
        turnRate = clamp(turnRate - damp,
                         -_params.ppTurnRateMax, _params.ppTurnRateMax);
    }

    // --- 航向死区：±2° 内的残余误差是定位噪声 ---
    // 差分 3~4Hz 钉入 + 里程计推进，直线上每 267ms 会有一小段"假偏航"。
    // 死区里不再让转向轴跟着抖，避免"一帧往左一帧往右"的微摆。
    //
    // 【必须给 Stanley 项留出口】横距还偏着的时候不能因为 α≈0 就把舵清零，
    // 否则"平行着偏"永远纠不回来 —— 这恰恰是 Pure Pursuit 最大的盲区。
    // 折中：横距修正项本身小于 1°（≈ 横距 <0.15m，已属噪声级）才允许归零。
    const bool headingInDeadzone = (std::fabs(alpha) < (2.0 * PI / 180.0))
                                   && (std::fabs(yawRate) < 0.20)
                                   && (std::fabs(cteTurn) < (1.0 * PI / 180.0));

    turnRate += cteTurn;
    turnRate = clamp(turnRate, -_params.ppTurnRateMax, _params.ppTurnRateMax);
    if (headingInDeadzone)
        turnRate = 0.0;

    // 大偏差额外收油已由上面的 brakeScale 连续处理，不再单独叠一层，
    // 避免 α>58° 时被双重收油压到只剩 creep、成"走走停停"。
}

void Navigator::update(double localX, double localY, double localYaw,
                       double bodyVx, double yawRate, double odomSpeed)
{
    if (_phase == Phase_Idle)
        return;

    const qint64 now = QDateTime::currentMSecsSinceEpoch();

    if (_phase == Phase_Rotate)
    {
        updateRotation(localYaw, yawRate, now);
        return;
    }

    // 点到点导航直接使用狗反馈的原始局部 yaw。
    //
    // 【航向跳变抑制】差分/融合航向单帧会跳 20~55°（物理不可能：60°/s × 200ms
    // 也只有 12°），目标方位随之摆动，PP 每拍按错的朝向算转向量并左右翻，
    // 直线走成蛇形、接近终点时还会掉头。这里与旋转阶段同一口径：不丢帧，
    // 只是这一帧绝对值不可信 → 用上一帧可信 yaw + 陀螺增量预测。
    // 门限 = max(12°, |yawRate|*dt*1.5 + 3°)，真狗高速转 60°/s 时不误伤。
    double yaw = localYaw;
    bool yawGated = false;
    if (_navYawValid && _navYawLastMs > 0)
    {
        const qint64 dtMs = now - _navYawLastMs;
        if (dtMs > 0 && dtMs < 500)
        {
            const double dtSec = dtMs / 1000.0;
            const double stepAbs = std::fabs(radStd(localYaw - _navYawSmooth));
            const double gate = qMax(12.0 * PI / 180.0,
                                     std::fabs(yawRate) * dtSec * 1.5 + 3.0 * PI / 180.0);
            if (stepAbs > gate)
            {
                // 直行期不用满额陀螺外推：yawRate 来自 1Hz 状态包且会卡值
                // （NavBridge 已有 300ms 时效判定，但 300ms 内仍可能是同一拍的旧值），
                // 拿它整段积分会把航向越拖越远。这里把外推步长钳在 ±6°：
                //   · 陀螺可信时（≤20°/s）与满额外推等价（50ms×20°/s = 1°，远小于 6°）；
                //   · 陀螺卡值/异常时最多贡献 6°，不会让航向跟着噪声跑。
                // 直行时航向本来就变化慢（ppTurnRateMax=0.35rad/s=20°/s，
                // 200ms 内最多 4°），6° 的钳位足够宽。
                const double predStep = clamp(yawRate * dtSec,
                                              -6.0 * PI / 180.0, 6.0 * PI / 180.0);
                yaw = radStd(_navYawSmooth + predStep);
                yawGated = true;
            }
        }
    }
    _navYawSmooth = yaw;
    _navYawLastMs = now;
    _navYawValid = true;

    // ============================================================
    // 【实测地速】曲率律 ω=2v·sinα/ld 里的 v 必须是"实际在走的速度"。
    // 之前用下发速度 vNom（2.0），而狗端摇杆线速度轴按 m/s 解释、满值约 1.0，
    // 实际只有 0.6m/s 左右 —— 每米转角被放大 3.3 倍，ω 一路顶到 ppTurnRateMax，
    // 半径 = v/ω = 0.6/0.9 ≈ 0.67m，狗就绕着 0.7m 的圈转（现场"打圈/走不直"）。
    // 这里用局部位置历史的 0.4s 窗口算地速；单帧跳（差分跟随结算）会被
    // 0.4s 窗口平均掉，且上钳到 _maxSpeed*1.5，不会把跳变当速度。
    // ============================================================
    {
        if (!_vSampleValid)
        {
            _vSampleX = localX;
            _vSampleY = localY;
            _vSampleYaw = yaw;
            _vSampleMs = now;
            _vSampleValid = true;
        }
        else
        {
            const qint64 dtV = now - _vSampleMs;
            if (dtV >= 400)
            {
                const double dxV = localX - _vSampleX;
                const double dyV = localY - _vSampleY;
                const double dV = std::hypot(dxV, dyV);
                double vNow = dV / (dtV / 1000.0);
                const double vCap = qMax(_maxSpeed, 0.50) * 1.5;
                if (vNow > vCap)
                    vNow = vCap;      // 差分结算跳变不算速度
                _vMeasMps = (_vMeasMps > 0.05) ? (0.5 * _vMeasMps + 0.5 * vNow) : vNow;

                // ============================================================
                // 【偏航角 β】位移方向(航迹角) − 体轴航向。
                // 现场：对准到差分方向后只发前进，狗却斜着走、每 3m 重新对准仍是歪的，
                // 越走越偏 —— 体轴朝向对、实际走向不对，正是 β≠0（步态不对称/天线
                // 与体轴不平行/地面倾斜）。这里估出 β，控制目标改成"体轴偏 −β"，
                // 让实际前进方向对准路径。
                // 只在直线、速度够、位移够时采样；窗口内转向则丢弃（航迹角会被
                // 圆弧平均掉）。航向取窗口中点，抵消 0.4s 内的真实转动。
                // ============================================================
                if (_params.legCrabComp
                    && _params.steeringMode != Steering_SimpleLeg   // 简单版不用 β
                    && _phase == Phase_Move
                    && dV >= 0.18 && vNow >= 0.25
                    && std::fabs(yawRate) < (20.0 * PI / 180.0))
                {
                    const double yawMid = radStd(yaw - radStd(yaw - _vSampleYaw) * 0.5);
                    const double beta = radStd(navBearing(dyV, dxV) - yawMid);
                    if (std::fabs(beta) <= _params.legCrabMaxRad)
                        _crabRad += (beta - _crabRad) * 0.20;
                    if (now - _crabLogMs >= 2000)
                    {
                        _crabLogMs = now;
                        qInfo().noquote() << QStringLiteral(
                            "[Leg] 偏航角β 实测=%1° 采用=%2°（体轴目标会偏 −β，"
                            "使实际走向对准路径）")
                            .arg(beta * kRad2Deg, 0, 'f', 1)
                            .arg(_crabRad * kRad2Deg, 0, 'f', 1);
                    }
                }

                _vSampleX = localX;
                _vSampleY = localY;
                _vSampleYaw = yaw;
                _vSampleMs = now;
            }
        }
    }

    // ============================================================
    // 【整段路径·前导点裁剪】服务端整条下发时，path[0] 往往是狗已经走过、
    // 甚至落在狗身后的点（推演位滞后于真实狗）。用首帧真实位姿把这类前导点
    // 裁掉，只保留"从狗前方开始"的航点，否则狗会先掉头倒着走一段——
    // 现场表现就是"刚开始走错路"。
    // ============================================================
    if (_pathMode && _pathTrimPending)
    {
        _pathTrimPending = false;

        // 现场口径：收到任务时默认"狗就站在 path[0]"，直接从这个点起步追 path[1]。
        // 否则服务端首点落在狗身后或前方 1~2m 时，狗要先折回去、或先绕到首点，
        // 观感就是"上个任务走过头了，新任务还得回到刚才的终点再起步"。
        // 单点任务（纯目标点）不替换，仍按原目标导航。
        int skip = 0;
        if (_path.size() >= 2)
        {
            const QPointF &p0 = _path.at(0);
            const double d0 = std::hypot(p0.x() - localX, p0.y() - localY);
            // 【只在首点就在脚下时才替换】2026-11-27 17:44 现场：3 点路径被无条件
            // 把 path[0] 拍成狗当前位置并裁掉，等于丢掉服务端第一个航点；首点若在
            // 狗前方 1~3m，狗就直接朝第二个点斜切 —— 起点横偏、走不直。
            // 口径：d0 ≤ 0.50m 才算"站在首点上"，替换并裁掉；否则老老实实先走到首点。
            if (d0 <= 0.50)
            {
                _path[0] = QPointF(localX, localY);
                skip = 1;
            }
        }
        while (skip + 1 < _path.size())
        {
            const QPointF &a = _path.at(skip);
            const QPointF &b = _path.at(skip + 1);
            const double dA = std::hypot(a.x() - localX, a.y() - localY);
            const double segLen = std::hypot(b.x() - a.x(), b.y() - a.y());
            // 狗相对该点在“该点→下一点”方向上的投影为正 ⇒ 已经越过该点
            const double proj = (localX - a.x()) * (b.x() - a.x())
                              + (localY - a.y()) * (b.y() - a.y());
            // 【必须带上距离约束】只看"投影为正"会把 10m 外的远端点也判成越过：
            // 只要狗站在这条射线的正向前方，点积就是正的。16:06:35 实例：
            // 3 点路径（首点 10m 外）被裁掉 2 点、只剩脚下 0.63m 的那个点，
            // 任务 0.36 秒就报"进入到达半径"，狗一步没走。
            // 只有在"狗就在这一段附近"时，越过才是真的越过。
            const bool nearSeg = (dA <= _passRadius)
                                 || (dA <= qMax(1.5, segLen * 0.5));
            if (nearSeg && (dA <= _passRadius || proj > 0.0))
            {
                ++skip;
                continue;
            }
            break;
        }
        if (skip > 0)
        {
            _path = _path.mid(skip);
            _pathIdx = 0;
            _targetX = _path.first().x();
            _targetY = _path.first().y();
            qInfo().noquote() << QStringLiteral(
                "[Navigator] 裁掉已越过的前导点 %1 个，新首点(%2, %3)，剩余 %4 点")
                .arg(skip)
                .arg(_targetX, 0, 'f', 2).arg(_targetY, 0, 'f', 2)
                .arg(_path.size());
        }
    }

    // ============================================================
    // 【整段路径】先看当前航点是否已经"过点"：过点就前移下标，
    // 中间点不停车、只换目标；转角过大时置 Phase_Align 停一次转正。
    // 到达判定只对最后一个航点生效，见下面 isFinalPoint 的门控。
    // ============================================================
    bool turnedAtWaypoint = false;
    if (_pathMode)
    {
        // 【位姿野值不推进航点】2026-11-27 17:44:40 实例：差分位置单帧跳 1.05m，
        // 把"离末点还有 5.3m"判成"已过点"，任务直接从第 1 点切到第 2 点。
        // 与到达判定里的 stepSane 同一规则：本帧位移 >0.60m 视为野值，跳过本拍切点。
        const bool stepSaneAdv = (!_prevPosValid)
                                 || (std::hypot(localX - _prevX, localY - _prevY) <= 0.60);
        if (stepSaneAdv)
            advancePath(localX, localY, yaw, turnedAtWaypoint);
    }

    // ============================================================
    // 【横向偏差 e（Stanley 项入参）】当前位置到「上一航点 A → 当前目标 B」
    // 这条段的**有符号垂距**，路径左侧为正（局部系 x 前 y 左，右手系）。
    // 只在该段投影参数 t∈[0.05, 1.05] 时有效：段外（尚未进入这一段、
    // 或已越过 B）不算 —— 否则起点处算出来的是"到整条航线的距离"，
    // 会把狗横着拽向第一段，反而制造侧向摆动。
    // ============================================================
    _cteValid = false;
    _cteM = 0.0;
    if (_pathMode && _pathIdx >= 1 && _path.size() >= 2)
    {
        const QPointF &a = _path.at(_pathIdx - 1);
        const double bx = _targetX - a.x();
        const double by = _targetY - a.y();
        const double segLen = std::hypot(bx, by);
        if (segLen > 0.30)
        {
            const double t = ((localX - a.x()) * bx + (localY - a.y()) * by)
                             / (segLen * segLen);
            if (t > 0.05 && t < 1.05)
            {
                // 左法向 = (-by, bx)/L
                _cteM = ((localX - a.x()) * (-by) + (localY - a.y()) * bx) / segLen;
                _cteValid = true;
            }
        }
    }

    const double dx = _targetX - localX;
    const double dy = _targetY - localY;
    const double dist = std::sqrt(dx * dx + dy * dy);
    const bool isFinalPoint = !_pathMode || (_pathIdx + 1 >= _path.size());
    _remainingDist = _pathMode ? pathRemainingDist(localX, localY) : dist;

    // ============================================================
    // 【到点前瞻】位姿来自 1~1.5s 前的差分（本机实测最大帧间隔 1558ms，
    // 断流后单帧补 1.8~2.9m）。直接用 dist 判"进 0.5m 圆"，终端以为还差
    // 0.5m 时狗已经又走了 0.5~0.8m —— 现场就是"每次任务都超过终点"。
    //
    // 提前量优先用 odomSpeed（NavBridge 给的"过去 1 秒里程计位移"）：
    //   里程计是当下真值，不受差分断流影响，量出来就是"这 1 秒实际走了多远"。
    //   退回 dist 帧间差时（无里程计）要防住断流补帧造成的假加速：
    //   那一下 dist 会一次性掉 1.8~2.9m，除出 50m/s 的速度，前瞻瞬间顶到上限,
    //   现场表现就是任务 4/5 剩余 1.4m/1.0m 就停车（欠冲 0.5~1m）。
    // ============================================================
    const qint64 tLead = QDateTime::currentMSecsSinceEpoch();
    if (_prevDistValid && _prevDistMs > 0)
    {
        const double dtL = static_cast<double>(tLead - _prevDistMs) / 1000.0;
        if (dtL > 0.01 && dtL < 0.5)
        {
            double rawV = (_prevDistRaw - dist) / dtL;
            if (rawV > 3.0) rawV = 3.0;
            // 只接受"接近"。dist 变大（断流恢复/重锚/换点）一律跳过这一拍：
            // 让它进平滑器会把 _closeV 拉成负数，之后 lead 一直是 0（实测 task6
            // 跑了 13 秒前瞻还是 0.00，就是这么来的）。
            if (rawV > -0.30)
                _closeV = 0.70 * _closeV + 0.30 * rawV;
        }
    }
    _prevDistRaw = dist;
    _prevDistMs = tLead;
    _prevDistValid = true;

    double leadM = 0.0;
    {
        const double vLead = (odomSpeed > 0.05) ? odomSpeed : _closeV;
        _leadSpeed = vLead;
        if (_params.arriveLeadSec > 0.0 && vLead > 0.0)
        {
            // 【按速度算前瞻，不再固定 1 秒】
            // 原来 lead = 1.0 × v，两头都不对：
            //   2m/s 时提前 2.0m 就判"到达"，狗实际停在终点前 1.5~2m（欠冲）；
            //   0.6m/s 时只有 0.6m，但刹车距离与响应延迟合起来要 0.5~0.8m，
            //   于是又冲过头。现场"每笔提前 0.47m 停"（剩余 1.47 − 前瞻 1.00）
            //   和"高速冲过 2~4m"同时存在，就是这么来的。
            //
            // 物理量：lead = v·t_响应 + v²/(2a)
            //   arriveLeadSec 现在表示"指令到狗体真正开始减速的响应时间"（默认 0.30s）
            //   a 取 0.8×maxDecel（腿足实际减速能力低于标称值）
            const double aDec = qMax(0.5, _params.maxDecel * 0.8);
            leadM = vLead * _params.arriveLeadSec + vLead * vLead / (2.0 * aDec);
            const double leadCap = qMin(1.2, 0.80 * dist);   // 兜底，避免前瞻吃掉整段
            if (leadM > leadCap)
                leadM = leadCap;
        }
    }
    // ============================================================
    // 【到达判定不得吃掉前瞻】2026-11-27 17:17 现场：dist=1.517m 而
    // "进入到达半径(0.50m)，剩余1.517m（前瞻1.20m）已停车" —— distJudge
    // = 1.517 − 1.20 = 0.317 ≤ 0.5，于是把"离终点还有 1.5m"判成到了。
    // 前瞻的物理意义是"现在开始减速，滑行到位"，不是"已经到位"。
    // 到达判定一律用真实剩余距离 dist；前瞻只喂减速曲线（leadM 继续算，
    // 仅供日志与收油参考）。
    // ============================================================
    const double distJudge = dist;

    // 收油衰减的距离：整段路径必须按“到终点”的距离算。
    // 若沿用 dist（到当前航点），每过一个中间点都会触发减速到 minCreep，
    // 现场表现就是"走一格慢一下"。
    double decayDist = dist;
    if (_pathMode && !_path.isEmpty())
    {
        decayDist = std::hypot(_path.last().x() - localX,
                               _path.last().y() - localY);
    }

    // ============================================================
    // 【过点判定】两次采样之间可能直接跨过整个到达圆（差分位置单帧可跳
    // 0.6~1.7m，而到达半径只有 0.4~0.5m）。只查当前点径向距离会漏判，
    // 狗冲过终点后目标转到身后 → 掉头再来，现场表现为"跑过又转回来、
    // 绕几圈到不了"。这里补一条"上一帧→本帧线段是否穿过到达圆"的判定。
    // 只认擦过终点：当前点离终点超过 3 倍半径按位置野值处理，不判到达。
    // ============================================================
    bool crossedTarget = false;
    // 【单帧位移门限】控制节拍 50ms、最高 2m/s，真实位移 ≤0.1m。而差分单帧
    // 会跳 0.6~1.7m（本轮日志 48 次 >0.6m、最大 1.74m）——这种"上一帧→本帧"
    // 的线段本身是野值连线，一旦它穿过到达圆就会误报"已到达"（比漏判更糟：
    // 狗还在 1m 外，终端已经收工停车）。所以先要求这一帧位移是物理合理的，
    // 再谈"线段穿圆"。
    const bool stepSane = _prevPosValid
                          && std::hypot(localX - _prevX, localY - _prevY) <= 0.60;
    if (_prevPosValid && stepSane && dist > _arriveRadius
        && dist <= _arriveRadius * 3.0)
    {
        const double sx = localX - _prevX;
        const double sy = localY - _prevY;
        const double segLen2 = sx * sx + sy * sy;
        if (segLen2 > 1e-9)
        {
            double t = ((_targetX - _prevX) * sx + (_targetY - _prevY) * sy) / segLen2;
            t = clamp(t, 0.0, 1.0);
            const double cx = _prevX + t * sx;
            const double cy = _prevY + t * sy;
            if (std::hypot(_targetX - cx, _targetY - cy) <= _arriveRadius)
                crossedTarget = true;
        }
    }
    _prevX = localX;
    _prevY = localY;
    _prevPosValid = true;

    // ============================================================
    // 【硬到达】进入 arriveRadius 必须停车。
    // 放在软到达之前：软到达只是为了给服务器留出"提前下发下一个航点"的
    // 时间窗，一旦真的走到 arriveRadius（例如 0.5m）就必须停下来，
    // 否则目标点跑到脚下后方位角病态，狗会在原地反复转圈直到超时。
    // ============================================================
    // ============================================================
    // 【简单版的沿段到达】18:13 这跑现场：狗体走向比体轴偏 ~4°，10m 段横向
    // 偏到 1.4m；末点半径只有 0.40m，狗从终点旁边 1.4m 平行走过去，
    // 既不进半径也不算过点 —— 剩余距离 1.03 → 3.73 → 6.16m 一路涨，
    // 观感就是"绕着终点跑掉"。半径判据在横向偏差 > 半径时天然失效，
    // 这里补一条几何判据：沿段方向已越过末点、横向 ≤1.2m 即算到段末。
    // ============================================================
    bool overshootLeg = false;
    if (_params.steeringMode == Steering_SimpleLeg && _pathMode && _legInit)
    {
        const double sxL = _targetX - _legStartX;
        const double syL = _targetY - _legStartY;
        const double lenL = std::hypot(sxL, syL);
        if (lenL > 0.60)
        {
            const double along = ((localX - _legStartX) * sxL
                                  + (localY - _legStartY) * syL) / lenL;
            const double lat = std::fabs(((localX - _legStartX) * (-syL)
                                          + (localY - _legStartY) * sxL) / lenL);
            // 【2026-12-04】原来只卡横向、没卡"越过多少"：18:07:13 那跑狗已经
            // 冲出去 5.359m、横向仍在 1.2m 内，照样被判到达，任务提前收工，
            // 下一个任务又从这个偏出 5m 的位置起算 → 观感就是"跑飞、和路线无关"。
            // 越过量必须有上限，超过 1.5m 不算到达，让它继续朝点收敛。
            const double overrun = along - lenL;
            overshootLeg = (along >= lenL) && (overrun <= 1.50) && (lat <= 1.20);
        }
    }

    // ============================================================
    // 【横距硬门 · 2026-12-21 17:49 task5 现场（撞障碍物）】
    // 那次 15.97m 长段：对准完起步横距 0.65m，直行 2 秒内横距 0.65→1.10
    // →2.50→2.71m，狗斜着跑出去撞上障碍物（vx 1.49 被硬挡到 0，pitch -19.9°）。
    // 为什么原来拦不住：SimpleLeg 只把横距折成 ≤12° 的航向偏置，
    // 2.50m/14.4m = 10.6° 连限幅都没到，等于"横距再大也不管"；
    // 越过末点的判据只看沿段方向，横着跑完全没有出口。
    // 现在：剩余 >2m（短段贴点不算）且横距超限 → 零遥控停车，以当前位姿→
    // 末点重起一段原地转正再走。每段最多纠 3 次，防来回打转。
    // 门限分两档，因为 17:49 那次横距从 1.5m 涨到撞墙只有 ~0.6s：
    //   横距 >2.00m → 当拍立即停车（不设驻留，1.49m/s 时 0.6s 就是 0.9m）；
    //   1.50~2.00m → 驻留 500ms（滤掉单帧野值，横距 0.65→1.10 那种正常收敛不算）。
    // ============================================================
    {
        double latGate = -1.0;
        double lenGate = 0.0;
        if (_params.steeringMode == Steering_SimpleLeg && _pathMode && _legInit)
        {
            const double sxG = _targetX - _legStartX;
            const double syG = _targetY - _legStartY;
            const double lenG = std::hypot(sxG, syG);
            lenGate = lenG;
            if (lenG > 0.60)
            {
                latGate = std::fabs(((localX - _legStartX) * (-syG)
                                     + (localY - _legStartY) * sxG) / lenG);
            }
        }
        // 【2026-12-21 19:27 现场 · task17 第 2 段差点撞上掩体】
        // 固定 1.50m 门限对短段太松：那段只有 3.00m 长，横距 0.84m 已经是段长的
        // 28%，狗却还在 1.2m/s 上跑，等横距涨到 1.5m 早撞上了（3m 段上横距
        // 1.5m 意味着几乎横着走）。改成按段长比例取门限：
        //   软门 = min(1.50, max(0.60, 0.25×段长)) → 3.0m 段给 0.75m、
        //          10.7m 长段仍是 1.50m（长段上 1.5m 才是真跑飞）
        //   硬门（当拍停车）保持 2.00m 绝对量不变
        const double latSoft = (lenGate > 0.60)
                               ? qMin(1.50, qMax(0.60, 0.25 * lenGate)) : 1.50;
        const bool latBad = (latGate > latSoft) && (dist > 2.00)
                            && (_phase == Phase_Move)   // 对准中横距本来就会变，不判
                            && (_latGuardFixN < 3);
        if (latBad)
        {
            const qint64 latDwellMs = (latGate > 2.00) ? 0 : 500;
            if (_latGuardSinceMs == 0)
            {
                _latGuardSinceMs = now;
            }
            if ((now - _latGuardSinceMs) >= latDwellMs)
            {
                ++_latGuardFixN;
                _latGuardSinceMs = 0;
                _legStartX = localX;
                _legStartY = localY;
                _legHeading = std::atan2(_targetY - localY, _targetX - localX);
                _legNeedAlign = true;
                _simpleAlignMs = 0;
                _simpleAlignBeginMs = 0;
                _simpleAlignLogged = false;
                _simpleAlignOkN = 0;
                _simpleErrBigN = 0;
                _legCtlYawValid = false;
                _phase = Phase_Align;
                emit remoteCommand(0.0, 0.0);
                _lastFwdJoy = 0.0;
                qWarning().noquote() << QStringLiteral(
                    "[LegS] 横距超限 %1m（剩余 %2m）：停车重起对准（本段第 %3 次）")
                    .arg(latGate, 0, 'f', 2).arg(dist, 0, 'f', 2).arg(_latGuardFixN);
                return;
            }
        }
        else
        {
            _latGuardSinceMs = 0;
        }
    }

    // ============================================================
    // 【纠偏配额用完还横着跑 → 直接停车上报失败 · 2026-12-21 现场同源】
    // 横距硬门每段只给 3 次纠偏。3 次之后仍然横着跑（>2.00m 持续 2s），
    // 说明这条段线已经收敛不回来了（多半是航向不可信或障碍物挡在段线上）。
    // 这时唯一安全的动作是停在原地并报失败，绝不带着 2m+ 横距继续走 ——
    // 17:49 那次就是"没有任何出口"，一路斜着 2.71m 撞上去。
    // 与"偏离目标过远"共用同一套失败冷却，挡住服务端 1s 内重发同一末点。
    // ============================================================
    if (_params.steeringMode == Steering_SimpleLeg && _pathMode && _legInit
        && _phase == Phase_Move && _latGuardFixN >= 3 && dist > 2.00)
    {
        double latNow = -1.0;
        const double sxQ = _targetX - _legStartX;
        const double syQ = _targetY - _legStartY;
        const double lenQ = std::hypot(sxQ, syQ);
        if (lenQ > 0.60)
        {
            latNow = std::fabs(((localX - _legStartX) * (-syQ)
                                + (localY - _legStartY) * sxQ) / lenQ);
        }
        if (latNow > 2.00)
        {
            if (_latGuardSinceMs == 0)
            {
                _latGuardSinceMs = now;
            }
            else if ((now - _latGuardSinceMs) >= 2000)
            {
                _abortMs = now;
                _abortGoal = _path.isEmpty() ? QPointF(_targetX, _targetY) : _path.last();
                emit remoteCommand(0.0, 0.0);
                _lastFwdJoy = 0.0;
                qWarning().noquote() << QStringLiteral(
                    "[LegS] 横距 %1m 超 2m 且已纠偏 %2 次：停车上报失败（防跑飞/防撞）")
                    .arg(latNow, 0, 'f', 2).arg(_latGuardFixN);
                finishHard(DogProtocol::MR_FAILED,
                           QStringLiteral("横距 %1m 超 2m 且已纠偏 %2 次，停车")
                               .arg(latNow, 0, 'f', 2).arg(_latGuardFixN));
                return;
            }
        }
        else
        {
            _latGuardSinceMs = 0;
        }
    }

    // ============================================================
    // 【掠过点 / 越走越远 · 2026-12-08 现场】
    // 18:18:07→14 task7：狗从末点旁边 0.71m 掠过（没进 0.40m 半径），
    // 之后剩余 1.80→1.96→2.66→3.48→4.00→5.10m 一路涨，横向也涨到 -2.86m，
    // 沿段越过判据（横向 ≤1.2m）同样失效 —— 终端只能一路往前跑，直到服务端 Cancel。
    // 用户口径：判定已过点、且离点越来越远，就停车转向回点，或直接算完成。
    // 这里按"本段最近距离"记 _legMinDist：
    //   最近 ≤1.0m 且现在又比最近远了 0.60m 以上 → 判到达（掠过即算完成，仍在 1m 口径内）；
    //   最近 >1.0m 且现在又比最近远了 0.80m 以上 → 停车，以"当前位姿→末点"重起一段，
    //   原地转正后按新方向回到点上（每段只纠一次，避免来回打转）。
    // ============================================================
    if (dist < _legMinDist)
        _legMinDist = dist;
    if (isFinalPoint && _legInit && _params.steeringMode == Steering_SimpleLeg
        && _legMinDist < 1e8 && _legMinDist <= 1.00
        && (dist - _legMinDist) > 0.60)
    {
        finishHard(DogProtocol::MR_ARRIVED,
                   QStringLiteral("掠过末点：最近 %1m，现距 %2m 且在远离，按到达结束")
                       .arg(_legMinDist, 0, 'f', 2).arg(dist, 0, 'f', 2));
        return;
    }
    if (isFinalPoint && _legInit && _legPassFixN == 0
        && _params.steeringMode == Steering_SimpleLeg
        && _legMinDist < 1e8 && (dist - _legMinDist) > 0.80)
    {
        const double minD = _legMinDist;
        ++_legPassFixN;
        _legMinDist = dist;
        _legStartX = localX;
        _legStartY = localY;
        _legHeading = std::atan2(_targetY - localY, _targetX - localX);
        _legNeedAlign = true;
        _simpleAlignMs = 0;
        _simpleAlignBeginMs = 0;
        _simpleAlignLogged = false;
        _simpleAlignOkN = 0;
        _simpleErrBigN = 0;
        _legCtlYawValid = false;
        // update() 里没有 vDes/turnRate 这两个局部量（那是 updateLegSimple 的出口），
        // 这里直接发一条零遥控把狗停住，再交给下一拍重新对准。
        emit remoteCommand(0.0, 0.0);
        _lastFwdJoy = 0.0;
        qWarning().noquote() << QStringLiteral(
            "[LegS] 段%1 已越过末点（最近 %2m，现距 %3m）：停车，转正后按新方向回点")
            .arg(_pathIdx + 1).arg(minD, 0, 'f', 2).arg(dist, 0, 'f', 2);
        return;
    }

    // ============================================================
    // 【到位逼近 · 2026-12-09 现场】进入 arriveRadius 只表示"该收油"，
    // 原来还要求继续 creep 贴到 _arriveStopRadius(0.15m) 才停车上报，
    // 结果 17:25 那跑在 0.29~0.40m 处贴不进去，服务端 1s 重发同末点路径，
    // 狗原地扭、后面的航点一个也不来。
    // 【2026-12-10 口径】_arriveStopRadius 已默认等于 _arriveRadius（到即停），
    // 本分支一般不再进入；只有调用方显式想要"贴点"（stopRadius < arriveRadius）
    // 时才走这里，2s 逼不到就按当前位姿上报，不会无限挂住。
    // ============================================================
    const bool approachRing = isFinalPoint && !crossedTarget && !overshootLeg
                              && (distJudge <= _arriveRadius)
                              && (distJudge > _arriveStopRadius);
    if (approachRing)
    {
        if (_approachMs == 0)
        {
            _approachMs = now;
            qWarning().noquote() << QStringLiteral(
                "[LegS] 段%1 进入到达半径 %2m（剩余 %3m）：不收工，继续以 creep "
                "贴到 %4m 内再停车上报")
                .arg(_pathIdx + 1).arg(_arriveRadius, 0, 'f', 2)
                .arg(distJudge, 0, 'f', 2).arg(_arriveStopRadius, 0, 'f', 2);
        }
        // 【不许在这里清停稳计时 · 2026-12-09 现场】原来这一拍写 _arriveHoldMs = 0，
        // 而"进环 2s 超时"也会进下面的收工分支：每拍先被环清成 0、再被收工分支
        // 设成 now，1.5s 兜底永远不成立、400ms 静置也永远重新计时，输出恒为 0，
        // 狗停在 0.20m 处不动也不上报，一直卡到服务端重排（实测 47s）。
    }
    else
    {
        _approachMs = 0;   // 已经离开逼近环（或已进到位半径）：下次再进重新计时
    }
    const bool approachTimeout = (_approachMs > 0) && ((now - _approachMs) >= 2000);

    if (isFinalPoint && (distJudge <= _arriveStopRadius || crossedTarget
                         || overshootLeg || approachTimeout))
    {
        const QString msg = crossedTarget
                                ? QStringLiteral("线段穿过到达半径(%1m)，剩余 %2m，已停车")
                                      .arg(_arriveRadius, 0, 'f', 2).arg(dist, 0, 'f', 3)
                                : (overshootLeg
                                       ? QStringLiteral("沿段已越过末点（横向 ≤1.2m），剩余 %1m，已停车")
                                             .arg(dist, 0, 'f', 3)
                                       : (approachTimeout
                                              ? QStringLiteral("到位逼近 2s 未贴到 %1m，按当前位姿上报到达（剩余 %2m）")
                                                    .arg(_arriveStopRadius, 0, 'f', 2)
                                                    .arg(dist, 0, 'f', 3)
                                              : QStringLiteral("进入到位半径(%1m)，剩余 %2m（前瞻 %3m），已停车")
                                                    .arg(_arriveStopRadius, 0, 'f', 2)
                                                    .arg(dist, 0, 'f', 3)
                                                    .arg(leadM, 0, 'f', 2)));

        // ============================================================
        // 【停稳后再上报完成 · 2026-12-08 现场】
        // 原来一进半径就 finishHard 上报"完成"，狗当时还在 1.2m/s 滑行，
        // 停下时已经又走了 0.3~0.5m，服务端收到的"完成位置"是滑行前的点。
        // 改为：进半径先停车，等位姿真的静下来（连续 0.4s 位移 <0.10m）再上报，
        // 最多等 1.5s（避免位置反馈卡住时永远不报）。
        // ============================================================
        // 同上：update() 内没有 vDes/turnRate，用零遥控停车等停稳
        emit remoteCommand(0.0, 0.0);
        _lastFwdJoy = 0.0;
        if (_arriveHoldMs == 0)
        {
            _arriveHoldMs = now;
            _arriveHoldX = localX;
            _arriveHoldY = localY;
            _arriveQuietMs = 0;
        }
        if (std::hypot(localX - _arriveHoldX, localY - _arriveHoldY) > 0.30)
        {
            _arriveHoldX = localX;
            _arriveHoldY = localY;
            _arriveQuietMs = 0;
        }
        else if (_arriveQuietMs == 0)
        {
            _arriveQuietMs = now;
        }
        const bool settled = (_arriveQuietMs > 0) && ((now - _arriveQuietMs) >= 400);
        // 进环满 2s 还没贴到 0.15m：不再等停稳，直接按当前位姿上报到达。
        // 这时狗已经停在环内（上一拍就发了零遥控），残差 ≤arriveRadius（0.40m），
        // 在 1m 验收口径内；比起无限等下去，宁可带 0.2~0.4m 残差收工。
        if (!approachTimeout && !settled && (now - _arriveHoldMs) < 1500)
            return;                      // 等停稳再报

        finishHard(DogProtocol::MR_ARRIVED,
                   (settled || approachTimeout)
                       ? msg
                       : QStringLiteral("%1（停稳确认超时 1.5s，按当前位姿上报）").arg(msg));
        return;
    }

    // ============================================================
    // 【2026-11-29 软到达已移除（原为死代码）】
    // 原判据 distJudge ≤ 0.25×arriveRadius ≈ 0.09m，而硬到达在前面就已经
    // 在 dist ≤ arriveRadius（0.35~0.4m）处 return —— 这一支永远走不到，
    // SoftArriveRadiusMul 实际只影响一行日志。
    // 精度验收口径（路径 ≤1m）下也不需要"提前报到达、不停车"，
    // 故整段删除；isSoftArrived() 恒为 false，CommandRouter 侧两处引用
    // 自动退化为"未软到达"。
    // ============================================================

    // 超时判定（硬到达，必然停车）
    if (_timeoutMs > 0 && (now - _startMs) > _timeoutMs)
    {
        finishHard(DogProtocol::MR_TIMEOUT,
                   QStringLiteral("导航超时 %1ms").arg(_timeoutMs));
        return;
    }

    // 防跑飞（硬到达，必然停车）
    if (_startDist <= 0.0)
        _startDist = dist;
    // 【2026-12-21 19:00 现场 · task4 / task22 / task53 三次"偏离目标过远"误停车】
    // 现象：三条任务都在换到第 2 段（10.70m 长段）之后整整 2.00s 报
    //   task4  18:57:19.548 换点 → 18:57:21.549 偏离 9.4m
    //   task22 18:57:30.247 换点 → 18:57:32.255 偏离 7.3m
    //   task53 18:59:35.048 换点 → 18:59:37.050 偏离 9.3m
    // 而换点前一刻的日志是干净的：航向偏差 1.7°、横距 0.14m、局部残差 0.8° ——
    // 狗一直是贴着段线走的，根本没跑飞。
    // 根因：_startDist 只在 startPath 清一次，换点不清，于是它还停在
    // "第 1 段起点到第 1 点的 1.29m"，门限算成 qMax(3.87, 3.0)=3.87m；
    // 换点后 dist 一跳成段长 10.9m（正常值），立刻超门限，2s 定时器走完就硬停。
    // 门限本身也改成"本段起点距离 + 相对余量"，不再用 3× 这种乘法：
    //   余量 = max(3.0m, min(0.35×startDist, 10.0m))
    //   补段 0.76m → 3.76m（12-20 task12 那次绕出去 8m 的口子仍堵着）
    //   2.1m 段 → 5.1m ；10.7m 段 → 14.4m
    // 配合 beginLeg 里每段清零 _startDist，换点不再继承上一段的基准。
    const double escapeLimit = _startDist + qMax(3.0, qMin(_startDist * 0.35, 10.0));
    if (dist > escapeLimit)
    {
        if (_escapeSinceMs == 0)
            _escapeSinceMs = now;
        else if (now - _escapeSinceMs > 2000)
        {
            // 【失败冷却】记下这次硬停车的时刻与末点：服务端惯于在失败后 1s 内
            // 把同一末点重新下发一遍，这里是唯一能挡住"停一秒又开走"的地方。
            _abortMs = now;
            _abortGoal = _path.isEmpty() ? QPointF(_targetX, _targetY) : _path.last();
            finishHard(DogProtocol::MR_FAILED,
                       QStringLiteral("偏离目标过远（%1m），已停车").arg(dist, 0, 'f', 1));
            return;
        }
    }
    else
    {
        _escapeSinceMs = 0;
    }

    // 【走反修正】目标方位角必须与顺时针口径的 yaw 同向，否则误差被镜像
    const double targetYaw = navBearing(dy, dx);
    const double yawErr = radStd(targetYaw - yaw);

    // 目标在侧后方且允许倒退时，改为机尾对准目标、后退接近
    const bool backward = _params.allowBackward && std::fabs(yawErr) > (PI / 2.0);
    const double headingErr = backward ? radStd(yawErr - PI) : yawErr;

    // ============================================================
    // 大角度掉头方向锁：
    //   |headingErr| 接近 180° 时，角度归一化会在 ±π 处翻符号，
    //   P 控制随之反向，现场表现为 turnJoy 在 -1/+1 间抖动、狗原地绕圈。
    //   这里在 |误差|>170° 时锁定初始转向方向并把误差连续展开，
    //   转到 |误差|<90° 后自动解除。
    // ============================================================
    if (!backward && std::fabs(headingErr) > 170.0 * PI / 180.0)
    {
        if (_turnDirLock == 0)
            _turnDirLock = (headingErr > 0.0) ? 1 : -1;
    }
    else if (std::fabs(headingErr) < 90.0 * PI / 180.0)
    {
        _turnDirLock = 0;
    }
    double headingErrCont = headingErr;
    if (_turnDirLock > 0 && headingErrCont < 0.0)
        headingErrCont += 2.0 * PI;
    else if (_turnDirLock < 0 && headingErrCont > 0.0)
        headingErrCont -= 2.0 * PI;

    // ============================================================
    // 诊断日志（5Hz 限流）：定位"目标在正前方却转向"。
    // 判读方法：
    //   headingErr ≈ 0      → 坐标/航向基准一致，转向来自别处（步态/输出层）
    //   headingErr 恒定偏移 → yaw 与 dx/dy 不在同一坐标基准（差量即偏移角）
    //   headingErr 反复跳变 → 原始局部 yaw 或里程计反馈跳变
    // ============================================================
    if (_params.debugLog && now - _dbgLastMs >= 200)
    {
        _dbgLastMs = now;
        qInfo().noquote() << QStringLiteral(
            "[NvDbg] task=%1 local(%2,%3) yaw=%4° dist=%5m "
            "dxy(%6,%7) targetYaw=%8° headingErr=%9° "
            "mode=%10 phase=%11 vx=%12 yawRate=%13°/s%14")
            .arg(_taskId)
            .arg(localX, 0, 'f', 2).arg(localY, 0, 'f', 2)
            .arg(yaw * kRad2Deg, 0, 'f', 1)
            .arg(dist, 0, 'f', 2)
            .arg(dx, 0, 'f', 2).arg(dy, 0, 'f', 2)
            .arg(targetYaw * kRad2Deg, 0, 'f', 1)
            .arg(headingErr * kRad2Deg, 0, 'f', 1)
            .arg(_params.steeringMode == Steering_PurePursuit
                     ? QStringLiteral("PP")
                     : (_params.steeringMode == Steering_SimpleLeg
                            ? QStringLiteral("SIMPLE") : QStringLiteral("ATG")))
            .arg(static_cast<int>(_phase))
            .arg(bodyVx, 0, 'f', 2)
            .arg(yawRate * kRad2Deg, 0, 'f', 1)
            .arg(yawGated ? QStringLiteral(" 航向跳变抑制") : QString());
    }

    // ============================================================
    // 第一步：各分支只产出"原始期望速度 vDesRaw"和转向 turnRate，
    // 不做速度平滑、不做闭环。所有 vDesRaw 最后统一过 smoothVDes()
    // —— 这是经验 100000659 的核心：单一决策出口，避免多分支隐式覆盖。
    // ============================================================
    double vDesRaw = 0.0;   // 原始期望速度（方向为正前方，backward 在最后统一取反）
    double turnRate = 0.0;

    // ============================================================
    // 【整段路径·换点转正】转角过大时强制一段原地对准：
    // Pure Pursuit 本身不停车，这里用 _pathTurnAlign 压住速度（只留 creep），
    // 等航向误差回到容差内（或超 8s 兜底）再交还给常规控制，
    // 避免换点瞬间"带着 90° 偏差冲出去"。
    // ============================================================
    const bool pathTurnHold =
        _pathTurnAlign && std::fabs(headingErr) > _params.headingToleranceRad;
    const qint64 pathTurnLimitMs =
        (_params.alignStartTimeoutMs > 0) ? _params.alignStartTimeoutMs : 8000;
    if (_pathTurnAlign
        && (!pathTurnHold
            || QDateTime::currentMSecsSinceEpoch() - _pathTurnAlignMs > pathTurnLimitMs))
    {
        const qint64 usedMs = QDateTime::currentMSecsSinceEpoch() - _pathTurnAlignMs;
        _pathTurnAlign = false;
        _alignCreepActive = false;
        // 转正结束直接进 Move：别让下面的 Phase_Align 分支再评估一次
        // （那里 alignTimeout 用的是任务启动时刻，早已超时，会把 state 搞乱）
        _phase = Phase_Move;
        qInfo().noquote() << QStringLiteral(
            "[Navigator] 换点转正结束 task%1 残余偏差%2°%3")
            .arg(_taskId)
            .arg(headingErr * kRad2Deg, 0, 'f', 1)
            .arg(usedMs > pathTurnLimitMs ? QStringLiteral("（超时放行）") : QString());
    }

    // ============================================================
    // 【分段直线模式】整段路径默认走这里，与 Pure Pursuit / _pathTurnAlign 分离：
    //   航向 = 陀螺闭环（零延迟）· 速度 = 下发值（开环）· 位置只做横距慢修正。
    // ============================================================
    // 【2026-12-01 PathLegMode 分支入口确认日志】
    // 多次狗绕圈后确认：PathLegMode 分支是否走到是所有修改的前提——
    // 如果没走到，updateLeg 里的 turnRate=0、extBias 锁、spinDampK 全白做。
    // 加一条静态计数，每次新任务（_taskId 变）打一次，避免刷屏。
    static quint32 _lastConfirmTask = 0;
    if (_taskId != _lastConfirmTask)
    {
        _lastConfirmTask = _taskId;
        qInfo().noquote() << QStringLiteral(
            "[Nav] PathLegMode 确认 task%1：pathMode=%2 pathLegMode=%3 "
            "steeringMode=%4 phase0=%5 _path.size=%6")
            .arg(_taskId)
            .arg(_pathMode ? "true" : "false")
            .arg(_params.pathLegMode ? "true" : "false")
            .arg(_params.steeringMode == Steering_PurePursuit
                     ? "PP"
                     : (_params.steeringMode == Steering_SimpleLeg ? "SIMPLE" : "ATG"))
            .arg(_phase)
            .arg(_path.size());
    }
    if (_pathMode && _params.pathLegMode)
    {
        updateLeg(localX, localY, yaw, yawRate, dist, vDesRaw, turnRate, now);
    }
    else if (_pathTurnAlign)
    {
        // 前进量必须压过前进轴死区 MinAxisOut=0.22：0.15 实发下去狗端进不了 walk，
        // 转向打满也只在原地打滑。现场对照同一份代码 55°/s 与 0.19°/s 两个极端，
        // 差别就是有没有进 walk 步态。
        vDesRaw = qMax(_params.alignCreepSpeed, _params.rotateCreepFwd);
        _alignCreepActive = true;
        turnRate = clamp(_params.kpAlign * headingErrCont - _params.kdAlign * yawRate,
                         -_params.maxTurnRate, _params.maxTurnRate);
        // 起转补偿：与原地旋转同源——腿足静止摩擦大，PD 算出来的
        // 0.05~0.1rad/s 推不动，偏差还大又没转起来时抬到起转量级
        const double kickRate = _params.rotateKickJoy * _params.joyTurnScale;
        if (_params.rotateKickJoy > 0.0
            && std::fabs(headingErr) > _params.rotateKickBandDeg * PI / 180.0
            && std::fabs(yawRate) < (25.0 * PI / 180.0)
            && std::fabs(turnRate) < kickRate)
        {
            turnRate = (headingErr >= 0.0 ? 1.0 : -1.0) * kickRate;
        }
    }
    else if (_params.steeringMode == Steering_PurePursuit)
    {
        // ============================================================
        // 【Pure Pursuit + 起步转正】
        // 原实现这里直接 `_phase = Phase_Move`，等于把 start() 里设的
        // Phase_Align 当场抹掉 → 每段开头带着 90° 偏差冲出去。现场 8 段
        // 2 点路径拼出来的四边形，每条边都在画弓，就是这个原因。
        // 现在：起步先原地把朝向转到位（只给微量 creep 维持狗端 walk 步态），
        // 误差回到 alignStartToleranceDeg 内再交给 PP。代价是每段多 1.5~3s。
        // 超时兜底：超过 alignStartTimeoutMs 直接放行，避免打滑卡死在这里。
        // ============================================================
        if (_phase == Phase_Align)
        {
            const bool alignTimeout =
                (_params.alignStartTimeoutMs > 0)
                && (QDateTime::currentMSecsSinceEpoch() - _startMs > _params.alignStartTimeoutMs);
            // 短段跳过起步转正：剩余 ≤2.5m 的段，转正 2~3s 往往比走完还慢
            // （现场 1.13m 的段花了 9s，其中转正占掉 1/3），观感就是"左走走右走走"。
            // 【2026-11-27 60° → 15°】60° 太松：2m 段带 50° 偏差冲出去，PP 只能把
            // 直段走成弧，横向必然超 1m。精度优先，20° 以上一律先转正再走。
            const bool bigTurn =
                std::fabs(headingErr) > _params.pathTurnStopRad;
            const bool shortSegSkip =
                !bigTurn && dist <= 2.5 && std::fabs(headingErr) < (15.0 * PI / 180.0);
            if (!alignTimeout && !shortSegSkip
                && std::fabs(headingErr) > _params.alignStartToleranceDeg * PI / 180.0)
            {
                if (!_alignStartLogged)
                {
                    _alignStartLogged = true;
                    _alignDoneLogged = false;
                    qInfo().noquote() << QStringLiteral(
                        "[Navigator] 进入原地对准 task%1 偏差%2°（阈值%3°）：先转正，转好再交给 PP")
                        .arg(_taskId)
                        .arg(headingErr * kRad2Deg, 0, 'f', 1)
                        .arg(_params.alignStartToleranceDeg, 0, 'f', 1);
                }
                // 【纯原地转】Nav/AlignPureRotate=1 时不再恒定给 creep。
                // 现场 16:07 段实测：转向真正起来后（gyro_z 45°/s、1 秒转 43°）
                // 前进量已经掉到 0.2，转速仍有 33°/s —— 说明转起来之后不需要
                // 一直推着走。而完全 fwd=0 时腿足不执行转向（16:06:40 段
                // forward=0 + 满舵 8 秒，位置与 yaw 一动不动）。所以这里分两档：
                //   已转起来（>20°/s）→ forward 归零，纯原地；
                //   还没起来 → 每 1.2s 给 0.3s 的 creep 脉冲破摩擦。
                _alignCreepActive = true;
                if (_params.alignPureRotate)
                {
                    const double yawDeg = std::fabs(yawRate) * kRad2Deg;
                    // 【完全不动】既没转（|yawRate|<2°/s）也没走（|bodyVx|<0.03），
                    // 说明 0.3s/1.2s 的脉冲 creep 破不开静摩擦。
                    // 16:40:42 段实测：turnJoy=-1 连发 12s、forward 只在脉冲窗给
                    // 0.375，陀螺始终 -0.2°/s、bodyVx=0、位置一动不动 → 对准 12s
                    // 超时，带 91° 偏差进 PP，再被"空转脱困"归零前进量 → 又 8s 超时，
                    // 整段 30s 没有任何位移。这里连续 1.5s 无运动就改持续 creep，
                    // 一旦转起来/走起来立刻回到脉冲口径。
                    if (yawDeg < 2.0 && std::fabs(bodyVx) < 0.03)
                    {
                        if (_alignNoMoveMs == 0)
                            _alignNoMoveMs = now;
                    }
                    else
                    {
                        _alignNoMoveMs = 0;
                    }
                    const bool needContinuous =
                        _alignNoMoveMs != 0 && (now - _alignNoMoveMs) > 1500;
                    if (yawDeg > 20.0)
                    {
                        // 【2026-11-29 不再归零】本平台 forward=0 时腿足不执行转向
                        // （16:06:40 段实测：forward=0 + 满舵 8 秒，位置与 yaw 一动不动）。
                        // 原来"转起来就归零"实际跑成锯齿循环：
                        //   脉冲推 → 转速升过 20°/s → 归零 → 停转 → 掉回 2°/s → 再推，
                        // 现场"只有狗头来回扭""对准 12s 超时带 91° 偏差进 PP"就是这么来的。
                        // 改为保持最小维持量：walk 步态连续、转速连续，才能收进 3° 容差。
                        // 必须用 rotateCreepHoldFwd（默认 0.22，高于狗端 0.2 的丢弃门限）；
                        // 给 0.12 会被狗端直接丢掉，等于又回到"不动"。
                        // 代价：对准期间走 0.22m/s 的小弧（3 秒约 0.66m，半径 ~0.4m）。
                        vDesRaw = (_params.rotateCreepHoldFwd > 0.0)
                                      ? _params.rotateCreepHoldFwd
                                      : qMin(_params.rotateCreepFwd, 0.22);
                        _alignKickMs = 0;
                    }
                    else if (needContinuous)
                    {
                        vDesRaw = _params.rotateCreepFwd;
                    }
                    else
                    {
                        if (_alignKickMs == 0)
                            _alignKickMs = now;
                        vDesRaw = (((now - _alignKickMs) % 1200) < 300)
                                       ? _params.rotateCreepFwd : 0.0;
                    }
                }
                else
                {
                    vDesRaw = _params.rotateCreepFwd;
                }
                turnRate = clamp(_params.kpAlign * headingErrCont - _params.kdAlign * yawRate,
                                 -_params.maxTurnRate, _params.maxTurnRate);
                // 起转补偿：和原地旋转同一个物理原因——腿足静止摩擦大，P 律算出来的
                // 0.05~0.1rad/s 推不动；现场 41° 的偏差 6 秒只转掉 11.6° 就超时放行，
                // 带着 29° 偏差进 PP，于是"怎么走都转不过去"。
                // 偏差还大、狗又没转起来时，把角速度抬到起转量级（rotateKickJoy × joyTurnScale）。
                const double kickRate = _params.rotateKickJoy * _params.joyTurnScale;
                if (_params.rotateKickJoy > 0.0
                    && std::fabs(yawRate) < (25.0 * PI / 180.0)
                    && std::fabs(turnRate) < kickRate)
                {
                    turnRate = (headingErr >= 0.0 ? 1.0 : -1.0) * kickRate;
                }

                // ---- 满舵无响应检测（只告警，不自动改动作）----
                // 现场 18:39 段：turnJoy 饱和 1 连发 12s，gyro_z 恒 -0.2°/s、
                // raw yaw 12 秒只漂 2.6°、位置 0.00m —— 指令已发出、狗体没执行。
                // 日志里原本没有任何提示，只能人工逐行比对才发现，补一条明确告警，
                // 与 [MatrixDog] 下发回显对照即可判定是"终端没发"还是"狗端没执行"。
                const double turnNorm = (_params.maxTurnRate > 1e-6)
                                            ? std::fabs(turnRate) / _params.maxTurnRate : 0.0;
                const bool cmdSaturated = (turnNorm >= 0.95);
                const bool noRotation = std::fabs(yawRate) < (2.0 * PI / 180.0);
                if (cmdSaturated && noRotation)
                {
                    if (_alignStallMs == 0)
                        _alignStallMs = now;
                }
                else
                {
                    _alignStallMs = 0;
                }
                if (_alignStallMs != 0 && (now - _alignStallMs) >= 3000
                    && (now - _alignStallLogMs) >= 5000)
                {
                    _alignStallLogMs = now;
                    qWarning().noquote()
                        << QStringLiteral("[Nav] 满舵无响应 task%1：舵量饱和已 %2s，"
                                          "狗体角速度仅 %3°/s（指令在发、狗体不转："
                                          "查狗端 stand/walk 状态或 MATRiX 与 SDK 双控抢权）")
                               .arg(_taskId)
                               .arg((now - _alignStallMs) / 1000.0, 0, 'f', 1)
                               .arg(std::fabs(yawRate) * kRad2Deg, 0, 'f', 2);
                }
            }
            else
            {
                _alignCreepActive = false;
                if (_alignStartLogged && !_alignDoneLogged)
                {
                    _alignDoneLogged = true;
                    qInfo().noquote() << QStringLiteral(
                        "[Navigator] 原地对准结束 task%1 残余偏差%2°%3")
                        .arg(_taskId)
                        .arg(headingErr * kRad2Deg, 0, 'f', 1)
                        .arg(alignTimeout ? QStringLiteral("（超时放行）") : QString());
                }
                _phase = Phase_Move;
                computePurePursuit(dx, dy, yaw, dist, bodyVx, vDesRaw, turnRate, yawRate);
                applyArriveDecay(vDesRaw, decayDist);
            }
        }
        else
        {
            computePurePursuit(dx, dy, yaw, dist, bodyVx, vDesRaw, turnRate, yawRate);
            applyArriveDecay(vDesRaw, decayDist);   // 收油衰减（整段路径按到终点算）
        }
    }
    else if (_phase == Phase_Align && std::fabs(headingErr) > _params.headingToleranceRad)
    {
        // 对准阶段：MATRiX walk 需 forward≠0 才执行转向，带一个最小 creep 速度，
        // 实现"边走边转"。
        // 【信任基线版 2026-11-30】原来固定给 alignCreepSpeed(0.25) —— 一进这个
        // 分支速度就从 2m/s 掉到 0.25。现在给 1.0（仍高于狗端 0.2 丢弃门限），
        // 大角度转向时不停步。
        // 【2026-12-20 17:53 现场 · 近距绕圈】补段任务（限速 0.35、到位 0.18m）
        // 走的就是这个分支：vDes=0.35，实测 vx 0.21、|yawRate| 46°/s ⇒ 转弯半径
        // ≈0.26m，绕圈半径 0.33~0.66m，全在 0.18m 的到位圈外面；而绕圈时目标
        // 方位角跟着一起转，headingErr 被顶死在 75~95°，永远出不了对准阶段 ——
        // task56 补段 41s 转了 5 圈多，剩余只从 0.706m 缩到 0.481m，最后被取消。
        // 现在：距目标 ≤0.8m 且偏差 >45° 时只留破腿足静摩擦的 creep（0.06，
        // 与 SimpleLeg 对准同一口径），先把机头转正，再由直行段走进半径。
        const bool nearOrbit = (dist <= 0.80)
                               && (std::fabs(headingErr) > (45.0 * PI / 180.0));
        vDesRaw = nearOrbit ? qMin(0.06, _maxSpeed) : qMin(1.00, _maxSpeed);
        // P + D：yawRate 阻尼抑制真狗约 38° 的停转惯性过冲；
        // 误差用连续展开值，掉头时不会在 ±180° 处反向
        turnRate = clamp(_params.kpAlign * headingErrCont - _params.kdAlign * yawRate,
                         -_params.maxTurnRate, _params.maxTurnRate);
    }
    else
    {
        _phase = Phase_Move;
        // 直行中航向偏差超过 reAlign 阈值：不再整段退回对准。
        // 原实现一旦超阈值就把 _phase 打回 Align、速度压到 creep，等于"停下重转"；
        // 短段上每 1~2 秒触发一次，观感就是"左走走右走走"（现场 13 段触发了 110 次
        // phase 2↔3 交替）。
        // 【信任基线版 2026-11-30】原来这里把速度砍到 45%（2m/s → 0.9），是
        // "下发多少走多少"的又一处违背。现在保持下发速度、满舵纠偏 ——
        // 慢下来并不会让狗更直，反而 PP 的横向修正量变小。
        const bool bigDev = std::fabs(headingErr) > _params.reAlignThresholdRad;
        if (bigDev)
        {
            // ============================================================
            // 【2026-12-20 18:08 现场 · task12 补段绕圈 38.6s】这里原来是
            // "保持下发速度 + 满舵纠偏"。补段限速 0.35，实测 vx 0.66、
            // yawRate 50°/s ⇒ 转弯半径 0.6~0.76m，狗绕着末点画圈；而绕圈时
            // 末点方位角跟着一起转，headingErr 被顶死在 30~150°，永远回不到
            // reAlign 阈值内 ⇒ 满舵+全速的正反馈极限环：38.6s 跑出 ~25m，
            // 离点最远 8.07m，绕了 1.5 圈才碰巧进 0.30m 圈（对照 task10/14
            // 的同类补段只要 3s）。
            // 现在：距目标 ≤1.5m 且偏差 >45° → 只留破腿足静摩擦的 creep
            // 0.06 m/s，先把机头在到位圈外转正，再由直行段走进圈。
            // （与对准段 nearOrbit、SimpleLeg 对准分支同一口径，别三处不一致）
            // ============================================================
            const bool nearOrbit = (dist <= 1.50)
                                   && (std::fabs(headingErr) > (45.0 * PI / 180.0));
            // 【2026-12-21 19:27 现场 · task17 第 2 段】
            // 换点时带着 38.4° 偏差"直接直行"，2m 处偏差 -35° 走的就是这一支：
            // 满舵（63°/s）+ 全速 1.20m/s ⇒ 转弯半径 v/ω≈1.09m，3m 短段上
            // 单次纠偏就切出 0.8m 横距（日志 0.39→0.84 还在涨），狗直奔掩体。
            // SimpleLeg 的方向是锁死的段方向，慢下来转弯半径就小 —— 与 11-30
            // 那句"慢下来不会更直"（针对 PurePursuit 的横向修正量）不冲突。
            // 现在：距离 ≤4m 的近距离纠偏把速度夹到 0.60m/s（半径 0.55m，
            // 横向切出量约 0.3m）；4m 以外仍按原口径全速满舵。
            double bigDevSpeed = _maxSpeed;
            if (dist <= 4.00)
                bigDevSpeed = qMin(_maxSpeed, 0.60);
            vDesRaw = nearOrbit ? qMin(0.06, _maxSpeed) : bigDevSpeed;
            applyArriveDecay(vDesRaw, decayDist);
            turnRate = (headingErr >= 0.0 ? 1.0 : -1.0) * _params.maxTurnRate;
        }
        else
        {
            // ============================================================
            // 【固定速度巡航】vDesRaw = _maxSpeed
            // —— Cruise 模式硬切 2.0 m/s
            // —— Profile 模式由 smoothVDes 逐步加速到 2.0
            // ============================================================
            vDesRaw = _maxSpeed;

            // ============================================================
            // 【收油衰减 · 两种模式都强制启用】
            // 没有收油衰减的话，快速巡航到终点狗冲过目标后目标方向反向、
            // 大转向 180°、站不稳——这就是之前删掉收油段导致的 bug。
            // ============================================================
            applyArriveDecay(vDesRaw, decayDist);

            // 航向保持输出死区：航向误差在容差内直接输出 0，抵抗 IMU yaw 微抖动
            double yawHoldOut = clamp(_params.kpHoldYaw * headingErr - _params.kdAlign * yawRate,
                                      -_params.maxTurnRate, _params.maxTurnRate);
            if (std::fabs(headingErr) < _params.holdYawOutDeadzoneRad)
                yawHoldOut = 0.0;
            turnRate = yawHoldOut;
        }
    }

    // ============================================================
    // 【原地空转脱困】仅 Pure Pursuit。
    // 曲率律 ω=2v·sinα/Ld 的前提是"狗真的按 v 前进"：一旦打滑原地转，
    // 位置不动→α 不变→指令不变，就是现场看到的"原地画圈找不到去向"。
    // 判据：转向大 + 期望前进 + 实测几乎不动，持续 ppStuckSec。
    // 处置：前进量归零、方向饱和转向，先把朝向拧到 ppStuckExitDeg 以内；
    // 对准段最长 8s，避免狗本身转不动时永久卡死。
    // ============================================================
    if (_params.steeringMode == Steering_PurePursuit && _params.ppStuckSec > 0.0
        && !(_pathMode && _params.pathLegMode))
    {
        const bool spin = std::fabs(turnRate) >= _params.ppStuckTurnMin
                       && vDesRaw >= _params.ppStuckFwdMin
                       && std::fabs(bodyVx) <= _params.ppStuckVxMax
                       // 【必须真的在转】判据原来看的是"指令转向量"，
                       // 16:40:58 段狗既没走也没转（yawRate≈0），指令 turnJoy=-1
                       // 照样被判成"原地空转"→ 前进量归零 → 更转不动。
                       // 空转的定义是"转得起来、走不出去"，必须用实测角速度。
                       && std::fabs(yawRate) >= _params.ppStuckTurnMin;
        if (spin)
        {
            if (_stuckSinceMs == 0)
                _stuckSinceMs = now;
        }
        else if (!_stuckAlign)
        {
            _stuckSinceMs = 0;
        }

        if (!_stuckAlign && _stuckSinceMs != 0
            && (now - _stuckSinceMs) >= static_cast<qint64>(_params.ppStuckSec * 1000.0))
        {
            _stuckAlign = true;
            _stuckAlignSinceMs = now;
            qWarning().noquote() << QStringLiteral(
                "[Nav] 原地空转 %1s（turnJoy 有输出但位置不动）：前进量归零，先原地对准，"
                "朝向误差 %2°")
                .arg((now - _stuckSinceMs) / 1000.0, 0, 'f', 1)
                .arg(headingErr * 57.29577951308232, 0, 'f', 1);
        }

        if (_stuckAlign)
        {
            const bool aligned = std::fabs(headingErr) < (_params.ppStuckExitDeg * PI / 180.0);
            const bool giveUp = (now - _stuckAlignSinceMs) > 8000;
            if (aligned || giveUp)
            {
                qWarning().noquote() << QStringLiteral(
                    "[Nav] 对准段结束%1：朝向误差 %2°，恢复 Pure Pursuit")
                    .arg(giveUp ? QStringLiteral("（超时放行）") : QString())
                    .arg(headingErr * 57.29577951308232, 0, 'f', 1);
                _stuckAlign = false;
                _stuckSinceMs = 0;
            }
            else
            {
                // 前进量不能给 0：本平台 forward=0 时腿足不执行转向
                //（16:40 段 forward=0 + 满舵 12s，位置与 yaw 完全不动）。
                // 用最小 creep 维持 walk，让它真的能拧到目标朝向。
                vDesRaw = (_params.rotateCreepHoldFwd > 0.0)
                              ? _params.rotateCreepHoldFwd
                              : _params.rotateCreepFwd;
                turnRate = (headingErr >= 0.0 ? 1.0 : -1.0) * _params.maxTurnRate;
            }
        }
    }

    // ============================================================
    // 【接近容差减速带】仅 AlignThenGo 需要
    // |headingErr| 进入 alignSlowBandRad 后把转向角速度压到
    // alignSlowMaxTurnRate 以内：真狗撤舵后仍有 30~40° 惯性，
    // 满舵冲进 10/20° 容差必然过冲反向，于是来回摆。
    // PurePursuit 下 |α|<25° 是正常巡航区间，压到 0.4 rad/s 会导致
    // 曲率不足、切弯严重滞后，所以这里必须跳过。
    // ============================================================
    if (_params.steeringMode == Steering_AlignThenGo
        && std::fabs(headingErr) < _params.alignSlowBandRad)
        turnRate = clamp(turnRate, -_params.alignSlowMaxTurnRate,
                         _params.alignSlowMaxTurnRate);

    // backward 统一取反（放在收油衰减之后，避免与衰减率混淆）
    // 注意：PurePursuit 内部已经按 sin(α) 自动处理了倒车符号，不能再取反一次
    if (_params.steeringMode == Steering_AlignThenGo && backward)
        vDesRaw = -vDesRaw;

    // ============================================================
    // 【航向不可信 → 现实速度压到 0.5m/s · 2026-12-21 17:49 现场】
    // 那次差分航向与里程计航向的绝对差从 0.1° 变成 37→58°，狗的腿足内环
    // 按错航向跑：指令 turnJoy −0.219、偏差 −1.7°，实测 −57°/s，2 秒横距
    // 0.65→2.71m，1.49m/s 撞上障碍物（vx 被硬挡到 0，pitch −19.9°）。
    // 航向对不上时唯一"一定安全"的动作是慢下来：方向错了走得越快偏得越远。
    // 只压现实速度、不动转向、不打断对准（降速可逆，停车要重启任务）。
    // ============================================================
    if (_yawSuspect)
    {
        if (vDesRaw > 0.50)
            vDesRaw = 0.50;
        else if (vDesRaw < -0.50)
            vDesRaw = -0.50;
    }

    // ============================================================
    // 第二步：统一平滑出口 —— 两种模式只在这里区分
    // ============================================================
    const double vDesSmoothed = smoothVDes(vDesRaw, now);

    // ============================================================
    // 第三步：速度闭环 + 摇杆转换 + 死区补偿 —— 统一出口
    // 速度闭环按 vDesSmoothed 符号限制在同向半边，避免 vDes=0 时反向刹车
    // ============================================================
    const double vFb = vDesSmoothed + _params.kpVel * (vDesSmoothed - bodyVx);
    // ============================================================
    // 【闭环输出上限必须是"摇杆到顶"，不能是"下发限速"】
    // 2026-11-30 18:42 现场：下发 2.00m/s、`FullStickMps=3.0` → 摇杆 0.667，
    // 而这条狗在 0.667 摇杆上只有 1.2m/s（机体系 vx 1.18~1.24、差分相邻帧
    // 位移 1.18m/s，两者一致）。闭环算出 vFb = 2.0 + 0.5×(2.0−1.2) = 2.4，
    // 但上限卡在 _maxSpeed=2.0 被砍回 2.0 → 摇杆永远是 0.666667（日志里
    // 30 秒一个数都没变），闭环看得到"慢了 0.8m/s"却一点补不上去。
    // 现在上限取"满摇杆能兑现的速度"（m/s 模式 = FullStickMps），闭环才有
    // 权限把摇杆继续往上推，直到实测速度追上下发值；超调时也能靠 kpVel 回退。
    // ============================================================
    const double vCmdCap = qMax(_maxSpeed,
                                (_params.joyCmdIsMps && _params.fullStickMps > 1e-3)
                                    ? _params.fullStickMps : _maxSpeed);
    double fwdCmd = (vDesSmoothed >= 0.0)
                        ? clamp(qMax(0.0, vFb), 0.0, vCmdCap)
                        : clamp(qMin(0.0, vFb), -vCmdCap, 0.0);

    // ---- 摇杆增益自适应 ----
    // SetRemote 收的是归一化量，"1.0 摇杆 = 多少 m/s"在同一台狗上也会随
    // 地面材质/电量/档位变化。用上一帧实际下发的摇杆量和本帧实测 bodyVx
    // 反算真实增益，慢速一阶跟随替代固定的 joyLinearScale。
    // 只在"指令与速度同号且幅度够大"时采样，避免倒车/打滑污染。
    // 【关键】摇杆已经打满(|fwdJoy|≥0.90)时不采样：此时 fwdJoy 被 clamp 到 1.0，
    // observed=bodyVx/1.0 只是"执行器最大速度"，不是线性增益。学进去会把
    // gain 锁死在 1.0（实测摇杆 1.0→1.0m/s），于是服务端下发 2.0 永远兑现不了。
    if (_params.joyGainAdaptEnable && !_params.joyCmdIsMps
        && std::fabs(_lastFwdJoy) > 0.15
        && std::fabs(_lastFwdJoy) < 0.90
        && std::fabs(bodyVx) > 0.05 && _lastFwdJoy * bodyVx > 0.0)
    {
        const double observed = std::fabs(bodyVx) / std::fabs(_lastFwdJoy);
        if (observed > _params.joyGainMin * 0.5 && observed < _params.joyGainMax * 1.5)
        {
            _joyGain += (observed - _joyGain) * _params.joyGainTau;
            _joyGain = clamp(_joyGain, _params.joyGainMin, _params.joyGainMax);
        }
    }

    // 【单位换算：m/s → 归一化摇杆】狗端 action 协议的 forward 是 [-1,1]
    // （MatrixDogClient::sendRemote 末尾 clamp ±1.0）。导航内部 vDes 是 m/s，
    // 必须除以"满摇杆对应多少 m/s"才能落到协议的真实量程：
    //   原来 gain 恒 1.0，等于假设"1 m/s 对应 1.0 摇杆"——2.0m/s 原样写成
    //   forward=2.0 被 clamp 回 1.0，1.5/1.8 同样被砍成 1.0；
    //   所有 1.0~2.0 的指令都退化成满摇杆（服务端要 1.5 实际跑 1.4），
    //   "下发多少就走多少"在输出这一层就已经不成立。
    //   现在 gain = FullStickMps（当前档位满摇杆的实测 m/s）：
    //   2.0 → 1.43 → clamp 1.0（满速）；1.2 → 0.86（真正按比例走）。
    double gain = _params.joyLinearScale;
    if (_params.joyCmdIsMps)
        gain = (_params.fullStickMps > 1e-3) ? _params.fullStickMps : 1.0;
    else if (_params.joyGainAdaptEnable && _joyGain > 1e-3)
        gain = _joyGain;

    // 输出永远是归一化摇杆量，上下限 ±1.0（m/s 模式已在上一步除过 gain）
    // 【原始单位直通 2026-12-07】JoyCmdIsMps=false 且 JoyMaxOut>1 时，允许把内部
    // m/s 原样写到轴上（不做 /FullStickMps、不做 ±1.0 限幅），专门用来验证狗端
    // SetRemote/JSON 摇杆轴的线速度轴到底是"归一化[-1,1]"还是"物理 m/s"：
    //   发 2.0 → 实测≈2.0 = m/s 口径；实测仍≈1.4 = 归一化口径（被狗端夹住）。
    // 默认 JoyMaxOut=1.0，走不到这个分支，行为不变。
    const double kFwdCmdMax = (!_params.joyCmdIsMps && _params.joyMaxOut > 1.0)
                                  ? _params.joyMaxOut : 1.0;
    double fwdJoy = clamp(fwdCmd / gain, -kFwdCmdMax, kFwdCmdMax);

    // ============================================================
    // 【直行自转抑制】
    // 高速 walk 步态左右腿不同步，狗会自己越转越快（现场实测 2m/s 时
    // 自旋 50°/s、10 秒转 180°，轨迹成半径 1.8m 的圆弧）。
    // 这里加一层纯内环：指令没让人转、狗却在转，就按实测角速度反号补舵。
    // 符号已核对：yawRate 与 turnRate 同口径（都为顺时针为正），
    // 因此阻尼必须是 turnRate += -K·yawRate（命令与当前转向相反）。
    // ============================================================
    const bool movingPhase = (_phase == Phase_Move || _phase == Phase_Idle);
    // 简单版用「刹车曲线 + 差分转速前瞻」自己闭环，转向量按偏差连续给，
    // 不再叠一层单位增益阻尼（那会把闭环平衡点推回 20~25°，
    // 12-04 日志里直行段 ±30°/s 的蛇形就是它造成的）。
    const bool simpleCtl = (_params.steeringMode == Steering_SimpleLeg
                            && _pathMode && _params.pathLegMode);
    if (movingPhase && !simpleCtl && _params.spinDampK > 0.0
        && std::fabs(yawRate) > (8.0 * PI / 180.0))
    {
        const double dampTurn = -_params.spinDampK * yawRate;
        turnRate = clamp(turnRate + dampTurn,
                         -_params.maxTurnRate, _params.maxTurnRate);
        // 触发诊断：spinDampK 在跑！yawRate 输入和 dampTurn 输出一目了然
        // 条件：每秒打一次，避免刷屏
        static qint64 _lastSpinLog = 0;
        if ((now - _lastSpinLog) > 500)
        {
            _lastSpinLog = now;
            qInfo().noquote() << QStringLiteral(
                "[SpinDamp] 触发！yawRate=%1°/s dampTurn=%2°/s turnRate=%3°/s "
                "→ turnJoy=%4")
                .arg(yawRate * kRad2Deg, 0, 'f', 1)
                .arg(dampTurn * kRad2Deg, 0, 'f', 1)
                .arg(turnRate * kRad2Deg, 0, 'f', 1)
                .arg(turnRate / _params.joyTurnScale, 0, 'f', 3);
        }
    }

    double turnJoy = clamp(turnRate / _params.joyTurnScale, -1.0, 1.0);

    // ---- 转向指令斜率限制（只在 Pure Pursuit 直行段生效）----
    // 现场（2026-11-25 15:53 直线段）：陀螺实测 ±60°/s、约每秒翻转一次，
    // 轨迹走成蛇形。除了限速过高，另一半原因是误差反号时转向指令瞬间从
    // +0.73 跳到 -0.73，腿足惯性跟不上，于是又过冲回来 —— 闭环里这就是极限环。
    // 限斜率后每拍只动 joyTurnRateLimit，环路增益被时间常数压住，环收敛。
    //
    // 【PathLegMode 直行段关闭斜率限制】
    // 直行段的自旋抑制（spinDampK）需要立刻给出反舵，输出 turnJoy 可达 0.85；
    // 斜率限制 0.08/拍 → 0.55s 才爬到位，这段时间狗已经自旋 25°。
    const bool pathLegSpinDamp = _params.pathLegMode && _phase == Phase_Move;
    if (!pathLegSpinDamp
        && _params.joyTurnRateLimit > 0.0
        && _lastTurnJoyValid && _phase == Phase_Move)
    {
        const double step = _params.joyTurnRateLimit;
        turnJoy = clamp(turnJoy, _lastTurnJoy - step, _lastTurnJoy + step);
    }
    _lastTurnJoy = turnJoy;
    _lastTurnJoyValid = true;

    // ---- 指令与实跑偏差告警 ----
    // 【2026-12-17 现场】换档(0xb0)+ 起步的瞬态里实测只有 0.12m/s，2.5s 后就
    // 到 1.52m/s —— 原来一拍就报"狗端可能仍把速度轴 clamp 在 1.0"，把人往
    // 狗端 SetRemote 的线速度单位上带（那次改动其实是冤枉的）。改成"条件
    // 连续成立 ≥1.5s 才报"，瞬态一律不报。
    bool satCond = false;
    if (_params.joyCmdIsMps)
        satCond = (std::fabs(fwdCmd) > 1.10 && std::fabs(bodyVx) < 1.05);
    else if (gain > 1e-3)
        satCond = (std::fabs(fwdCmd) > gain * 1.05 && std::fabs(bodyVx) < gain * 0.95);
    if (!satCond)
        _satCondMs = 0;
    else if (_satCondMs == 0)
        _satCondMs = now;
    if (satCond && (now - _satCondMs) >= 1500 && (now - _satWarnMs) > 3000)
    {
        _satWarnMs = now;
        if (_params.joyCmdIsMps)
        {
            // m/s 模式：指令已超 1m/s 而实测仍卡在 1.0 附近 → 狗端多半还在当摇杆用。
            qWarning().noquote() << QStringLiteral(
                "[Nav] 指令 %1m/s 但实测只有 %2m/s（已连续 %3s）：狗端可能仍把速度轴 clamp 在 1.0"
                "（按归一化摇杆处理）。请确认狗端 SetRemote 的线速度单位")
                .arg(fwdCmd, 0, 'f', 2).arg(bodyVx, 0, 'f', 2)
                .arg((now - _satCondMs) / 1000.0, 0, 'f', 1);
        }
        else
        {
            const double capV = gain;   // 满摇杆能兑现的 m/s
            qWarning().noquote() << QStringLiteral(
                "[Nav] 速度饱和：请求 %1m/s，摇杆满量程仅约 %2m/s，实测 %3m/s"
                " —— 终端已打满，再快需改狗端摇杆映射或改用 vel 速度指令")
                .arg(fwdCmd, 0, 'f', 2).arg(capV, 0, 'f', 2).arg(bodyVx, 0, 'f', 2);
        }
    }

    // MATRiX 死区补偿：想动的输出抬到门限之上
    //   前进轴用 minAxisOut（0.22，腿足低速驱动需要较大指令量）
    //   转向轴用 minAxisOutTurn（0.06，转向灵敏，抬太高会左右摆头）
    // 例外：原地转正期间前进量只有 rotateCreepFwd（0.05），若按 0.22 抬上去
    // 就变成 0.16m/s 的实走，转 90° 会多走 0.3~0.5m，轨迹又歪回去。
    // 这时前进轴只抬到转向死区量级（0.06，约 0.045m/s，够让狗端进 walk）。
    fwdJoy = _alignCreepActive ? applyAxisDeadzoneTurn(fwdJoy)
                               : applyAxisDeadzone(fwdJoy);
    turnJoy = applyAxisDeadzoneTurn(turnJoy);

    // ============================================================
    // 【输出限幅 + 单一控制】——默认关闭，已恢复多轴并行控制
    // 现在前后与转向可以同时输出，不再互相压制。
    // 限幅与单一控制保留为可选开关（改 ini 即生效，无需改代码）：
    //   Nav/JoyMaxOut=1.00        → 不做单轴限幅（<0.999 才启用）
    //   Nav/JoySingleControl=false → 不压前进（true 才回到"转向压前进"）
    // 注：原先的"前进保底 kJoyFwdMin=0.12"已删除，
    //     小前进量是否真能驱动腿足交给 MinAxisOut 死区补偿处理。
    // ============================================================
    if (!_params.joyCmdIsMps && _params.joyMaxOut < 0.999)
    {
        const double kJoyMax = _params.joyMaxOut;
        fwdJoy  = clamp(fwdJoy,  -kJoyMax, kJoyMax);
        turnJoy = clamp(turnJoy, -kJoyMax, kJoyMax);
    }

    if (_params.joySingleControl)
    {
        const double turnAbs = std::fabs(turnJoy);
        if (turnAbs > 0.20)
        {
            const double w = qMin((turnAbs - 0.20) / 0.50, 1.0);
            fwdJoy *= (1.0 - 0.65 * w);
        }
    }

    _lastFwdJoy = fwdJoy;
    emit remoteCommand(fwdJoy, turnJoy);
}
