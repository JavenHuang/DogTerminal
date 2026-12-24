// ============================================================
// MainController 里程计位姿：yaw 稳定器、运动航向、融合位姿与地图参考持久化
// 本类是四个编译单元之一：Setup（装配）/ Nav（驱动槽）/ Pose（本文件）/
// 主 TU（对外接口与消息分发）。拆分只分实现，类声明仍在 MainController.h，
// 因此其它源文件不受影响。
// ============================================================

#include "MainController.h"

#include <QDateTime>
#include <QDataStream>
#include <QDebug>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonValue>
#include <QJsonParseError>
#include <QStringList>
#include <QSettings>
#include <QCoreApplication>
#include <cmath>
#include "Common/DogText.h"

// 建参考时"差分帧算新鲜"的门限：差分周期实测 262ms、断流最长见过 1.5~3s，
// 取 2s 与 Rtk/GuardStaleMs 同量级。超过就说明当下差分不可信，先别建参考。
static constexpr qint64 kRtkRefFreshMs = 2000;
#include "DogLink/ZsibotDefs.h"
#include "DogLink/UdpDogClient.h"
#ifdef DOGTERMINAL_HAS_SDK
#include "DogLink/SdkDogClient.h"
#endif
#ifdef DOGTERMINAL_HAS_MATRIX
#include "DogLink/MatrixDogClient.h"
#endif
#include "ServerLink/DetectionLink.h"
#include "ServerLink/CalibPanel.h"
#include "Convert/NmeaRtkSource.h"   // rtkPosFixed 要读 KSXT 解状态

namespace
{

// feedback 枚举转可读文本；固件实际取值未完全确认，故同时打印数值便于核对

// 角度归一化到 [0, 360)（地图角约定：0=正东 顺时针）

}  // namespace

// yaw 稳定化：
//  1) 连续传播：无论 raw yaw 是否更新，都用陀螺积分推进 YawStabilizer 内部的连续 yaw，保证 1Hz 状态包
//     与快速转向（60°/s 量级）下朝向仍连续
//  2) 一致性校验：raw 增量与该段陀螺积分一致时以 raw 重锚（抑制陀螺漂移）；
//     不一致（IMU 基准重置/单帧滑移）时不再静默忽略，而是按陀螺推算保持连续，
//     并标记"可疑"，等直线位移校核裁决
//  3) 零偏估计：静止时用 gyro[2] 低通估计，运动时从积分中扣除（限幅），仅用于传播
//  4) 静止锁：静止超过 StaticLockSec 后冻结朝向，避免 0.2~0.4°/s 的漂移累计


// 位移方向校验：腿足平台直线前进时，里程计位移方向 ≈ 机头朝向（打滑带来几度偏差）。
// 因此可用一段"直线前进"的位移方向作为与 IMU 完全独立的航向观测：
//  - 与当前航向偏差小 → 轻度修正，抑制慢漂
//  - 偏差大或航向可疑 → 直接以位移方向重建基准，避免"一直忽略跳变"越走越偏


void MainController::onDogStateData()
{
    const DogOdom &odom = _dog->odom();
    const DogImu &imu = _dog->imu();

    // ---- 链路体检：每 10s 一行，现场不用翻上万行日志 ----
    // 收包数≈10 说明狗端 1Hz 推送正常；空洞数多、最长间隔 3~5s，说明
    // "狗→终端"这一方向在成串丢包（与 MQ 无关，需要查 192.168.168.x 这段）。
    {
        const qint64 t = nowMs();
        if (_linkLastRxMs > 0)
        {
            const qint64 gap = t - _linkLastRxMs;
            if (gap > 2000)
            {
                ++_linkHoleCount;
                if (gap > _linkMaxGapMs)
                    _linkMaxGapMs = static_cast<int>(gap);
            }
        }
        _linkLastRxMs = t;
        ++_linkRxCount;
        if (_linkReportMs == 0)
            _linkReportMs = t;
        else if (t - _linkReportMs >= 10000)
        {
            // 档位核对：SetRemote 的 forward 是"相对当前档位的归一化量"，
            // 满摇杆的速度 = 当前档位的满杆速度（慢/正常/快速差异很大）。
            // 2026-12-01 起：对准/旋转阶段 NavBridge 会强制切慢速档，直行阶段
            // 切回配置档位 —— 这里也同步显示动态"期望档位"而不是静态配置档位，
            // 避免现场看到"狗端=慢速 配置=快速"就误报档位失效。
            // 【单位】SDK 枚举是 1=慢/2=正常/3=快速，终端 0/1/2，比较 +1。
            const int dogLv = _dog->feedback().valid ? _dog->feedback().speedLevel : -1;
            const bool navActive = (_navigator && _navigator->isActive());
            const bool aligning  = (navActive && _navigator->isAligning());
            const int desiredLv = aligning ? 0 : _cfg.dogSpeedLevel;  // 对准强制慢速
            const int desiredSdkLv = desiredLv + 1;  // 0→1, 1→2, 2→3
            const char *lvText[] = {"无效", "慢速", "正常", "快速"};
            qInfo().noquote()
                << QStringLiteral("[Link] 10s 体检: 收包 %1 帧 · 空洞(>2s) %2 次 · 最长间隔 %3ms"
                                  " | 连接=%4 控制权=%5 | 档位 狗端=%6 期望=%7%8")
                       .arg(_linkRxCount).arg(_linkHoleCount).arg(_linkMaxGapMs)
                       .arg(_dog->isConnected() ? QStringLiteral("是") : QStringLiteral("否"))
                       .arg(_controlAcquired ? QStringLiteral("有") : QStringLiteral("无"))
                       .arg(dogLv >= 0 && dogLv <= 3 ? QString::fromUtf8(lvText[dogLv])
                                                     : QStringLiteral("未上报"))
                       .arg(QString::fromUtf8(lvText[qBound(0, desiredSdkLv, 3)]))
                       .arg(aligning ? QStringLiteral("(对准强制)")
                            : navActive ? QStringLiteral("(直行)")
                                        : QStringLiteral("(空闲)"));
            if (dogLv > 0 && dogLv != desiredSdkLv)
            {
                qWarning().noquote()
                    << QStringLiteral("[Dog] 狗端上报档位=%1（%2），期望=%3（%4）：档位可能未对齐，"
                                      "SetRemote 满摇杆实际速度与预期不符")
                           .arg(dogLv)
                           .arg(dogLv <= 3 ? QString::fromUtf8(lvText[dogLv])
                                           : QStringLiteral("?"))
                           .arg(desiredSdkLv)
                           .arg(QString::fromUtf8(lvText[qBound(0, desiredSdkLv, 3)]));
            }
            _linkRxCount = 0;
            _linkHoleCount = 0;
            _linkMaxGapMs = 0;
            _linkReportMs = t;
        }
    }

    // ---- 狗体原始数据 + MotionState 完整快照（每 2s 一次）----
    // 追踪"狗端原始上报 → 终端处理后"的整条链路，用于分析直行段航向漂移
    // 到底是狗自转、里程计累积误差、还是融合/坐标变换层的问题。
    {
        static qint64 sDogSnapMs = 0;
        const qint64 t = nowMs();
        if (t - sDogSnapMs >= 2000)
        {
            sDogSnapMs = t;
            const DogFeedback &fb = _dog->feedback();
            qInfo().noquote()
                << QStringLiteral("[State][DOG] odomPos=(%1,%2,%3) vBody=(%4,%5,%6) omBody=(%7,%8,%9) odomV=%10")
                   .arg(odom.position[0], 0, 'f', 2).arg(odom.position[1], 0, 'f', 2).arg(odom.position[2], 0, 'f', 2)
                   .arg(odom.vBody[0], 0, 'f', 2).arg(odom.vBody[1], 0, 'f', 2).arg(odom.vBody[2], 0, 'f', 2)
                   .arg(odom.omegaBody[0], 0, 'f', 3).arg(odom.omegaBody[1], 0, 'f', 3).arg(odom.omegaBody[2], 0, 'f', 3)
                   .arg(odom.valid ? "OK" : "INV");
            qInfo().noquote()
                << QStringLiteral("[State][IMU] rpy=(%1,%2,%3)° gyro=(%4,%5,%6)°/s acc=(%7,%8,%9) gyroV=%10")
                   .arg(imu.rpy[0] * 180.0 / 3.14159, 0, 'f', 1)
                   .arg(imu.rpy[1] * 180.0 / 3.14159, 0, 'f', 1)
                   .arg(imu.rpy[2] * 180.0 / 3.14159, 0, 'f', 1)
                   .arg(imu.gyro[0] * 180.0 / 3.14159, 0, 'f', 1)
                   .arg(imu.gyro[1] * 180.0 / 3.14159, 0, 'f', 1)
                   .arg(imu.gyro[2] * 180.0 / 3.14159, 0, 'f', 1)
                   .arg(imu.acc[0], 0, 'f', 2).arg(imu.acc[1], 0, 'f', 2).arg(imu.acc[2], 0, 'f', 2)
                   .arg(imu.gyroField ? "OK" : "NO");
            qInfo().noquote()
                << QStringLiteral("[State][ST] x=%1 y=%2 yaw=%3° vx=%4m/s speed=%5 yawRate=%6°/s valid=%7")
                   .arg(_st.x, 0, 'f', 2).arg(_st.y, 0, 'f', 2)
                   .arg(_st.yaw * 180.0 / 3.14159, 0, 'f', 1)
                   .arg(_st.vx, 0, 'f', 2).arg(_st.speed, 0, 'f', 2)
                   .arg(_st.yawRate * 180.0 / 3.14159, 0, 'f', 1)
                   .arg(_st.valid ? "OK" : "INV");
            if (fb.valid)
            {
                qInfo().noquote()
                    << QStringLiteral("[State][FB] mode=%1/%2/%3/%4 speedLv=%5")
                       .arg(fb.functionMode).arg(fb.controlMode)
                       .arg(fb.motionMode).arg(fb.motionType).arg(fb.speedLevel);
            }
        }
    }

    // ---- 0) 位置源：抗跳变死推算（[Pose] PosSource=dr，默认）----
    // 狗端 odom.position 会整体重置：run9 实测 8 次单帧跳变 0.63~3.12m，
    // 而包间隔只有 8~11ms（物理上最多走 9mm）——不是丢包，是坐标系重新起算。
    // 跳变直接进导航 → Pure Pursuit 的方位角 α 瞬变几十度 → 原地画圈；
    // 进地图 → "以为回到 0，其实没回"。DrPose 只积分合理步长，跳变帧整帧丢弃。
    double poseX = odom.position[0];
    double poseY = odom.position[1];
    if (odom.valid)
    {
        const double vb = std::sqrt(static_cast<double>(odom.vBody[0]) * odom.vBody[0]
                                    + static_cast<double>(odom.vBody[1]) * odom.vBody[1]);
        const qint64 t = nowMs();
        // ============================================================
        // 【差分速度积分 2026-11-30 18:07 现场】位姿不再由狗体 odom.position 推进。
        // 现场 1.4~1.8m/s 行走时，odom 两次差分之间只积出 0.8m/s：位姿每秒落后
        // 1m，差分跟随只好攒到 2.8m 一把拽回（日志：跟随 2.80/2.84/2.85m），
        // 位姿单拍跳 2~3m，PP 的 dist 与方位角同时跳 → 狗绕圈。
        // 改为：位姿 = 差分速度积分（差分自己算出的 v，同源同尺度），
        // 每个差分帧再由"差分(t-τ) + v·τ"钉一次，两次之间不再有任何 odom 参与。
        // ============================================================
        // ============================================================
        // 【差分速度必须"新鲜"才准用来外推 · 2026-12-17 现场】
        // 17:23:20 差分掉固定 → 17:23:24 才恢复，这 4.5s 里位姿以 _rkVel 的
        // 最后一帧值 1.45m/s 一路外推，累计 6.4m 幻影位移（狗实际只动了 0.4m，
        // 狗端 odom 早已不动）。这批"幻影位姿"紧接着被断流重锚当成真值钉进
        // 基准，之后差分跟随每帧只差 0.05m、永远回不去，服务端重发的 28 条
        // 任务全被"首点距本机 >3m"拒掉。
        // 根因：_rkVel 的过期判据写在 syncRtkFollow 里（每帧差分才跑），而
        // 掉固定/断流时那段代码根本走不到。这里在"用"的地方加一道新鲜度闸门，
        // 拿不到 600ms 内的速度就退回 odom（狗停了 odom 也不动，位姿就停住）。
        // ============================================================
        const bool rkVelFresh = _rkVelValid && _rkVelMs > 0
                                && (t - _rkVelMs) <= 600;
        if (_cfg.posePosSourceDr && _cfg.rtkPosFollow && rkVelFresh && _vIntValid
            && _map.hasReference())
        {
            double dt = static_cast<double>(t - _vIntMs) / 1000.0;
            if (dt < 0.0) dt = 0.0;
            if (dt > 0.20) dt = 0.20;
            // 地图速度 → 局部速度（MapTransform::toMap 的逆旋转）
            const double r = _map.refYaw();
            const double cr = std::cos(r);
            const double sr = std::sin(r);
            const double vLx =  _rkVelX * cr + _rkVelY * sr;
            const double vLy = -_rkVelX * sr + _rkVelY * cr;
            _vIntX += vLx * dt;
            _vIntY += vLy * dt;
            _vIntMs = t;
            _dr.feed(_vIntX, _vIntY, vb, t);
            poseX = _dr.x();
            poseY = _dr.y();
        }
        else if (_cfg.posePosSourceDr)
        {
            _dr.feed(odom.position[0], odom.position[1], vb, t);
            poseX = _dr.x();
            poseY = _dr.y();
            // 退回 odom 链后把速度积分的基准跟上，免得"回来那一拍"按巨大的 dt
            // 一脚补上断流期间的位移（v 已经不可信，补多少都是错的）
            _vIntX = poseX;
            _vIntY = poseY;
            _vIntMs = t;
        }
        else
        {
            // 原始模式：只对齐 raw 基准，位姿仍用狗体原值
            _dr.alignRaw(odom.position[0], odom.position[1], t);
        }
    }

    // 里程计跳变补偿：死推算已把跳变挡在位姿之外，再平移地图参考反而把位姿推歪
    if (_cfg.posePosSourceDr)
        _lastOdomValid = false;      // 切回原始模式时重新对齐，避免跨模式误判
    else
        compensateOdomJump(odom);

    // yaw 稳定化：之后所有导航/地图/上报统一用 _yaw->yaw()，不再直接用 imu.rpy[2]
    // 位置用过滤后的 pose，位移方向校核才不会把一次 3m 跳变当成"一步真实位移"
    DogOdom pose = odom;
    pose.position[0] = static_cast<float>(poseX);
    pose.position[1] = static_cast<float>(poseY);
    _yaw->update(pose, imu);
    // 位移方向校核：用直线前进的里程计位移方向独立验证/重建航向基准
    _yaw->updateMotionHeading(pose, imu);

    // 参考建立：终端启动后等差分稳定再自动建立（当前点=O点 朝向=0°正东），
    // 与狗开机时刻无关——狗可以先开机、先被遥控移动。
    // 差分启用时改成"停稳窗口"判据：开机头几帧 yaw 还在漂，用首帧记零位会把
    // 整张地图转一个常量（现场 refYaw -120.6° → -171.2°）。窗口不满足就等，
    // 绝不建 origin=(0,0)/零位=0 的假参考。
    // 【2026-12-03】航向偏置自动标定未锁定时也要等：否则会先用"狗朝东时差分
    // 报的那个安装角"建参考，标定一锁定航向就整体跳一个常量，路径全线偏航。
    if (_map.params().enabled && _map.params().autoReference
        && !_map.hasReference() && odom.valid && imu.valid
        && (!_rtk || !_cfg.rtkEnabled || !_rtk->seen() || _rtk->yawOffsetLatched()))
    {
        if (tryAutoMapReset(poseX, poseY))
            qInfo().noquote() << "[Map] 参考已建立（终端启动时狗位姿=O点/0°正东）:" << _map.describe();
    }

    // ---- 差分静置锚定：只在停稳时把位置钉到差分上，段内由死推算推进 ----
    // 不产生位姿流：差分 1 次停稳只修正一次，修正量小于阈值直接不动（防抖）。
    if (_rtk && _map.isActive() && odom.valid && imu.valid)
    {
        double ax = 0.0;
        double ay = 0.0;
        double asp = 0.0;
        int    an = 0;
        if (_rtk->takeAnchor(&ax, &ay, &an, &asp))
        {
            double mx = 0.0;
            double my = 0.0;
            double myaw = 0.0;
            _map.toMap(poseX, poseY, _yaw->yaw(), &mx, &my, &myaw);
            applyRtkAnchor(ax, ay, mx, my, an, asp);
            poseX = _dr.x();
            poseY = _dr.y();
        }
    }

    // 直线标定行程监控：mapreset → mapline 之间每秒报"走了多少米"
    if (_traceActive && odom.valid)
        traceTick(odom);

    // 本地状态打印：同时输出原始局部坐标与地图坐标
    _printer->print();

    // 缓存最近一次可用状态：20Hz 控制节拍用它推进导航，
    // 这样控制节拍不再被状态包到达率（名义 1Hz / 空洞时 3~4s）拖住。
    if (imu.valid)
    {
        if (odom.valid)
        {
            const double nx = poseX;
            const double ny = poseY;
            // 位置差分推算速度（低通）：差分 5Hz 天生滞后，只有确实"没在动"时
            // 才能把差分当地图锚点用，所以这个速度值直接决定 offset 是否更新
            const double dtSec = (_st.ms > 0) ? (nowMs() - _st.ms) / 1000.0 : 0.0;
            if (_st.valid && dtSec > 1e-3)
            {
                const double d = std::sqrt((nx - _st.x) * (nx - _st.x)
                                           + (ny - _st.y) * (ny - _st.y));
                const double v = d / dtSec;
                if (v < 3.0)   // 超过 3m/s 是单帧跳变，不参与速度估计
                    _st.speed = (_st.speed <= 0.0) ? v : (_st.speed + 0.3 * (v - _st.speed));
            }
            _st.x   = nx;
            _st.y   = ny;            _st.vx  = odom.vBody[0];
        }
        _st.yaw     = _yaw->yaw();
        // 航向角速度必须与航向同口径：yaw = -imu.rpy[2]（顺时针为正），
        // 所以 d(yaw)/dt = -gyro[2]。原来直接取 gyro[2]，符号与 yaw 相反，
        // 所有 D 项/自转阻尼（turnRate += -K·yawRate）都被反向使用 —— 正反馈。
        _st.yawRate = -static_cast<double>(imu.gyroField ? imu.gyro[2]
                                                         : (odom.valid ? odom.omegaBody[2] : 0.0f));
        _st.ms      = nowMs();
        _st.valid   = true;
        _st.staleStopped = false;   // 状态恢复，解除盲发暂停
    }

    // 到点复核：位姿缓存刚更新（含刚才那次锚点修正），在这里判断残差
    if (_avHold)
        maybeFinishArriveVerify(nowMs());

    if (!_navigator->isActive() || !_dog->isConnected() || !_controlAcquired)
    {
        if (_navigator->isActive())
        {
            const qint64 now = nowMs();
            if (now - _lastNavDiagMs >= 1000)
            {
                _lastNavDiagMs = now;
                qWarning() << "[Main] 导航闭环阻断: connected=" << _dog->isConnected()
                           << "controlAcquired=" << _controlAcquired;
            }
        }
        return;
    }

    // 旋转只依赖 IMU；位置任务同时需要原始里程计和 IMU
    if (!imu.valid || (!_navigator->isRotationActive() && !odom.valid))
    {
        const qint64 now = nowMs();
        if (now - _lastNavDiagMs >= 1000)
        {
            _lastNavDiagMs = now;
            qWarning() << "[Main] 导航闭环阻断: odomValid=" << odom.valid
                       << "imuValid=" << imu.valid;
        }
        return;
    }

    // 原始 odom.position 直接进入导航；朝向用稳定后的 yaw；gyro[2] 仅作转向阻尼
    // 这里是"状态更新即推进一拍"的快路径；持续节拍由 onControlTick() 负责，
    // 两处走同一入口 NavBridge::stepFromCache()，避免两套算法分叉。
    //
    // 【2026-11-29 位置/速度指纹去重】
    // 实测状态包约 113Hz（[Link] 10s 体检 1133 帧），但 odom/imu 的实际刷新
    // 远低于这个数：同一份位置与机体速度会被反复送进来。原做法是每来一包就
    // Navigator::update 一次，等于同一份位姿一秒算上百遍。频率本身不改结论，
    // 但它把 smoothVDes 的 dt 挤到 10ms 以下、触发"dt<0.01 当 0.05"的放大，
    // 起步加速度被抬成 8.5m/s²（见 Navigator::smoothVDes 注释）。
    // 指纹相同 -> 本拍不重算，交给 20Hz 控制节拍兜底（超时、停车、边沿判定
    // 都在 NavBridge::tick() 里，不受这里 return 影响）。
    {
        const bool fpSame = _navFpInit
            && std::fabs(poseX - _navFpX) < 1e-4
            && std::fabs(poseY - _navFpY) < 1e-4
            && std::fabs(static_cast<double>(odom.vBody[0]) - _navFpVx) < 1e-4;
        if (fpSame)
        {
            ++_navFpDupCount;
            const qint64 fpNow = nowMs();
            if (_navFpLogMs == 0 || (fpNow - _navFpLogMs) >= 5000)
            {
                _navFpLogMs = fpNow;
                qInfo().noquote()
                    << QStringLiteral("[Pose] 状态包位置/速度未变，本拍跳过导航重算"
                                      "（近 5s 累计 %1 包重复，剩余由 20Hz 节拍兜底）")
                           .arg(_navFpDupCount);
                _navFpDupCount = 0;
            }
            return;
        }
        _navFpInit = true;
        _navFpX = poseX;
        _navFpY = poseY;
        _navFpVx = static_cast<double>(odom.vBody[0]);
    }

    _nav->stepFromCache();
}

bool MainController::rtkFixFresh(qint64 *ageMs) const
{
    if (!_cfg.rtkEnabled)
    {
        if (ageMs) *ageMs = -1;
        return true;                       // 差分未启用，判据不适用
    }
    if (!_rtk)
    {
        if (ageMs) *ageMs = -1;
        return false;
    }
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    qint64 rms = 0;
    if (!_rtk->lastFix(&rx, &ry, &rms, &ryaw))
    {
        if (ageMs) *ageMs = -1;            // 还没收到过任何差分帧
        return false;
    }
    const qint64 age = (rms > 0) ? (nowMs() - rms) : 0;
    if (ageMs) *ageMs = age;
    return age <= kRtkRefFreshMs;
}

// ============================================================
// 定位解门槛（差分是否"成功"）
//
// 和 rtkFixFresh 不是一件事：那个只问"帧还新不新"，本案问"这一帧是不是
// 固定解"。现场 KSXT 里双天线定向和定位是两套解，常见 `posFix=1（单点）、
// headFix=3（定向已固定）`：航向可用、位置却有米级漂移，拿它导航整段都会偏。
//
// 判据：[Rtk] FixMinState（默认 3=只认 RTK 固定；2=浮点也放行；0=关闭），
//      且解状态帧本身要新鲜（超过 kRtkRefFreshMs 没更新即视为无效）。
// 非串口源（MQ 的 la 通道）没有解状态字段，判据不适用，一律放行（与
// rtkFixFresh 的"差分未启用"同口径）。
// ============================================================
bool MainController::rtkPosFixed(qint64 *ageMs) const
{
    if (!_cfg.rtkEnabled || _cfg.rtkFixMinState <= 0 || !_nmea)
    {
        if (ageMs) *ageMs = -1;
        return true;
    }
    const qint64 ms = _nmea->fixStateMs();
    const qint64 age = (ms > 0) ? (nowMs() - ms) : -1;
    if (ageMs) *ageMs = age;
    if (age < 0 || age > kRtkRefFreshMs)
        return false;                      // 还没收到解状态 / 状态帧断流
    return _nmea->posFixState() >= _cfg.rtkFixMinState;
}

// ============================================================
// 基准可用性（比 rtkPosFixed 更严）
//
// 2026-12-17 现场两份日志的共同根因：差分掉到单点解时，位置偏 1~4.4m，
// 而"建参考"和"重锚"两处都只判了"帧新不新 / 稳不稳"，没判"解是什么"：
//   · 08:02:44 参考建立（此时 posFix=1 单点），8 帧散布 0.01m 判"很稳"→ 建了；
//     08:02:50 固定解一到位置立刻跳 1.47m，误差被永久固化进地图基准。
//   · 18:45:21 静止期"连续 8 帧停在偏移 4.41m 的新点 → 判接收机重解"，其实
//     那 8 帧全是 posFix=1。
// 稳定性 ≠ 正确性：单点解可以"稳定地错 1.5 米"。所以凡是"把差分当真值写进
// 地图基准"的动作，都必须过这一关。
// ============================================================
bool MainController::rtkAnchorFixOk(qint64 *ageMs) const
{
    if (!rtkPosFixed(ageMs))
        return false;
    // 非串口源（MQ 的 la 通道）没有解状态字段，位置判据就够，判据不适用
    if (!_cfg.rtkEnabled || _cfg.rtkFixMinState <= 0 || !_nmea)
        return true;
    // 双天线定向：0 无效 / 1 单点 / 2 浮点 / 3 固定。航向无效帧的 yaw 是 0.00，
    // 拿它建参考会把整张地图转一个常量（12-17 日志里这类帧占 15%）。
    // 门槛由 [Rtk] RefHeadFixMin 给（默认 2；置 0/1 表示不看定向，给现场留退路）。
    const int hf = _nmea->headFixState();
    if (_cfg.rtkRefHeadFixMin > 1 && hf >= 0 && hf < _cfg.rtkRefHeadFixMin)
        return false;
    return true;
}

// ============================================================
// 启动自动标定：等差分"停稳且不漂"再建参考（替代人工 mapreset）
//
// 人工流程是"终端启动 → 摆好 → 等差分报几帧 → 下发 mapreset"，
// 其中"等差分报几帧"就是要自动化掉的判据。原来代码是"首个有效位姿
// 立刻建参考"，等于把开机头几帧还在漂的 yaw 记成零位 —— 日志里
// refYaw 从 -120.6° 一路漂到 -171.2°，整张地图跟着转 50°，这也是
// 用户为发一条 mapreset 专门去开仿真器的原因（然后两路下发互相抢占）。
//
// 判据（全部满足才建，任一不满足就清窗重来）：
//   · 差分帧新鲜（最近一帧 < 1000ms，断流即作废）
//   · 窗口样本 ≥ 18 帧（10Hz 硬件 ≈ 1.8s）
//   · 窗口内航向极差 ≤ 3.5°（±180 跨越用相对首帧的 remainder 处理）
//   · 窗口内差分位置极差 ≤ 0.15m（狗没被遥控拖着走）
// 90s 仍不满足只告警，绝不建假参考；此路不通仍可手工 mapreset。
// 标定成功后 _autoCalibDone 上锁，本次启动不再接受任何重标定。
// ============================================================
bool MainController::tryAutoMapReset(double localX, double localY)
{
    if (_autoCalibDone)
        return false;

    // 差分没启用：没有"开机漂移"问题，维持原来的即时建参考
    if (!_rtk || !_cfg.rtkEnabled)
    {
        if (resetMapReference(localX, localY, _yaw->yaw()))
        {
            _autoCalibDone = true;
            return true;
        }
        return false;
    }

    double rx = 0.0;
    double ry = 0.0;
    double ryaw = 0.0;
    qint64 rms = 0;
    if (!_rtk->lastFix(&rx, &ry, &rms, &ryaw))
        return false;              // 一帧都还没到（resetMapReference 里另有节流告警）

    const qint64 now = nowMs();
    if (rms <= 0 || (now - rms) > 1000)
    {
        _autoCalibN = 0;           // 断流：窗口作废，等恢复后重新累计
        return false;
    }

    const quint32 frames = _rtk->frames();
    if (frames == _autoCalibLastFrames)
        return false;              // 没有新帧，不重复采样
    _autoCalibLastFrames = frames;

    // ============================================================
    // 【参考必须建在固定解上 · 2026-12-17 现场】
    // 原来只看"18 帧稳不稳"，实测踩坑：开机后 8~19 秒只有单点解，这段里差分
    // 位置极稳（散布 0.01m）、航向极稳（极差 1.9°），判据全过 → 参考建在单点解
    // 上，等固定解一到位置跳 1.47m，误差就此固化进地图基准，服务端按经纬度
    // 下发的目标点整体偏 1.5m。稳定性 ≠ 正确性，这里补上"解是什么"。
    // ============================================================
    if (!rtkAnchorFixOk(nullptr))
    {
        // 只跳过这一帧、不整窗重开：窗口里已经采到的都是固定解，位置极差
        // 判据（0.15m）挡得住"中间走了一段"。整窗重开在 30% 单点的现场
        // 会让 18 帧永远凑不齐（单点说断就断 1~5s）。
        static qint64 s_lastNotFixMs = 0;
        if ((now - s_lastNotFixMs) > 5000)
        {
            s_lastNotFixMs = now;
            qWarning().noquote() << QStringLiteral(
                "[Map] 等固定解再建参考：当前定位解=%1 / 定向解=%2（需定位≥%3、定向≥%4）"
                " —— 单点解建出来的参考会整体偏 1~4m，宁可等")
                .arg(_nmea ? _nmea->posFixState() : -1)
                .arg(_nmea ? _nmea->headFixState() : -1)
                .arg(_cfg.rtkFixMinState)
                .arg(_cfg.rtkRefHeadFixMin);
        }
        return false;
    }

    static const int    kWinFrames    = 18;
    // 【稳定性判据 2.0° → 3.5°】现场 2026-11-27 16:27~16:32：狗静止时差分航向
    // 在 -156.16° ~ -159.53° 之间抖（极差 3.4°），2.0° 判据永远不满足，参考
    // 建不起来 → 所有路径/旋转任务全被"地图参考未建立"拒绝，狗一步都走不了。
    // 3.5° 是"静止抖动 + 一点点真实漂移"的实测包络；参考朝向最多偏 1~2°，
    // 4m 段上横向影响 < 0.14m，远小于"任务全被拒"的代价。
    static const double kYawRangeRad  = 3.5 * M_PI / 180.0;
    // 【清窗阈值与稳定判据分开】原实现只要任意一帧偏离首帧超 2° 就整窗重开，
    // 等于"一帧抖动毁掉 17 帧样本"。实测 3.4° 的抖动会让窗口永远重建。
    // 现在只有偏离超过 6°（狗真转了 / 野值）才清窗重开。
    static const double kYawJumpRad   = 6.0 * M_PI / 180.0;
    static const double kPosRangeM    = 0.15;

    if (_autoCalibN <= 0)          // 开窗
    {
        _autoCalibStartMs = now;
        _autoCalibYawBase = ryaw;
        _autoCalibYawMin = 0.0;
        _autoCalibYawMax = 0.0;
        _autoCalibXMin = rx;
        _autoCalibXMax = rx;
        _autoCalibYMin = ry;
        _autoCalibYMax = ry;
        _autoCalibN = 1;
        return false;
    }

    const double dYaw = std::remainder(ryaw - _autoCalibYawBase, 2.0 * M_PI);
    const bool jumped =
        (std::fabs(dYaw) > kYawJumpRad)
        || (std::fabs(rx - _autoCalibXMin) > kPosRangeM)
        || (std::fabs(rx - _autoCalibXMax) > kPosRangeM)
        || (std::fabs(ry - _autoCalibYMin) > kPosRangeM)
        || (std::fabs(ry - _autoCalibYMax) > kPosRangeM);
    if (jumped)
    {
        // 这一窗里狗动过/被拽过：从当前帧重新开窗，别把两段拼一起
        _autoCalibStartMs = now;
        _autoCalibYawBase = ryaw;
        _autoCalibYawMin = 0.0;
        _autoCalibYawMax = 0.0;
        _autoCalibXMin = rx;
        _autoCalibXMax = rx;
        _autoCalibYMin = ry;
        _autoCalibYMax = ry;
        _autoCalibN = 1;
        return false;
    }

    _autoCalibYawMin = qMin(_autoCalibYawMin, dYaw);
    _autoCalibYawMax = qMax(_autoCalibYawMax, dYaw);
    _autoCalibXMin = qMin(_autoCalibXMin, rx);
    _autoCalibXMax = qMax(_autoCalibXMax, rx);
    _autoCalibYMin = qMin(_autoCalibYMin, ry);
    _autoCalibYMax = qMax(_autoCalibYMax, ry);
    ++_autoCalibN;

    const double yawRange = (_autoCalibYawMax - _autoCalibYawMin) * 180.0 / M_PI;
    const double posRangeX = _autoCalibXMax - _autoCalibXMin;
    const double posRangeY = _autoCalibYMax - _autoCalibYMin;
    const bool stable =
        (_autoCalibN >= kWinFrames)
        && (std::fabs(_autoCalibYawMax - _autoCalibYawMin) <= kYawRangeRad)
        && (posRangeX <= kPosRangeM) && (posRangeY <= kPosRangeM);

    if (stable)
    {
        if (!resetMapReference(localX, localY, _yaw->yaw()))
            return false;
        _autoCalibDone = true;
        qWarning().noquote() << QStringLiteral(
            "[Map] 差分稳定自动标定：%1 帧 · 航向极差 %2° · 位置极差 %3/%4m · 用时 %5s"
            " —— 已建参考（原点=配置原点，航向零位=0，位置/航向均取差分绝对坐标）")
            .arg(_autoCalibN)
            .arg(yawRange, 0, 'f', 2)
            .arg(posRangeX, 0, 'f', 3).arg(posRangeY, 0, 'f', 3)
            .arg((now - _autoCalibStartMs) / 1000.0, 0, 'f', 1);
        return true;
    }

    // 长时间等不到稳定：只在超过 30s 且 5s 节流时告警一次，不改任何状态
    // （原 90s 太长：现场重启后等 90 秒才知道建不起来，等于白等）。
    if ((now - _autoCalibStartMs) > 30000 && (now - _autoCalibWarnMs) > 5000)
    {
        _autoCalibWarnMs = now;
        qWarning().noquote() << QStringLiteral(
            "[Map] 等差分稳定中 %1s：样本 %2/%3 帧 · 航向极差 %4°（需 ≤3.5°）"
            " 位置极差 %5/%6m（需 ≤0.15m） —— 狗被遥控拖着走会一直等；也可手动下发 mapreset")
            .arg((now - _autoCalibStartMs) / 1000)
            .arg(_autoCalibN).arg(kWinFrames)
            .arg(yawRange, 0, 'f', 2)
            .arg(posRangeX, 0, 'f', 3).arg(posRangeY, 0, 'f', 3);
    }
    return false;
}

bool MainController::resetMapReference(double localX, double localY, double localYaw)
{
    // ============================================================
    // 【本次启动只标定一次】用户口径（2026-11-27）：
    //   终端运行时由它自己检查差分稳定性并自动标定一次；此后任何再次标定
    //   （包括服务器周期性下发的 mapreset/0x15）一律拒绝，只告警。
    //
    // 为什么必须拦住：UIEDC 的标定面板是 10 秒一轮，如果在运行期反复接受
    // mapreset，等于每 10 秒把原点、航向零位、refYaw 整体重写一次——
    // 地图系朝向每次换一个常量，差分零位又跟着换，表现为"越走越偏"、
    // "直线走出大圆弧"（位姿与目标点不在同一个坐标系里）。
    //
    // 需要重标定 → 重启终端，启动时重新走一遍"差分稳定"判据。
    // ============================================================
    if (_autoCalibDone)
    {
        static qint64 s_lastRejectDoneMs = 0;
        const qint64 tNow = nowMs();
        if ((tNow - s_lastRejectDoneMs) > 5000)
        {
            s_lastRejectDoneMs = tNow;
            qWarning().noquote()
                << QStringLiteral("[Map] 本次启动已标定，拒绝再次标定（只告警、不改参考）"
                                  "—— 需要重标定请重启终端");
        }
        return false;
    }

    // 现场流程：终端启动 → 朝东 → 差分上报几帧 → mapreset（差分坐标给狗、差分角度记 0°）。
    // 所以差分启用时，建参考必须有新鲜差分帧。拿不到就**不建**，绝不再建
    // origin=(0,0)/零位=0 的假参考：那种参考会让地图整体偏一个常量，之后每帧
    // err 只有 0.x m 照样"钉得动"，偏移永远暴露不出来（实测固化 5.3m，表现就是总跑过头）。
    qint64 rtkAge = -1;
    const bool fresh = rtkFixFresh(&rtkAge);
    qint64 fixAge = -1;
    const bool fixedOk = rtkAnchorFixOk(&fixAge);
    if (!fresh || !fixedOk)
    {
        // 限流 5s：UIEDC 会连续下发 mapreset，差分断链时这条会每 20ms 刷一行，
        // 几分钟就把日志冲成几十 MB 的同一句话，真正的错误反而被埋掉。
        static qint64 s_lastRejectMs = 0;
        const qint64 tNow = nowMs();
        if ((tNow - s_lastRejectMs) > 5000)
        {
            s_lastRejectMs = tNow;
            if (!fresh)
            {
                qWarning().noquote()
                    << (rtkAge < 0
                            ? QStringLiteral("[Map] 建参考被拒绝：差分帧一帧都还没收到——检查差分源是否在线")
                            : QStringLiteral("[Map] 建参考被拒绝：差分帧已 %1ms 未更新——先停车等差分恢复再 mapreset")
                                  .arg(rtkAge));
            }
            else
            {
                // 【2026-12-17】原来只判"帧新鲜"，单点解照样能建参考，误差 1.5m
                // 直接固化进地图。现在非固定解一律不建。
                qWarning().noquote() << QStringLiteral(
                    "[Map] 建参考被拒绝：定位解=%1 / 定向解=%2，未达固定（需定位≥%3、定向≥%4）"
                    "——单点解的位置误差 1~4m，建进去整张地图就偏这么多")
                    .arg(_nmea ? _nmea->posFixState() : -1)
                    .arg(_nmea ? _nmea->headFixState() : -1)
                    .arg(_cfg.rtkFixMinState)
                    .arg(_cfg.rtkRefHeadFixMin);
            }
        }
        return false;
    }

    // 【参考点按差分绝对坐标反算】
    // refX/refY 不取当前局部位姿，而是反算成"当前局部位姿 ↔ 当前差分坐标"的
    // 对应点：这样 toMap(_st) 正好等于差分绝对坐标，之后差分跟随的基准
    // （_rkBaseMap = 当前地图位姿）天然落在绝对坐标上，上报/航点不再整体平移。
    double rx = 0.0, ry = 0.0, ryaw = 0.0;
    qint64 rms = 0;
    const bool haveFix = (_rtk && _rtk->lastFix(&rx, &ry, &rms, &ryaw));

    // 【refYaw 用差分航向计算，确保航向与位置轴对齐】
    // 旧写法 refYaw=-localYaw 等价于"把当前狗体朝向硬设为地图东"，
    // 但位置轴是差分的真东真南，如果狗没摆正或 IMU 有初始转角，
    // 航向轴与位置轴就差了一个固定角 → 直线走成圆弧、PP 反向满舵。
    // 正确做法：地图航向 ≡ 差分航向（0=正东），所以 refYaw = 差分航向 - 局部航向。
    double refYaw;
    if (haveFix)
        refYaw = DogProtocol::radStd(ryaw - localYaw);
    else
        refYaw = DogProtocol::radStd(-localYaw);  // 没差分数据时退化到旧行为

    MapTransform::Params p = _map.params();
    p.originX = _cfg.mapParams.originX;
    p.originY = _cfg.mapParams.originY;
    _map.setParams(p);
    if (haveFix)
    {
        const double cr = std::cos(refYaw);
        const double sr = std::sin(refYaw);
        const double ddx = rx - p.originX;
        const double ddy = ry - p.originY;
        // R(-refYaw) · d：差分绝对坐标 → 局部坐标方向
        const double bx =  ddx * cr + ddy * sr;
        const double by = -ddx * sr + ddy * cr;
        _map.resetReference(localX - bx, localY - by, refYaw);

        // 建参考后立刻用差分航向初始化 YawStabilizer：
        // 建参考前 YawStabilizer 没接差分（hasReference=false 时不校偏置），
        // 偏置还是初始值；如果不 forceReference，之后偏置会慢慢被拉过去，
        // 表现为"航向漂移"——建参考后十几秒内航向逐渐变化，这期间发任务就不准。
        // 一步到位钉进去，建完参考航向立刻稳定。
        const double rtkLocalYaw = _map.mapYawToLocalYaw(ryaw);
        _yaw->forceReference(rtkLocalYaw);
    }
    else
    {
        _map.resetReference(localX, localY, refYaw);
    }
    // 尺度固定 1.0：差分每帧直接钉位置，不再用旧直线标定系数
    _map.setScale(1.0);

    // 【航向零位必须是 0：差分给的就是绝对航向】
    // 差分口径已确认：0=正东、顺时针 0~360（90=南、270=北），与地图系同轴。
    // 位置链（toMap/toLocal / 差分跟随）用的就是差分的绝对坐标轴，从来没有
    // 按"标定姿态"旋转过；如果这里再把航向减去标定瞬间的读数，航向与位置轴
    // 就差了那个角度 —— 控制里表现为"整段航向偏一个固定角、直线走成圆弧"。
    // 所以地图 ≡ 差分绝对坐标系：位置=差分坐标，航向=差分航向，零位恒 0。
    _rtkYawZero = 0.0;
    if (_rtk)
        _rtk->setMapYawZero(0.0, true);
    qWarning().noquote() << QStringLiteral(
        "[Map] 参考建立：原点=(%1, %2) · 参考点局部(%3, %4) · refYaw=%5°"
        " · 差分航向=%6° · 当前航向(地图)=%7° · 航向零位=0°（位置/航向均取差分绝对坐标）")
           .arg(p.originX, 0, 'f', 2).arg(p.originY, 0, 'f', 2)
           .arg(localX, 0, 'f', 2).arg(localY, 0, 'f', 2)
           .arg(refYaw * 180.0 / M_PI, 0, 'f', 1)
           .arg(haveFix ? ryaw * 180.0 / M_PI : -999.0, 0, 'f', 1)
           .arg((localYaw + refYaw) * 180.0 / M_PI, 0, 'f', 1);
    // 现场自检：参考建立这一刻狗是朝东摆的，航向应当≈0
    if (haveFix)
    {
        const double headDeg = ryaw * 180.0 / M_PI;
        double checkDeg = headDeg - 360.0 * std::floor((headDeg + 180.0) / 360.0);
        if (_cfg.rtkAutoYawOffset)
        {
            // 自动标定：偏置是把"启动那几秒的原始航向"反过来算出来的，
            // 所以建参考时航向必然是 0 附近，这里只报"标定出的安装角"。
            if (_rtk)
                qInfo().noquote() << QStringLiteral(
                    "[Map] 航向偏置自动标定生效：YawOffsetDeg=%1° · 当前航向=%2°（应≈0）")
                       .arg(_rtk->yawOffsetDeg(), 0, 'f', 1).arg(checkDeg, 0, 'f', 1);
        }
        else if (_cfg.rtkCheckEastAtBoot && std::fabs(checkDeg) > 10.0)
        {
            qWarning().noquote() << QStringLiteral(
                "[Map] 自检：建参考时航向=%1°（狗朝东应≈0°）。要么把狗摆正朝东，"
                "要么把 Rtk/AutoYawOffset 设为 true 让它自己算")
                   .arg(checkDeg, 0, 'f', 1);
        }
    }

    // 融合偏移与重启判据基准都绑在旧参考点上，交给跟踪器统一作废（尺度/转角继续沿用）
    _rtk->onMapRefReset();
    // 参考朝向变了 → 地图系被整体旋转，差分系到地图系的转角估计与相对基准同时作废
    _rkBaseValid = false;
    _rkAnchorN = 0;
    // 差分跟随也要重新认基准：旧基准的平移是旧原点下的，继续用会把位姿拽偏
    _rkFollowValid = false;
    _rkFollowX = 0.0;
    _rkFollowY = 0.0;
    _rkFollowLogMs = 0;
    // 融合模块内部的零位只用于它自己的诊断日志（位姿直钉差分，零位恒 0）
    if (_cfg.rtkEnabled)
    {
        _fusion.requestYawZero(QStringLiteral("地图参考建立"));
    }
    // 标定成功即上锁：本次启动之后任何重标定请求都被函数开头的守卫挡掉。
    // （tryAutoMapReset 里自己也置一次，冗余无害；这里覆盖服务器手发 mapreset 的路径。）
    _autoCalibDone = true;
    return true;
}



// 差分结算 → 位姿修正
//
// 现场口径（用户确认 + 日志复核）：差分输出已经是地图坐标——正东 0°、顺时针
// 0~360、x 轴东正西负、y 轴南正北负，与 MapTransform 的地图系同向同号。
// 差分与本地图之间只剩一个未知量：
//   平移：差分原点 ≠ mapreset 原点，量级 1~3m，每次 mapreset 都变。
// 处理方式：平移用"一次基准 + 位移差"吸收，基准不逐站前移——前移会让每站
// 0.61×0.42m 格点的量化误差累积成随机游走。
// 旋转不在这里估计：mapreset 时差分角度被记成 0°（_rtkYawZero），之后
// 地图角 = 差分角 − 零位，运行期不再旋转地图系。
void MainController::applyRtkAnchor(double ax, double ay, double mapX, double mapY,
                                    int frames, double spread)
{
    ++_rkAnchorN;
    // _anchorSeq 只记"真正用差分结算过一次"的锚点（修正或复核通过），
    // 因为到点复核拿它判"锚点已生效"。基准建立那次只是记一个基准、不改位姿，
    // 若也自增，复核会在没有任何修正的情况下直接宣布"锚点已生效"并上报残差。

    if (!_rkBaseValid)
    {
        _rkBaseValid = true;
        _rkBaseRtkX = ax;
        _rkBaseRtkY = ay;
        _rkBaseMapX = mapX;
        _rkBaseMapY = mapY;
        qWarning().noquote()
            << QStringLiteral("[Anchor] 基准建立：差分(%1, %2) ↔ 地图(%3, %4)"
                              "（窗口 %5 帧 · 散布 %6m）——之后每次停稳用差分位移差校正地图位姿")
                   .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2)
                   .arg(mapX, 0, 'f', 2).arg(mapY, 0, 'f', 2)
                   .arg(frames).arg(spread, 0, 'f', 2);
        return;
    }

    const double drx = ax - _rkBaseRtkX;
    const double dry = ay - _rkBaseRtkY;
    const double dmx = mapX - _rkBaseMapX;
    const double dmy = mapY - _rkBaseMapY;
    const double lenR = std::sqrt(drx * drx + dry * dry);
    const double lenM = std::sqrt(dmx * dmx + dmy * dmy);

    // ---- 尺度（k）校核：差分位移是"真米数"，地图位移是 odom×当前 scale ----
    // 两者之比直接给出真实 k：k_true = k_cur × lenR / lenM。
    // 只管打印、不自动改 map：尺度会改变整张地图的坐标，现场跑任务时静默改
    // 会让正在执行的目标点在脚下移动；有偏差时用 mapline 重标一次更可控。
    if (!_cfg.rtkYawFollow && lenR >= 3.0 && lenM >= 2.0)
    {
        const double kTrue = _map.scale() * (lenR / lenM);
        const double devPct = (kTrue / _map.scale() - 1.0) * 100.0;
        if (std::fabs(devPct) >= 3.0)
            qWarning().noquote()
                << QStringLiteral("[Anchor] 尺度校核：本段差分 %1m / 地图 %2m → 真实 k≈%3"
                                  "（当前 k=%4，偏差 %5%）——建议按此重发 mapline")
                       .arg(lenR, 0, 'f', 2).arg(lenM, 0, 'f', 2)
                       .arg(kTrue, 0, 'f', 3).arg(_map.scale(), 0, 'f', 3)
                       .arg(devPct, 0, 'f', 1);
        else
            qInfo().noquote()
                << QStringLiteral("[Anchor] 尺度校核通过：本段差分 %1m / 地图 %2m → k≈%3"
                                  "（当前 k=%4，偏差 %5%）")
                       .arg(lenR, 0, 'f', 2).arg(lenM, 0, 'f', 2)
                       .arg(kTrue, 0, 'f', 3).arg(_map.scale(), 0, 'f', 3)
                       .arg(devPct, 0, 'f', 1);
    }

    // 地图位姿 = 固定基准 + 差分位移。
    // 不再有"转角闭环 δ"这一步：航向由 mapreset 零位 + 每帧钉入决定，
    // 运行期不允许再旋转地图系（那等于重标定角度）。
    const double tx = _rkBaseMapX + drx;
    const double ty = _rkBaseMapY + dry;
    const double ex = tx - mapX;
    const double ey = ty - mapY;
    const double err = std::sqrt(ex * ex + ey * ey);

    // 差分只会上报慢、不会出错：修正量大也照常采纳，不重置基准、不丢帧
    if (err > 2.0)
    {
        qWarning().noquote()
            << QStringLiteral("[Anchor] 差分修正量 %1m 偏大（断流期间里程计漂），按差分为准直接钉："
                              "地图(%2, %3) → 差分(%4, %5)")
                   .arg(err, 0, 'f', 2)
                   .arg(mapX, 0, 'f', 2).arg(mapY, 0, 'f', 2)
                   .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2);
    }

    if (err >= _cfg.rtkAnchorMinApplyM)
    {
        double lx = 0.0;
        double ly = 0.0;
        _map.toLocal(tx, ty, 0.0, &lx, &ly, nullptr);
        _dr.reset(lx, ly);
        ++_anchorSeq;   // 真发生了一次差分修正 → 到点复核可以据此结算
        qWarning().noquote()
            << QStringLiteral("[Anchor] 锚定修正 %1m：地图(%2, %3) → (%4, %5)"
                              "（差分(%6, %7) · 本段%8m · 窗口%9帧 · 散布%10m · 第%11次锚点）")
                   .arg(err, 0, 'f', 2)
                   .arg(mapX, 0, 'f', 2).arg(mapY, 0, 'f', 2)
                   .arg(tx, 0, 'f', 2).arg(ty, 0, 'f', 2)
                   .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2)
                   .arg(lenM, 0, 'f', 2)
                   .arg(frames).arg(spread, 0, 'f', 2)
                   .arg(_rkAnchorN);
    }
    else
    {
        // 矫正量小于阈值时不即位姿：差分输出量化在 0.61×0.42m 格点上，
        // 同一格内重复采样是恒定值（日志实测连续 67 帧不变），跟着改只会来回蹭。
        // 但这一步"差分已核对过一次、结论是不必修正"，对到点复核同样算一次有效
        // 结算（否则残差已经很小也要白等到超时）。
        ++_anchorSeq;
        qInfo().noquote()
            << QStringLiteral("[Anchor] 复核通过：残差 %1m < 阈值 %2m，不修正"
                              "（差分(%3, %4) · 本段%5m · 窗口%6帧 · 第%7次锚点）")
                   .arg(err, 0, 'f', 2)
                   .arg(_cfg.rtkAnchorMinApplyM, 0, 'f', 2)
                   .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2)
                   .arg(lenM, 0, 'f', 2)
                   .arg(frames).arg(_rkAnchorN);
    }

    // 关键：成功修正后"基准不动"。差分基准一旦前移，每站的量化误差就会
    // 一段一段累加进地图，停 10 次就有 10 次误差的随机游走；固定基准只保留
    // 一次常值偏置（可重复、可接受），漂移抑制效果完全一样。
}

// ============================================================
// 差分位置跟随（[Rtk] PosFollow=true）
//
// 现场口径：差分坐标是绝对真值，只是上报间隔不确定（慢），不会出错。
// 所以差分每来一个新值就把地图位姿钉到"基准 + 差分位移"上，里程计只在
// 差分没更新时于格点内推进；差分落后期间不停车、不重建基准、不重标定。
// ============================================================
// ============================================================
// 【绝对值对账 2026-12-17】
// 把位姿一步钉到差分真值。与 applyRtkFollowTo 的正常路径（每帧最多 0.35m、
// 摊到几十帧追平）不同，这里是"就地整体平移"。
//
// 只允许在两种时刻用：① 断流重锚那一帧 ② 掉固定/断流恢复、解除停车那一帧。
// 前提都是"狗确实停着"——停车期间挪位姿不会变成实位移；狗在走的时候钉，
// 等于把这几秒真实走过的路当成误差抹掉，位姿会倒退几米。
// ============================================================
bool MainController::dogStoppedForRtk() const
{
    // vx/yawRate 来自狗状态包（1Hz）。宁可多等一拍，不要拿 speed 判：
    // 17:23 那次狗已停稳，状态包里 speed 仍是 1.45m/s（陈旧值），
    // 用 speed 判会一直"在走"，对账永远不触发。
    return _st.valid
           && std::fabs(_st.vx) < 0.10
           && std::fabs(_st.yawRate) < 0.20;      // rad/s ≈ 11.5°/s
}

bool MainController::pinPoseToRtk(double ax, double ay)
{
    if (!_map.isActive())
        return false;

    double lx = 0.0;
    double ly = 0.0;
    _map.toLocal(ax, ay, 0.0, &lx, &ly, nullptr);

    _dr.reset(lx, ly);          // 死推算基准对齐真值
    _st.x = lx;                 // 控制节拍读的是 _st，当场同步，不等下一包
    _st.y = ly;
    _vIntX = lx;                // 差分速度积分的基准同步到真值
    _vIntY = ly;
    _vIntMs = nowMs();
    _vIntValid = true;
    ++_anchorSeq;               // 真发生了一次差分修正 → 到点复核可据此结算

    // 基准改成"这一个点 ↔ 这一个点"：之后 tx = 基准 + (差分增量)，行为一致
    _rkBaseValid = true;
    _rkBaseRtkX = ax;
    _rkBaseRtkY = ay;
    _rkBaseMapX = ax;
    _rkBaseMapY = ay;
    _rkFollowValid = true;
    _rkFollowX = ax;
    _rkFollowY = ay;
    return true;
}

// ============================================================
// 把位姿钉到差分推算位置：基准（平移）+ 差分位移
// 返回 true 表示位姿真的被修正了（_st/_dr 已同步）
// ============================================================
bool MainController::applyRtkFollowTo(double ax, double ay, double odomDx, double odomDy)
{
    double mx = 0.0;
    double my = 0.0;
    _map.toMap(_st.x, _st.y, _st.yaw, &mx, &my, nullptr);

    if (!_rkBaseValid)
    {
        _rkBaseValid = true;
        _rkBaseRtkX = ax;
        _rkBaseRtkY = ay;
        _rkBaseMapX = mx;
        _rkBaseMapY = my;
        _rkFollowValid = true;
        _rkFollowX = ax;
        _rkFollowY = ay;
        _rkReanchorPending = false;   // 刚建基准，之前积的断流标记已无意义
        qWarning().noquote()
            << QStringLiteral("[Anchor] 差分跟随基准：差分(%1, %2) ↔ 地图(%3, %4)"
                              "——以此为原点按差分增量跟随，钉回来仍是差分真值")
                   .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2)
                   .arg(mx, 0, 'f', 2).arg(my, 0, 'f', 2);
        return false;
    }

    const double drx = ax - _rkBaseRtkX;
    const double dry = ay - _rkBaseRtkY;

    // 【断流重锚】把基准前移到"当前差分 ↔ 当前地图"，位姿保持不动、误差归零。
    // 这一步替代了"把 1.5s 累积的 1.82~2.85m 当成漂移硬拉"——那才是现场
    // "冲过终点又转回来"的直接来源。重锚后这段位移由 odom 继续承担。
    if (_rkReanchorPending)
    {
        _rkReanchorPending = false;

        // ============================================================
        // 【断流重锚 · 绝对值对账 2026-12-17 现场】
        // 老口径"位姿不动、基准前移"的前提是：断流那几秒的位移由里程计承担得住。
        // 里程计一旦跑飞，重锚就把错位永久固化 —— 之后每帧 err 只剩 0.05m，
        // 差分跟随永远回不去。
        //
        // 17:23 那次实证：差分掉固定 4.5s，位姿按最后一帧差分速度 1.45m/s
        // 积出 6.4m 幻影位移（狗实际只滑了 0.4m，恢复后差分仍原地不动）；
        // 重锚把这 6.4m 钉进基准，之后服务端重发的 28 条路径全被
        // "首点距本机 >3m" 拒掉，狗一动不动站到收工。
        //
        // 现在：差分固定解 + 狗确实停着 + 偏差 > [Rtk] ReanchorSnapM（默认 1.0m，
        // 远超格点量化 0.61m 与正常打滑）→ 位姿直接钉回差分。
        // 狗还在走就不钉（会把真实位移抹掉），保持老口径并在日志里说明。
        // ============================================================
        const double gapM = std::hypot(ax - mx, ay - my);
        if (_cfg.rtkReanchorSnapM > 0.0 && rtkPosFixed(nullptr)
            && dogStoppedForRtk() && gapM > _cfg.rtkReanchorSnapM
            && pinPoseToRtk(ax, ay))
        {
            qWarning().noquote()
                << QStringLiteral("[Anchor] 断流重锚对账：位姿与差分差 %1m（>%2m 且狗已停稳）"
                                  "→ 位姿直接钉回差分(%3, %4)，不保留里程计跑出来的位置")
                       .arg(gapM, 0, 'f', 2).arg(_cfg.rtkReanchorSnapM, 0, 'f', 2)
                       .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2);
            return true;
        }

        _rkBaseRtkX = ax;
        _rkBaseRtkY = ay;
        _rkBaseMapX = mx;
        _rkBaseMapY = my;
        _rkFollowValid = true;
        _rkFollowX = ax;
        _rkFollowY = ay;
        if (gapM > _cfg.rtkReanchorSnapM)
        {
            static qint64 s_lastGapLogMs = 0;
            const qint64 tNow = nowMs();
            if (tNow - s_lastGapLogMs > 5000)
            {
                s_lastGapLogMs = tNow;
                qWarning().noquote()
                    << QStringLiteral("[Anchor] 断流重锚：位姿与差分差 %1m，但狗在动"
                                      "（vx %2m/s · yawRate %3°/s）→ 保持位姿、基准前移，"
                                      "由逐帧跟随收（停稳时改为一次性钉回）")
                           .arg(gapM, 0, 'f', 2)
                           .arg(_st.vx, 0, 'f', 2)
                           .arg(_st.yawRate * kRadToDeg, 0, 'f', 1);
            }
        }
        return false;
    }

    // 差分帧描述的是 t-τ 时刻（τ 由 updateRtkDelay 在线估）。目标位置必须
    // 加上"从 t-τ 到现在走掉的 odomDx/odomDy"，否则位姿永久落后 v·τ：
    // 2m/s × 1.3s ≈ 2.6m，导航据此以为"还没到"，于是一路冲过终点再转头回来。
    // τ 估成 0 时这两项为 0，退化成旧行为。
    const double tx = _rkBaseMapX + drx + odomDx;
    const double ty = _rkBaseMapY + dry + odomDy;
    const double ex = tx - mx;
    const double ey = ty - my;
    const double err = std::sqrt(ex * ex + ey * ey);

    // ============================================================
    // 【主动停车等差分】（Rtk/HoldOnLagM > 0 才启用，默认关）
    //
    // 现场 11-26 的提议：差分滞后 1~2s，狗全速跑的时候位姿永远追不平
    // （实测 [Anchor] 偏差 0.45m 一路爬到 6.07m），不如走几米就停一下。
    //
    // 这里就用现成的守门通道：置 _rtkHold → NavBridge 只发零速、不推进导航；
    // 差分连续稳定 N 帧（GuardRecoverFrames）后 updateRtkGuard 会在没有位移
    // 的情况下把位姿钉到差分，再清 _rtkHold 继续任务。停车期间不走路，
    // 钉位姿不会变成实位移，速度尺度也就此校准一次。
    //
    // 闸门：只在导航推进段触发（对准段位置本来就不累积，停了反而把一次对准
    // 切成几段）、两次间隔不少于 HoldOnLagGapMs。
    // ============================================================
    if (_cfg.rtkHoldOnLagM > 0.0 && !_rtkHold && _navigator
        && _navigator->isActive() && !_navigator->isAligning()
        && (nowMs() - _rkLagHoldMs) > _cfg.rtkHoldOnLagGapMs
        && err > _cfg.rtkHoldOnLagM)
    {
        _rtkHold = true;
        _rkLagHoldMs = nowMs();
        _rtkHoldWhy = QStringLiteral("偏差 %1m 超阈值 %2m，停车等差分")
                          .arg(err, 0, 'f', 2).arg(_cfg.rtkHoldOnLagM, 0, 'f', 2);
        qWarning().noquote()
            << QStringLiteral("[Rtk] 主动停车等差分：位姿与差分偏差 %1m（阈值 %2m）→ "
                              "停车，差分稳定后原地钉位姿再继续")
                   .arg(err, 0, 'f', 2).arg(_cfg.rtkHoldOnLagM, 0, 'f', 2);
    }

    // 差分是绝对真值，但不能"重置基准"：基准一前移（_rkBaseMapX/Y 改到当前
    // 地图），地图坐标就整体偏离差分绝对值一个常量，之后每帧 err 又只有
    // 0.x m、照样"钉得动"，偏移永远不会被发现（实测固化 5.3m，导航按偏移
    // 后的位置算剩余距离，一直以为没到点，就是现场"总跑过头"）。
    // 跟随策略：偏移一阶滤波 + 速率限，取代原来的"每帧最多 0.60m"限幅。
    //
    // 为什么不能用 0.60m/帧：差分帧周期实测 0.26~0.37s，0.60m/帧 折合 1.6~2.3m/s
    // 的修正速率，现场表现就是位姿瞬移（15:04:31 一帧 y 从 -22.96 跳到 -22.22，
    // 0.74m），导航剩余距离随之突变，狗跟着甩一次舵。
    // 而差分本身滞后 1~2s，这份值描述的是"过去"，瞬移等于把过去的位置当此刻用。
    //
    // 现在的口径：
    //   <0.15m         格点量化噪声，不动
    //   0.15m ~ 3.0m   一阶趋近（τ=0.8s）+ 速率上限 1.5m/s
    //   ≥3.0m          里程计已彻底不可信（实测出现过 613m 差），硬对齐（同为 1.5m/s）
    //
    // 速率上限为什么从 0.35 提到 1.5：0.35 是按"慢速走、差分稳定"定的，
    // 现在狗跑到 1.4~1.7m/s，差分相对里程计的漂移以同样的量级累积，
    // 0.35m/s 的修正速度永远追不上 —— 位姿就在原地"卡住"（实测 15:36:16.7
    // → 17.8 一秒内 local 只从 13.53 挪到 13.50，而 vx=1.38、差分已经走出去
    // 1.5m）。导航拿着这个卡住的位姿判定"还剩 5.4m"，forwardJoy 一直给 2，
    // 狗一路满速冲过终点 —— 这就是"走错且超出终点很多"。
    // 1.5m/s ≈ 狗的实际最高速，保证修正不会落后于漂移；它仍不构成瞬移
    // （0.26s 帧周期 = 0.39m/帧，小于差分格点 0.61m），一阶项负责平滑。
    // ============================================================
    // 【运动段门控】2026-11-27 17:44 现场：狗在走的时候，位姿每结算一次被拽
    // 0.18~1.55m，方位角随之瞬变，turnJoy 一秒内满舵反向两次（-1 → +1），
    // 狗只能左右扭，轨迹成了"圆弧叠锯齿"；差分单帧跳 1.05m/1.55m 时更明显。
    // 口径改成：
    //   ① 对准段（原地转）：完全冻结位置修正 —— 修正一挪位姿，方位角就变，
    //      对准永远收不进去（17:44:29 那次 5 秒只从 -61.7° 收到 -7.7°）；
    //   ② 运动中（导航 active、已起步、速度 >0.15m/s）：位置由里程计主导，
    //      差分只慢修（0.35m/s ≈ 0.17m/帧），单帧步长 >0.60m 判野值/串源，
    //      整帧按"重锚"吸收（基准前移、位姿不动），绝不把 1m 的跳当位移用；
    //   ③ 停稳（速度 ≤0.15m/s 或导航不 active）：沿用原分档，1.5m/s 追平 ——
    //      这是停稳锚点与到点复核要用的那条路。
    // ============================================================
    const bool navActive = (_navigator && _navigator->isActive());
    const bool aligning  = (navActive && _navigator->isAligning());
    // 【分段直线模式的对准段不冻结位置】
    // 冻结的原因只有一个：位置一挪，Pure Pursuit / AlignThenGo 的"目标方位角"
    // 就跟着变，对准永远收不进去。分段直线模式的对准目标是锁定的段方向
    // （与位置无关），而狗在对准时要低速前进来维持 walk 步态 —— 不修正的话
    // 每段起步前会白走 1~2m 的未修正位移，直接吃掉 1m 的路径误差指标。
    const bool legAlign = (_navigator && _navigator->isPathMode()
                           && _navigator->params().pathLegMode);
    // 【判据不能看 _st.speed】2026-11-27 17:56 现场：状态包只有 1Hz，打滑时
    // 推算速度常在 0.12~0.25m/s 之间，用 >0.15 判"在走"会让一半帧误判成
    // 静止，于是走 1.5m/s 分支：一次任务里结算 52 次、单次 0.75~1.67m，
    // 位姿仍被拽走 —— 这一轮比上一轮更差就是这个原因。
    // 口径：导航在跑、且不在对准段，就是运动段，与速度读数无关。
    const bool moving    = (navActive && !aligning);

    if (aligning && !legAlign)
        return false;   // 对准段冻结：位姿连续，方位角才稳定

    if (moving)
    {
        double stepM = 0.0;
        if (_rkFollowValid)
            stepM = std::hypot(ax - _rkFollowX, ay - _rkFollowY);
        // 【信任基线版 2026-11-30】只剩一个"完全不可能"的兜底：单帧 >6m。
        // 3.2m/s × 1.3s 最长延迟抖动 = 4.16m，6m 之上才认为串源/整体平移。
        // 原来 0.60m 的门限（≈2.3m/s）让狗一跑起来每帧都"重锚吸收"，
        // 位姿永远不吃差分、纯靠里程计积分，导航看到的位置一路滞后。
        if (stepM > 6.0)
        {
            _rkBaseRtkX = ax;
            _rkBaseRtkY = ay;
            _rkBaseMapX = mx;
            _rkBaseMapY = my;
            _rkFollowValid = true;
            _rkFollowX = ax;
            _rkFollowY = ay;
            const qint64 tLog = nowMs();
            if (_rkHardLogMs == 0 || (tLog - _rkHardLogMs) >= 2000)
            {
                _rkHardLogMs = tLog;
                qWarning().noquote()
                    << QStringLiteral("[Anchor] 运动段差分单帧跳 %1m（门限 6.00m）："
                                      "判串源/整体平移，本帧重锚吸收")
                           .arg(stepM, 0, 'f', 2);
            }
            return false;
        }
    }

    // 【信任基线版 2026-11-30】位置一步对齐，不做渐进追平。
    // 前提：差分是真值，延迟已在 syncRtkFollow 用 "RTK(t-τ) + [odom(t)-odom(t-τ)]"
    // 补回此刻；这里的 err 是"里程计与真值之间的残差"，按下面的单帧限速吃掉后
    // 紧接着 _dr.reset 到修正后的位置，下一帧残差就只剩这一拍没吃完的部分。
    if (err < 0.05)
    {
        _rkFollowValid = true;
        _rkFollowX = ax;
        _rkFollowY = ay;
        // 位姿本来就是差分真值：把速度积分的基准同步过来，下一段运动从真值起算
        _vIntX = _st.x;
        _vIntY = _st.y;
        _vIntMs = nowMs();
        _vIntValid = true;
        return false;
    }
    // ============================================================
    // 【单帧修正限速 0.35m】2026-11-30 18:42 现场：一步对齐（corr=err）把每个
    // 差分帧的残差一次性吃掉，实测单帧 1.26/2.05/2.12m，位姿 4Hz 跳 1~2m，
    // 目标方位角随之跳 57°，turnJoy 连续 30 秒贴着 1，狗绕着 1.5m 外的航点
    // 打转。0.35m ≈ 1.35m/s × 0.26s 帧周期，正好是"狗在一个差分周期内
    // 可能走出的物理位移"，超过它的部分只可能是补偿误差，必须摊到后续几帧，
    // 绝不能一拍吃进去。残差 2m 时约 6 帧（1.6s）收敛到位，期间轨迹连续。
    // ============================================================
    const double corr = qMin(err, 0.35);

    const double ux = (err > 1e-9) ? (ex / err) : 0.0;
    const double uy = (err > 1e-9) ? (ey / err) : 0.0;
    const double kx = mx + ux * corr;
    const double ky = my + uy * corr;

    double lx = 0.0;
    double ly = 0.0;
    _map.toLocal(kx, ky, 0.0, &lx, &ly, nullptr);
    _dr.reset(lx, ly);          // 下一个状态包起，_st 就从这里继续积分
    _st.x = lx;                 // 控制节拍读的是 _st，当场同步，不等下一包
    _st.y = ly;
    _vIntX = lx;                // 差分速度积分的基准同步到真值，残差由此清零
    _vIntY = ly;
    _vIntMs = nowMs();
    _vIntValid = true;
    ++_anchorSeq;               // 真发生了一次差分修正 → 到点复核可据此结算
    _rkFollowValid = true;
    _rkFollowX = ax;
    _rkFollowY = ay;

    const qint64 tNow = nowMs();
    if (_rkFollowLogMs == 0 || tNow - _rkFollowLogMs >= 1000)
    {
        _rkFollowLogMs = tNow;
        qInfo().noquote()
            << QStringLiteral("[Anchor] 差分跟随 %1m：地图(%2, %3) → (%4, %5)"
                              "（差分(%6, %7) · 第%8次结算）")
                   .arg(err, 0, 'f', 2)
                   .arg(mx, 0, 'f', 2).arg(my, 0, 'f', 2)
                   .arg(kx, 0, 'f', 2).arg(ky, 0, 'f', 2)
                   .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2)
                   .arg(_anchorSeq);
    }
    return true;
}

void MainController::syncRtkFollow()
{
    if (!_cfg.rtkEnabled || !_rtk || !_st.valid)
        return;
    if (!_map.isActive())
        return;

    double ax = 0.0;
    double ay = 0.0;
    double ayaw = 0.0;
    qint64 fixMs = 0;
    if (!_rtk->lastFix(&ax, &ay, &fixMs, &ayaw))
        return;

    // 静止期判"接收机重解"（差分坐标整体平移）：位姿必须保持不动地重锚，
    // 否则那一下平移会被 applyRtkFollowTo 当成狗走了 3m 硬拉进位姿。
    if (_rtk->takeStaticRebase())
        _rkReanchorPending = true;

    // 同一帧（同一份差分坐标+航向）重复调用直接跳过：
    // ① 串口 10Hz 与 MQ 通道可能各调一次；② 门控拒绝的帧 lastFix 不变但帧时刻变了。
    // 不跳过的话，位姿会被反复拽回同一个差分格点：odom 每拍走掉的增量都被
    // "err→1.5m/s 追平"吃掉，表现为位姿粘住不动、导航以为没到点而一路死走。
    //
    // 【2026-12-21 差分直钉】判重必须把航向一起算进来：
    // 原地转正时固定解往往整拍吐出同一格坐标（位置逐位相同），但航向在变；
    // 只按位置判重会把"原地转正期间唯一的航向真值"整段跳过 → 对准环拿旧航向
    // 满舵转、转完残差几十度。所以：
    //   位置+航向都没变 → 整帧跳过（沿用原逻辑）；
    //   只有位置没变、航向变了 → 只钉航向，然后直接返回，绝不进位置跟随分支
    //      （进了就会退回到"位姿粘在格点上"的老问题）。
    const bool samePos = (ax == _rkSyncedFixX) && (ay == _rkSyncedFixY);
    const bool sameYaw = (ayaw == _rkSyncedFixYaw);
    if (samePos && sameYaw)
        return;
    const bool yawOnly = samePos && !sameYaw;
    _rkSyncedFixMs = fixMs;
    _rkSyncedFixX  = ax;
    _rkSyncedFixY  = ay;
    _rkSyncedFixYaw = ayaw;

    // 差分航向：绝对真值，链路延迟 τ=Rtk/DelaySec（当前 0.15s）。
    // 旧口径是"只用来校准陀螺链偏置，不能每帧赋给当前朝向"——那套在"转动就冻结"
    // 的前提下或许成立，实际结果是整跑不校（见下）。
    // 现在代价算清楚了：钉到 t-τ 的代价是 τ×ω，τ=0.15、55°/s 转向也就 8°；
    // 而不钉的代价是残差长期 13~28° 没人纠（4.7m 段横着走 1.4m）。
    // 8° 有界且转弯结束即归零，20° 无界且永不归零 —— 所以改成直钉。
    // 帧间由 YawStabilizer 的陀螺积分桥接，并由"12° 监督钳位"兜住上游故障。
    //
    // 【2026-12-21 起：对差分航向"直钉"，不再冻结】
    // 用户现场确认"差分数据稳定、运行期一律相信差分"，YawStabilizer 已改成
    // 每帧钉到差分(t-τ)、只留 63°/s 的物理速率门 + 175° 野值门；
    // 原先两层"转动就冻结"（fastTurn / |gyro|>5°/s）已拆除，
    // 因为狗走路时 gyro_z 常年 17~62°/s，冻结等于整跑都不校（局部残差恒 13~28°）。
    // 对准阶段现在也照常钉：对准环拿到的是真航向，残差才收敛得准。
    if (_cfg.rtkYawFollow && _map.hasReference())
    {
        const double mapYaw = DogProtocol::radStd(ayaw - _rtkYawZero);
        const double localYaw = _map.mapYawToLocalYaw(mapYaw);

        // fastTurn 用"差分自身角速度"判，不用 _st.yawRate：
        // 状态包 1Hz + 300ms 时效，快转时反而会读到 0，导致误判成慢速强校。
        const qint64 nowY = (fixMs > 0) ? fixMs : nowMs();
        bool fastTurn = false;
        if (_yfSeen && (nowY - _yfPrevMs) > 50)
        {
            const double dtY = static_cast<double>(nowY - _yfPrevMs) / 1000.0;
            const double dyawRad = DogProtocol::radStd(ayaw - _yfPrevYaw);
            fastTurn = std::fabs(dyawRad / dtY) > (5.0 * M_PI / 180.0);
        }
        _yfPrevYaw = ayaw;
        _yfPrevMs = nowY;
        _yfSeen = true;

        const qint64 yawFixMs = nowY - static_cast<qint64>(_rtkDelaySec * 1000.0);

        // 对准/旋转期的保护已全部由 YawStabilizer 内部承担（2026-12-21 差分直钉）：
        //   速率门：单帧最多吃 63°/s×dt+10°（≤60°）的残差，2~3 帧贴住真值；
        //   野值门：|err|>175° 单帧丢弃、连续同号 3 帧才认；
        //   监督钳位：帧间输出最多偏离最近真值 12°，差分断流 >400ms 自动解除。
        // 这里不再额外冻结，否则对准结束后航向与差分不一致、狗以为朝对了实际歪着。
        _yaw->applyExternalCorrection(localYaw, yawFixMs, fastTurn);
        _st.yaw = _yaw->yaw();

        // ============================================================
        // 【撤回"差分硬对齐" · 2026-12-08 18:40 现场证伪】
        // 上一版在这里加过"陀螺链与差分差 >45° 连续 3 帧就 forceReference 到差分"。
        // 这一跑直接把它证伪：18:40:50 差分航向瞬间跳到 233.8°，而同期里程计是
        // 288.3°（差 -54.5°）、实际行进方向 282.7°（行进校核），差分自己才是野值。
        // 硬对齐把导航航向从 -71° 一把拽到 -123°（0.2s 内 52°），
        // 于是 [LegS] 航向偏差 -21.9° → +18.0° 反向打舵，横距一路漂到 1.6m，
        // 最后从末点旁边 1.46m 掠过 —— 比不改还差。
        // 结论：差分航向能"慢慢校"（gain 0.10、单帧 ≤1.5°，连续性由 YawStabilizer
        // 的 persist 判据兜住），但绝不能拿来"硬对齐"。此处不再强制。
        // ============================================================

        // 诊断：报告"差分帧龄 + τ + 偏置 + 当前航向"。编排正常时偏置应在 ±3° 内
        // 缓慢变化（只吸收陀螺漂移）；若偏置持续被 3°/帧 顶着走，说明 τ 估小了。
        const qint64 nowD = nowMs();
        if (_rkYawAlignLogMs == 0 || (nowD - _rkYawAlignLogMs) >= 5000)
        {
            _rkYawAlignLogMs = nowD;
            // 【口径修正 2026-12-21】原来只打"差分(t-τ)地图"和"当前航向"，
            // 前者是地图系、后者是局部系，两者天生差一个固定旋转（这次 169.5°），
            // 现场按这一行判读会误以为航向错了 170°。现在三个同口径量：
            //   帧内残差 = 钉之前差分与陀螺链的差（每帧应该很小；持续 10° 以上就是
            //              τ 偏小或差分噪声，能量化：τ 误差 ≈ 残差 ÷ 差分角速度）
            //   局部残差 = 钉完之后还差多少（≈0 说明钉住了；大说明这帧被野值门拒了）
            const double localResidualDeg =
                DogProtocol::radStd(localYaw - _yaw->yaw()) * kRadToDeg;
            qInfo().noquote()
                << QStringLiteral("[Rtk] 航向对齐：差分(t-τ)地图 %1° · τ=%2s · "
                                  "帧龄 %3ms · 偏置 %4° · 当前航向 %5° · "
                                  "帧内残差 %6° · 局部残差 %7°")
                       .arg(mapYaw * kRadToDeg, 0, 'f', 1)
                       .arg(_rtkDelaySec, 0, 'f', 2)
                       .arg(nowD - nowY)
                       .arg(_yaw->externalBias() * kRadToDeg, 0, 'f', 2)
                       .arg(_yaw->yaw() * kRadToDeg, 0, 'f', 1)
                       .arg(_yaw->lastExtErrDeg(), 0, 'f', 1)
                       .arg(localResidualDeg, 0, 'f', 1);
        }
    }

    // 【2026-12-21 差分直钉】只有航向变了（原地转正）：航向已经钉完，位置没新信息，
    // 绝不能进下面的位置跟随 —— 那会把位姿反复拽回同一个格点，表现是"位姿粘住"。
    if (yawOnly)
        return;

    // 位置跟随：仅在 PosFollow 且位姿走 dr 时生效（角度路径已在上面独立完成）
    if (!_cfg.rtkPosFollow || !_cfg.posePosSourceDr)
        return;

    // 【2026-12-17】位置跟随只吃固定解。单点解的位置偏 1~4m，而跟随是
    // "每帧最多 0.35m" 慢慢拖 —— 拖起来一点都不像野值（日志里"差分跟随"
    // 一直是 0.05~0.10m 的正常小步），几秒就能把位姿整体拖偏几米。
    // 这一次切在源头：非固定解本拍不做位置跟随，位姿交给里程计（1% 量级）。
    // 注意上面的航向校准不受影响：双天线定向单独有效时（posFix=1/headFix=3）
    // 航向仍是可信的，没必要一起停。
    if (!rtkPosFixed(nullptr))
        return;

    const qint64 nowFix = fixMs > 0 ? fixMs : nowMs();

    // 差分帧到达间隔必须在 updateRtkDelay 之前取（它末尾会把 _rkPrevFixMs 刷成当前值）
    const qint64 fixGapMs = (_rkPrevFixMs > 0) ? (nowFix - _rkPrevFixMs) : 0;

    // 差分流超过 1.5s 没新帧：速度外推失去依据，停用（退回里程计兜底），
    // 否则位姿会沿最后那个速度一直外推出去。
    if (_rkVelValid && _rkVelMs > 0 && (nowFix - _rkVelMs) > 1500)
    {
        _rkVelValid = false;
        _rkVelX = 0.0;
        _rkVelY = 0.0;
    }

    // 【差分速度】用差分自己相邻两帧求 v（同源同尺度），τ 补偿量 = v·τ。
    // 取代"里程计窗口位移"——那个量受 odom 1Hz 成块刷新 + 尺度偏小 3 倍影响，
    // 补偿不足，位姿每秒被差分跟随硬拽一次（单拍 1.2m 阶跃）。
    if (_rkPrevFixMs > 0 && nowFix > _rkPrevFixMs)
    {
        const double dtV = static_cast<double>(nowFix - _rkPrevFixMs) / 1000.0;
        if (dtV >= 0.05 && dtV <= 1.2)
        {
            const double vxN = (ax - _rkPrevFixX) / dtV;
            const double vyN = (ay - _rkPrevFixY) / dtV;
            if (!_rkVelValid)
            {
                _rkVelX = vxN;
                _rkVelY = vyN;
                _rkVelValid = true;
            }
            else
            {
                // 差分位置是 0.6×0.4m 格点量化的，单帧速度噪声大 → 0.30 慢平滑
                _rkVelX = 0.70 * _rkVelX + 0.30 * vxN;
                _rkVelY = 0.70 * _rkVelY + 0.30 * vyN;
            }
            // 物理上限：遥控满杆实测 3.16~3.27m/s，超过一定是格点跳
            const double vAbs = std::sqrt(_rkVelX * _rkVelX + _rkVelY * _rkVelY);
            if (vAbs > 3.60 && vAbs > 1e-6)
            {
                _rkVelX *= 3.60 / vAbs;
                _rkVelY *= 3.60 / vAbs;
            }
            _rkVelMs = nowFix;
            const qint64 tvl = nowMs();
            static qint64 s_velLogMs = 0;
            if (tvl - s_velLogMs >= 5000)
            {
                s_velLogMs = tvl;
                qInfo().noquote()
                    << QStringLiteral("[Rtk] 差分速度 %1m/s（x %2 · y %3）· 补偿 v·τ=%4s → %5m")
                           .arg(vAbs, 0, 'f', 2)
                           .arg(_rkVelX, 0, 'f', 2).arg(_rkVelY, 0, 'f', 2)
                           .arg(_rtkDelaySec, 0, 'f', 2)
                           .arg(vAbs * _rtkDelaySec, 0, 'f', 2);
            }
        }
    }

    // τ 在线估计：差分帧描述的是 t-τ，先把 τ 估出来才能把"过去的真值"接回此刻
    updateRtkDelay(ax, ay, nowFix);

    // 同格冻结：差分上报值没变（还停在上一个格点）。原来这里直接 return，
    // 位姿完全交给 DrPose——而 odom 是 1Hz 成块刷新、尺度只有真值 1/3，
    // 于是这 0.5~1s 位姿基本是冻的，等下一格出现再一次性拽 1m。
    // 现在不再跳过：位置按差分速度继续外推（下面的 extra），一格之内也能连续走。
    const bool rkRepeat = _rkGuardSeen
                          && std::fabs(ax - _rkGuardLastX) < 1e-6
                          && std::fabs(ay - _rkGuardLastY) < 1e-6;
    if (!rkRepeat || _rkHoldSinceMs == 0)
        _rkHoldSinceMs = nowFix;

    _rkGuardSeen = true;
    _rkGuardLastX = ax;
    _rkGuardLastY = ay;
    if (!rkRepeat)
        _rkGuardLastChangeMs = nowFix;

    // 【断流重锚】gap > 1.2s 说明差分流丢了 1~1.5s，这一帧数值是"累积位移"。
    // 此时绝不能当成漂移去拉（见 MainController.h 里 _rkReanchorPending 的注释）。
    if (fixGapMs > 1200)
    {
        _rkReanchorPending = true;
        qWarning().noquote()
            << QStringLiteral("[Rtk] 差分断流 %1ms 后恢复（差分(%2, %3)）：本次按"
                              "重锚处理，位移由里程计承担，不做跨段拉位姿")
                   .arg(fixGapMs)
                   .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2);
    }

    // 把"t-τ 的真值"接回此刻：pose(t) = RTK(t-τ) + τ 位移
    // τ≈0 时第二项为 0，退化成旧行为，所以这一改动在 τ 未估出来前是安全的。
    //
    // 口径沿革：11-30 曾改成"τ 位移优先取里程计环实测"（当时的现象是绕圈时
    // 差分速度向量互相抵消、外推量只剩一半）。12-03 现场反过来暴露了它的问题：
    // 里程计是 1Hz 成块刷新的，3m/s 时 odomAt(t-τ)/odomAt(t) 时同时不同块，
    // 位移在 0 和一整块之间阶跃，遥控前进时图标先冲到真值前面又被拽回来。
    // 现在改回"差分速度×τ"，与位姿每拍的 _vInt 外推用同一个速度源，两条链
    // 同一时间轴；里程计只在前者失效（断流 >1.5s）时兜底。
    // ============================================================
    double odomDx = 0.0;
    double odomDy = 0.0;
    bool   dispOk = false;

    // ============================================================
    // 【外推与补偿必须同源 2026-12-03 现场：遥控前进时图标先冲到前面又回来】
    //
    // 位姿每拍的前进量来自 _vInt（差分速度积分），τ 位移却取自里程计环——
    // 两条链在 3m/s 时差出 1m 级：odom 是 1Hz 成块刷新，odomAt(t-τ)/odomAt(t)
    // 经常落在同一块（差 0）或跨一整块（差 0.5~1m），于是补偿量在 0 和满值之间
    // 阶跃，目标位置时前时后，图标就"跑前面 → 被拽回"。
    // 口径改成：τ 位移也用 _rkVel（与 _vInt 同一个速度），两条链同一时间轴；
    // 里程计只在差分速度失效（断流 >1.5s）时兜底。
    // ============================================================
    if (_rtkDelaySec > 0.02 && _rkVelValid)
    {
        // extra（格点保持时长）截到 0.35s：一格之内补一点，不让外推量自己长起来
        double extra = 0.0;
        if (_rkHoldSinceMs > 0 && nowFix > _rkHoldSinceMs)
        {
            extra = static_cast<double>(nowFix - _rkHoldSinceMs) / 1000.0;
            if (extra > 0.35) extra = 0.35;
        }
        odomDx = _rkVelX * (_rtkDelaySec + extra);
        odomDy = _rkVelY * (_rtkDelaySec + extra);
        dispOk = true;
    }

    if (!dispOk && _rtkDelaySec > 0.02 && _nav && _map.hasReference())
    {
        const qint64 tDelay = nowFix - static_cast<qint64>(_rtkDelaySec * 1000.0);
        double ox0 = 0.0, oy0 = 0.0, ox1 = 0.0, oy1 = 0.0;
        if (_nav->odomAt(tDelay, &ox0, &oy0) && _nav->odomAt(nowFix, &ox1, &oy1))
        {
            const double rdx = ox1 - ox0;
            const double rdy = oy1 - oy0;
            const double rlenRaw = std::sqrt(rdx * rdx + rdy * rdy);

            // 【原地转冻结】原地转身不产生位移，但足端打滑会让里程计报出 1m 级
            // 虚位移（实测 6 秒原地转 118°，里程计 1.48m、差分只有 0.41m）。
            // 这时位移取 0，位置完全交给差分，不用回去走"差分速度外推"那条路
            // （那条路在转弯时正是量值被抵消最严重的工况）。
            const bool spinInPlace = _st.valid
                                     && (std::fabs(_st.yawRate) > 0.40)
                                     && (std::fabs(_st.vx) < 0.15);
            if (spinInPlace)
            {
                dispOk = true;
            }
            else if (rlenRaw > 1e-6)
            {
                // 【坐标旋转】odomAt 给的是狗体局部坐标（x=前、y=左、逆时针正），
                // 而 tx/ty 是地图坐标（x=东、y=南、顺时针正）。直接把局部增量加到
                // 地图上等于"不管狗朝哪都当前进方向是东"，狗一转向位移就错向。
                // 2026-11-27 18:22 现场：原地右转 118° 期间里程计增量被原样加到地图，
                // 位姿被推去西北，与真实朝向（南偏西）差 180°。
                //
                // 与 MapTransform::toMap 同口径（纯旋转）：地图角 = 局部角 + refYaw。
                const double rlen = rlenRaw * _odomScale;
                const double thetaL = std::atan2(rdy, rdx);
                const double heading = DogProtocol::radStd(thetaL + _map.refYaw());
                odomDx = rlen * std::cos(heading);
                odomDy = rlen * std::sin(heading);
                dispOk = true;
            }
        }
    }
    // 兜底：差分速度失效（断流 >1.5s）且里程计环也没样本时，τ 位移按 0 处理，
    // 位姿原地等下一帧差分，绝不用 "速度×固定 τ" 硬推（那会把位姿推到真值前面）。
    applyRtkFollowTo(ax, ay, odomDx, odomDy);
}

// ============================================================
// 差分延时 τ 在线估计
//
// 原理：差分相邻两帧的位移 dR 是"真实走过的位移"，只是它发生在 t-τ 窗口。
// 而里程计在 (t-τ-dtFix, t-τ) 窗口内的位移 dO(τ) 应当与 dR 相等。
// 所以扫 τ∈[0,3]s，取 ‖dO(τ) - dR‖² 最小的那个 τ。
//
// 为什么必须用纯 odom 而不是融合位姿：融合位姿已经被差分校正过，
// 拿它去对齐差分等于自反馈，估出来恒接近 0。
//
// 采信条件：最优残差必须明显优于 τ=0（<60%）。匀速直线时 τ 本来不可辨识，
// 这时候宁可不改，也不要被量化锯齿推着乱跳。
// ============================================================
void MainController::updateRtkDelay(double ax, double ay, qint64 fixMs)
{
    if (!_nav || fixMs <= 0)
        return;

    // 【信任基线版 2026-11-30】链路延迟按定值用，不再靠里程计拟合。
    // 现场实测这条链路的延迟就是 1.0~1.3s（狗走了 1 秒多，差分才报出刚才的
    // 坐标）；而打滑 40~85% 时里程计位移只是差分位移的一个比例缩放，任何 τ
    // 都拟合得上，最优解随机落在 0~0.3 —— 下面的采信条件（残差 <0.15m 且优于
    // τ=0 的 60%）永远不成立。结果 τ 被卡在下限，位置补偿实际等于关闭：
    // 日志里"补偿后(-3.10, -7.55)"与"服务端(-3.097, -7.550)"一模一样，
    // odomDx/odomDy 恒为 0，而同期"里程计地图(-0.24, 0.22)"与差分差 3m 以上。
    if (_cfg.rtkFixedDelaySec > 0.05)
    {
        _rtkDelaySec = _cfg.rtkFixedDelaySec;

        // 【里程计尺度仍要学】τ 定值直返会跳过下面的拟合块，顺带把 _odomScale
        // 也一起跳过了（一直停在 1.0）。现场 odom 位移只有差分位移的 1/3，
        // 尺度错 3 倍是"位姿每秒落后约 1m、再被差分跟随一秒拽回一次"的另一半
        // 原因（另一半是补偿量取 odom 窗口位移）。这里只学尺度，不动 τ。
        if (_rkPrevFixMs > 0 && fixMs > _rkPrevFixMs && _nav)
        {
            const double dtF = static_cast<double>(fixMs - _rkPrevFixMs) / 1000.0;
            if (dtF >= 0.05 && dtF <= 1.2)
            {
                double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
                if (_nav->odomAt(fixMs, &x0, &y0)
                    && _nav->odomAt(fixMs - static_cast<qint64>(dtF * 1000.0), &x1, &y1))
                {
                    const double dR = std::hypot(ax - _rkPrevFixX, ay - _rkPrevFixY);
                    const double dO = std::hypot(x1 - x0, y1 - y0);
                    if (dR > 0.60 && dO > 0.30)
                    {
                        const double sRatio = dR / dO;
                        // 上限放到 4.0：现场 odom 只有真值 1/3，比值约 2.5~3.0
                        if (sRatio > 0.40 && sRatio < 4.00)
                        {
                            _odomScale = 0.98 * _odomScale + 0.02 * sRatio;
                            if (_odomScale < 0.40) _odomScale = 0.40;
                            if (_odomScale > 4.00) _odomScale = 4.00;
                        }
                    }
                }
            }
        }

        _rkPrevFixMs = fixMs;
        _rkPrevFixX = ax;
        _rkPrevFixY = ay;
        return;
    }

    if (_rkPrevFixMs > 0 && fixMs > _rkPrevFixMs)
    {
        const double dtFix = static_cast<double>(fixMs - _rkPrevFixMs) / 1000.0;
        // 上限 1.2s：超过就是断流（实测最大间隔 1558ms），这一帧带回来的是
        // 整段累积位移，拿它去对齐 τ 只会得到一个大残差，估不出真值。
        if (dtFix >= 0.05 && dtFix <= 1.2)
        {
            const double dxR = ax - _rkPrevFixX;
            const double dyR = ay - _rkPrevFixY;
            const double dR  = std::sqrt(dxR * dxR + dyR * dyR);

            // 位移太小：格点量化（0.61×0.42m）的噪声压过信号，不估
            if (dR >= 0.20)
            {
                // 先算 τ=0 的基线残差，作为"要不要采信"的比较基准
                double res0 = 1e18;
                {
                    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
                    if (_nav->odomAt(fixMs, &x0, &y0)
                        && _nav->odomAt(fixMs - static_cast<qint64>(dtFix * 1000.0), &x1, &y1))
                    {
                        const double rx = (x1 - x0) - dxR;
                        const double ry = (y1 - y0) - dyR;
                        res0 = rx * rx + ry * ry;

                        // 顺带估里程计尺度：同一帧间隔内，差分走了 dR，里程计走了 dO。
                        // 只有两段都够长（>0.25m，压过差分格点量化）才采信，慢平滑。
                        const double dO = std::sqrt((x1 - x0) * (x1 - x0)
                                                    + (y1 - y0) * (y1 - y0));
                        // 【2026-11-29 门槛与上限收紧】
                        // dR > 0.25 太松：差分位置是 0.61×0.42m 格点量化的，
                        // 0.25m 的位移基本是量化噪声，比值 sRatio 会随格子跳来跳去，
                        // 学到的是噪声而不是真实打滑。要求至少跨一格（0.60m）。
                        // 上限 3.0 → 2.0：打滑 85% 时真实比值也就 ~6.7 但那一档
                        // 已被 sRatio<2.0 挡掉；留在 2.0 是因为延迟补偿一次要推
                        // v·τ ≈ 2m 的位移，尺度再大就会把位姿推过头、横向反而变差。
                        if (dR > 0.60 && dO > 0.30)
                        {
                            const double sRatio = dR / dO;
                            if (sRatio > 0.40 && sRatio < 4.00)
                            {
                                _odomScale = 0.98 * _odomScale + 0.02 * sRatio;
                                if (_odomScale < 0.40) _odomScale = 0.40;
                                if (_odomScale > 4.00) _odomScale = 4.00;
                            }
                        }
                    }
                }

                double bestTau = _rtkDelaySec;
                double bestRes = 1e18;
                for (int k = 0; k <= 30; ++k)
                {
                    const double tau = 0.1 * k;
                    double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
                    if (!_nav->odomAt(fixMs - static_cast<qint64>(tau * 1000.0), &x0, &y0))
                        continue;
                    if (!_nav->odomAt(fixMs - static_cast<qint64>((tau + dtFix) * 1000.0),
                                      &x1, &y1))
                        continue;
                    const double rx = (x1 - x0) - dxR;
                    const double ry = (y1 - y0) - dyR;
                    const double r2 = rx * rx + ry * ry;
                    if (r2 < bestRes)
                    {
                        bestRes = r2;
                        bestTau = tau;
                    }
                }

                // 采信条件（三条都要满足）：
                // 1) 相对改善：最优残差必须明显优于 τ=0（<60%）；
                // 2) 绝对残差：最优残差必须 <0.15m，才算"真的对齐上了"；
                // 3) 【τ 合理区间】12-04 差分升到 10Hz 之后，链路延迟就是
                //    一帧的传输量级（0.1~0.3s），窗口改成 0.10~0.80s。
                //    原来按 1Hz 链路写的 0.5~2.2s 在这条链路上永远不会采信。
                const bool accept = (bestRes < res0 * 0.6)
                                    && (std::sqrt(bestRes) < 0.15)
                                    && (bestTau >= 0.10) && (bestTau <= 0.80);
                if (accept)
                {
                    // 指数平滑（0.85/0.15）：单帧估计算受格点锯齿影响很大，
                    // 下标取太激进会让 τ 逐帧跳，补偿量跟着抖，位姿反而更晃。
                    _rtkDelaySec = 0.85 * _rtkDelaySec + 0.15 * bestTau;
                    _rtkDelayLastAcceptMs = nowMs();
                }
                // 无论采信与否，都不允许跌破链路常数下限（见函数尾部说明）
                if (_rtkDelaySec < 0.15)
                    _rtkDelaySec = 0.15;

                const qint64 now = nowMs();
                if (bestRes < 1e17 && (_rtkDelayLogMs == 0 || (now - _rtkDelayLogMs) >= 10000))
                {
                    _rtkDelayLogMs = now;
                    qInfo().noquote()
                        << QStringLiteral("[Rtk] 延时估计 τ=%1s（最优残差 %2m / τ=0 残差 %3m，"
                                          "本帧差分位移 %4m，帧间隔 %5s）")
                               .arg(_rtkDelaySec, 0, 'f', 2)
                               .arg(std::sqrt(bestRes), 0, 'f', 3)
                               .arg(res0 < 1e17 ? std::sqrt(res0) : -1.0, 0, 'f', 3)
                               .arg(dR, 0, 'f', 2)
                               .arg(dtFix, 0, 'f', 3);
                }
            }
        }
    }

    _rkPrevFixMs = fixMs;
    _rkPrevFixX = ax;
    _rkPrevFixY = ay;

    // 【τ 不许归零】12-04 差分升到 10Hz（约 100ms 一帧、内容真的在变）之后，
    // 这条链路只剩"一帧传输"的固定滞后，所以下限从 0.80s 收到 0.15s。
    // 0.80s 是 1Hz 时代的链路常数：那时它会按 v·τ 把位姿往前推 1.1m（1.4m/s），
    // 于是"差分剩 0.39m、真值还有 1.20m"——18:51 冲出终点 2m 的一半在这儿。
    // 但也不能给 0：断流/补帧时外推量归零，位姿会瞬间落后。
    const double kDelayFloorSec = 0.15;
    const qint64 nowTail = nowMs();
    if (_rtkDelayLastAcceptMs == 0 || (nowTail - _rtkDelayLastAcceptMs) > 20000)
    {
        if (_rtkDelaySec > kDelayFloorSec)
            _rtkDelaySec = qMax(kDelayFloorSec, _rtkDelaySec * 0.98);
        else
            _rtkDelaySec = kDelayFloorSec;
    }
}

// ============================================================
// 差分异常守门（20Hz 控制节拍调用）
//
// 两条判据，命中就停车（NavBridge 收到 _rtkHold 后只发零速、不推进导航）：
//   1) 断流：超过 GuardStaleMs 没有新差分帧 → 位姿只能靠里程计外推，
//      现场实测断流 1.5~3.0s 出现过 8 次，这期间走多远就错多远；
//   2) 坐标跳动：差分单帧跳超过"物理允许步长"（见 syncRtkFollow）。
// 恢复：差分帧新鲜且数值连续 N 拍不再变（落在同一格）→ 若位姿还落后于差分，
// 先在原地一次性钉到差分（此时狗是停的，不会把修正量走成实位移），再继续任务。
// ============================================================
void MainController::updateRtkGuard()
{
    if (!_cfg.rtkGuardStop || !_cfg.rtkEnabled || !_cfg.posePosSourceDr || !_rtk)
        return;
    if (!_cfg.rtkPosFollow)
        return;

    double ax = 0.0;
    double ay = 0.0;
    qint64 fixMs = 0;
    const qint64 now = nowMs();
    if (!_rtk->lastFix(&ax, &ay, &fixMs))
        return;

    // 断流：差分长时间没上报
    // 对准/原地旋转阶段单独放宽：这时狗几乎不前进，位置误差不累积，
    // 停车的收益很小、代价却是把一次对准切成几段——现场表现就是
    // "原地转一下 → 断流 2s 停车 → 恢复后重新对准 → 再断 → 再停"。
    const bool aligning = (_navigator && _navigator->isAligning());
    const qint64 staleLimit = aligning
        ? static_cast<qint64>(_cfg.rtkGuardStaleMs) * 3
        : static_cast<qint64>(_cfg.rtkGuardStaleMs);
    const bool stale = (now - fixMs) > staleLimit;
    if (stale)
    {
        _rkGuardGoodN = 0;
        if (!_rtkHold && _navigator && _navigator->isActive())
        {
            _rtkHold = true;
            _rtkHoldWhy = QStringLiteral("差分断流 %1ms").arg(now - fixMs);
            qWarning().noquote()
                << QStringLiteral("[Rtk] 差分断流 %1ms（阈值 %2ms）→ 先停车等数据，"
                                  "恢复后自动继续当前任务")
                       .arg(now - fixMs).arg(staleLimit);
            _rkHoldLogMs = now;
        }
        return;
    }

    if (!_rtkHold)
        return;

    // 【2026-12-17】放行必须等"定位解回到固定"。原来只看"差分值连续 N 拍不变"，
    // 而单点解停在错点上一样满足这条（这就是参考建在单点上的同款骗局）：
    // 刚停两秒就带着 1~4m 的位置误差继续跑，等于白停。掉固定也走这条通道，
    // 所以这条判据同时管住"断流恢复"和"掉固定恢复"。
    if (!rtkPosFixed(nullptr))
    {
        _rkGuardGoodN = 0;
        return;
    }

    // 恢复判据：差分值连续 N 拍不变（稳定落在同一格）且帧新鲜
    const bool valueStable = std::fabs(ax - _rkGuardLastX) < 1e-6
                             && std::fabs(ay - _rkGuardLastY) < 1e-6;
    if (!valueStable)
    {
        _rkGuardGoodN = 0;
        return;
    }
    if (++_rkGuardGoodN < _cfg.rtkGuardRecoverFrames)
        return;

    // 位姿还落后于差分（跳格那次没钉）：趁机在原地一次性落地
    // 【2026-12-17】这一下是"整体平移位姿"，必须用固定解：单点解稳定地停在
    // 错点上同样满足上面"连续 N 拍不变"，钉进去就是 1~4m 的错误平移。
    const bool lagging = !_rkFollowValid
                         || std::fabs(ax - _rkFollowX) > 1e-6
                         || std::fabs(ay - _rkFollowY) > 1e-6;

    double mx = 0.0;
    double my = 0.0;
    _map.toMap(_st.x, _st.y, _st.yaw, &mx, &my, nullptr);
    const double gapM = std::hypot(ax - mx, ay - my);
    const bool bigGap = (_cfg.rtkReanchorSnapM > 0.0
                         && gapM > _cfg.rtkReanchorSnapM);

    // ============================================================
    // 【放行前先确认"狗真停稳"】偏差米级时不能边走边慢修：0.35m/帧 追 6m
    // 要 20 帧，这期间导航拿着错位姿算方位角，狗直接跑偏。
    // 状态包只有 1Hz，"停稳"最多晚 1s 到 —— 那就先别放行，继续停车等一拍。
    // 防卡死：最多等 3s（状态包本身异常时不至于一直不放行）。
    // ============================================================
    if (bigGap && !dogStoppedForRtk())
    {
        const qint64 tWait = nowMs();
        if (_rkReleaseWaitMs == 0)
            _rkReleaseWaitMs = tWait;
        if ((tWait - _rkReleaseWaitMs) < 3000)
        {
            if (tWait - _rkHoldLogMs >= 2000)
            {
                _rkHoldLogMs = tWait;
                qWarning().noquote()
                    << QStringLiteral("[Rtk] 恢复对账：位姿与差分差 %1m，等狗体速度确认停稳"
                                      "（vx %2m/s，已等 %3ms）后再钉位姿")
                           .arg(gapM, 0, 'f', 2)
                           .arg(_st.vx, 0, 'f', 2)
                           .arg(tWait - _rkReleaseWaitMs);
            }
            return;              // 保持停车
        }
        qWarning().noquote()
            << QStringLiteral("[Rtk] 恢复对账：等停稳超时 3s（vx %1m/s），位姿差 %2m，"
                              "按逐帧跟随收")
                   .arg(_st.vx, 0, 'f', 2).arg(gapM, 0, 'f', 2);
    }
    _rkReleaseWaitMs = 0;

    if (bigGap && dogStoppedForRtk() && pinPoseToRtk(ax, ay))
    {
        qWarning().noquote()
            << QStringLiteral("[Anchor] 恢复对账：位姿与差分差 %1m（>%2m，狗停稳）"
                              "→ 直接钉回差分(%3, %4)，不再逐帧慢拖")
                   .arg(gapM, 0, 'f', 2).arg(_cfg.rtkReanchorSnapM, 0, 'f', 2)
                   .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2);
    }
    else if (lagging)
    {
        applyRtkFollowTo(ax, ay);
    }

    _rtkHold = false;
    _rkGuardGoodN = 0;
    qWarning().noquote()
        << QStringLiteral("[Rtk] 差分已恢复/解已回到固定（连续 %1 帧稳定，差分(%2, %3)）"
                          "→ 继续执行当前任务")
               .arg(_cfg.rtkGuardRecoverFrames)
               .arg(ax, 0, 'f', 2).arg(ay, 0, 'f', 2);
    _rkHoldLogMs = now;
}

void MainController::beginLineTrace()
{
    const DogOdom &odom = _dog->odom();
    _traceActive   = true;
    _traceStartX   = odom.position[0];
    _traceStartY   = odom.position[1];
    _traceLastX    = _traceStartX;
    _traceLastY    = _traceStartY;
    _tracePath     = 0.0;
    _traceAccX     = 0.0;
    _traceAccY     = 0.0;
    _traceLastMs   = 0;
    _traceLastChangeMs = 0;
    _traceJumpN    = 0;
    _traceJumpM    = 0.0;
    _tracePkts     = 0;
    _traceStartMs  = nowMs();
    _tracePrintMs  = 0;
    _traceLastPrintDisp = 0.0;

    // 只在这一小段时间用 warn 打，保证 LogConsole=warn 的现场也能直接看见
    qWarning().noquote()
        << QStringLiteral("[Line] 行程监控开始：里程计起点已记忆。现在向东直线走，"
                          "每秒报一次里程计读数；停稳后发 mapline 1 <你实测的米数> 0");
}

void MainController::traceTick(const DogOdom &odom)
{
    // 单帧步长按"自上次位置变化以来的间隔 × 实测速度"判定，而不是包间隔：
    // 狗端 odom.position 是**成块刷新**的（2026-11-16 实测：同一值重复若干包，
    // 真正变化那一帧一步 0.12~0.45m，约 1s 一次），包间隔却只有 8~11ms。
    // 按包间隔算 allow≈0.11m，于是把真实位移判成跳变整帧丢掉：
    // 行程显示 0.43m，而差分位移 1.22m、原始 odom 1.14m，被丢的正是真走的 0.71m。
    // 判据改成"物理上不可能才丢"：静止挪一步、或走动中一跳超出 maxGap×速度。
    const double sdx = odom.position[0] - _traceLastX;
    const double sdy = odom.position[1] - _traceLastY;
    const double step = std::sqrt(sdx * sdx + sdy * sdy);

    const qint64 tNow = nowMs();
    const double dtPkt = (_traceLastMs > 0)
                       ? static_cast<double>(tNow - _traceLastMs) / 1000.0 : 0.0;
    _traceLastMs = tNow;

    const bool changed = (sdx != 0.0 || sdy != 0.0);
    const qint64 sinceChangeMs = (changed && _traceLastChangeMs > 0)
                               ? (tNow - _traceLastChangeMs) : 0;
    if (changed)
        _traceLastChangeMs = tNow;
    double dtEf = static_cast<double>(sinceChangeMs) / 1000.0;
    if (dtEf < dtPkt)
        dtEf = dtPkt;
    if (dtEf > 2.0)
        dtEf = 2.0;

    const double vBody = std::sqrt(static_cast<double>(odom.vBody[0]) * odom.vBody[0]
                                   + static_cast<double>(odom.vBody[1]) * odom.vBody[1]);
    double allow = 3.0 * vBody * (dtEf > 0.0 ? dtEf : 0.05) + 0.10;
    if (allow < 0.10)
        allow = 0.10;

    if (step > allow)
    {
        // 物理上不可能的单帧步长：整帧丢弃，只计数（真位移已由 dtEf 放过）
        ++_traceJumpN;
        _traceJumpM += step;
    }
    else
    {
        _tracePath += step;
        _traceAccX += sdx;
        _traceAccY += sdy;
    }
    _traceLastX = odom.position[0];
    _traceLastY = odom.position[1];
    ++_tracePkts;

    const double disp = std::sqrt(_traceAccX * _traceAccX + _traceAccY * _traceAccY);
    const double dx = _traceAccX;
    const double dy = _traceAccY;

    // 打印节奏：走动中每秒一条；几乎没动（本秒增量 <0.03m）时每 5s 一条心跳。
    // 现场原地等了 118s，每秒一条把控制台刷了 100 多条，全是误报。
    const qint64 t = tNow;
    const qint64 printGapMs =
        (_tracePrintMs != 0 && (disp - _traceLastPrintDisp) < 0.03) ? 5000 : 1000;
    if (_tracePrintMs != 0 && (t - _tracePrintMs) < printGapMs)
        return;
    _tracePrintMs = t;
    _traceLastPrintDisp = disp;

    // 方位角按地图约定换算：0=东、顺时针为正。
    // 只有在真走出一段后才有意义：6~14cm 的位移全是里程计"成块刷新"的抖动，
    // 硬算会得出 -17.7° 这种完全错误的方位（现场那条就是这么来的）。
    double headingDeg = 0.0;
    const bool headingValid = (disp >= 0.50);
    if (headingValid)
    {
        const double a = DogProtocol::radStd(std::atan2(dy, dx) + _map.refYaw());
        headingDeg = std::atan2(std::sin(a), std::cos(a)) * (180.0 / 3.14159265358979323846);
    }

    // 直线度 = 位移/路径：1.00 表示完全直线，越小越弯。
    // （反比写法会出现 101%/102%，看着像 bug；路径因包空洞少算时也会虚高，故上钳到 100%）
    double straight = 1.0;
    if (_tracePath > 1e-3 && disp > 1e-3)
        straight = disp / _tracePath;
    if (straight > 1.0)
        straight = 1.0;
    const double mapDisp  = disp * _map.scale();

    const QString straightText = (disp >= 0.30)
        ? QString::number(straight * 100.0, 'f', 0)
        : QStringLiteral("--");
    const QString headingText  = headingValid
        ? QString::number(headingDeg, 'f', 1)
        : QStringLiteral("--");

    double mapX = 0.0, mapY = 0.0, mapYaw = 0.0;
    // 与位姿流同源：优先用过滤后的 _st（DrPose 已剔除跳变、与导航/上报一致）。
    // 原来这里拿原始 odom 换地图坐标，k 的逐秒行与"收尾"那行口径不同，
    // 现场按每秒行判 k 会得出另一个数，白折腾。
    if (_st.valid)
        _map.toMap(_st.x, _st.y, _st.yaw, &mapX, &mapY, &mapYaw);
    else
        _map.toMap(odom.position[0], odom.position[1], _yaw->yaw(), &mapX, &mapY, &mapYaw);

    QString line = QStringLiteral("[Line] 里程计行程 %1m · 路径 %2m · 直线度 %3% · 方位 %4° "
                                  "· 地图位移 %5m（k=%6）· 地图(%7, %8) · 用时 %9s")
                       .arg(disp, 0, 'f', 2)
                       .arg(_tracePath, 0, 'f', 2)
                       .arg(straightText)
                       .arg(headingText)
                       .arg(mapDisp, 0, 'f', 2)
                       .arg(_map.scale(), 0, 'f', 3)
                       .arg(mapX, 0, 'f', 2)
                       .arg(mapY, 0, 'f', 2)
                       .arg((t - _traceStartMs) / 1000.0, 0, 'f', 1);
    // 判直线度必须有最小行程门槛：路径是逐帧 |step| 之和，噪声不互相抵消，
    // 只走 6cm 也能算出 46%。行程不到 0.30m 一律不判，只提示"继续走"。
    if (disp >= 0.30 && straight < 0.90)
        line += QStringLiteral("  ← 走得不直（位移/路径 %1%），按这个落点标定会把朝向算歪，建议重走")
                    .arg(straight * 100.0, 0, 'f', 0);
    else if (disp < 0.30)
        line += QStringLiteral("  · 行程不足 0.30m，暂不判直线度（还没起步或刚起步，继续走）");
    if (_traceJumpN > 0)
        line += QStringLiteral(" · 期间剔除里程计跳变 %1 帧（共 %2m）")
                    .arg(_traceJumpN)
                    .arg(_traceJumpM, 0, 'f', 2);

    qWarning().noquote() << line;
}

bool MainController::lineTraceDisplacement(double *vLocalX, double *vLocalY) const
{
    if (!_traceActive)
        return false;
    const double disp = std::sqrt(_traceAccX * _traceAccX + _traceAccY * _traceAccY);
    if (disp < 0.20)
        return false;                      // 走得太少，不能用来定尺度
    if (vLocalX) *vLocalX = _traceAccX;
    if (vLocalY) *vLocalY = _traceAccY;
    return true;
}

void MainController::endLineTrace(double targetMapX, double targetMapY)
{
    if (!_traceActive)
        return;
    _traceActive = false;

    // 用"跳变免疫的累计位移"，不再用 (终点-起点)：狗端 odom 中途跳 0.6~3m 时，
    // 后者会把 k 顶到 1.4x 并让标定直接失败。
    const double dx = _traceAccX;
    const double dy = _traceAccY;
    const double odomDist = std::sqrt(dx * dx + dy * dy);

    // 你报的终点相对地图原点的距离，就是"我以为走了多少米"
    const double tx = targetMapX - _map.params().originX;
    const double ty = targetMapY - _map.params().originY;
    const double toldDist = std::sqrt(tx * tx + ty * ty);

    // 直线度同样是 位移/路径（1.00=直，越小越弯），与逐秒行保持同一口径
    double straight = 1.0;
    if (_tracePath > 1e-3 && odomDist > 1e-3)
        straight = odomDist / _tracePath;
    if (straight > 1.0)
        straight = 1.0;

    QString msg = QStringLiteral("[Line] 收尾: 里程计读数 %1m · 累计路径 %2m · 直线度 %3% "
                                 "· 你报的终点距 %4m")
                      .arg(odomDist, 0, 'f', 2)
                      .arg(_tracePath, 0, 'f', 2)
                      .arg(straight * 100.0, 0, 'f', 0)
                      .arg(toldDist, 0, 'f', 2);
    if (odomDist > 0.2 && toldDist > 0.2)
    {
        const double k = toldDist / odomDist;
        msg += QStringLiteral(" · 尺度 k=%1（里程计%2 %3%）")
                   .arg(k, 0, 'f', 3)
                   .arg(k < 1.0 ? QStringLiteral("偏大") : QStringLiteral("偏小"))
                   .arg(std::fabs(1.0 - k) * 100.0, 0, 'f', 1);
    }
    else
    {
        // 行程和报数都不到 0.2m：分母太小，算出来的 k 没有意义，直接判"本次不算"，
        // 避免现场把 0.06m 的抖动当成一次标定。
        msg += QStringLiteral(" · 行程不足 0.20m，本次不计算 k（请走足 1~2m 再发 mapline）");
    }
    if (_traceJumpN > 0)
        msg += QStringLiteral(" · 已剔除里程计跳变 %1 帧（共 %2m，未计入读数）")
                   .arg(_traceJumpN).arg(_traceJumpM, 0, 'f', 2);
    qWarning().noquote() << msg;
}

void MainController::applyMapCalibToFusion()
{
    // 差分已关闭（Rtk/Enabled=false）：整套融合/标定都不参与位姿，地图系的
    // 原点与朝向由 mapreset/mapline 直接负责，这里什么都不做，避免日志与
    // rtkcalib 文件里留下无效的"标定取自地图"。
    if (!_cfg.rtkEnabled)
        return;

    // 地图系是"参考姿态定 0°、以 refYaw 为起始角"建起来的，所以把里程计局部系
    // 转到地图系的转角恒等于 refYaw；尺度就是 mapcalib 估出的 Scale。
    // 这两个量一旦确定，k/α 就不必再从停点里解——现场的 4 点共线、差分跳格
    // 都不会再让标定卡住。
    if (!_map.isActive())
    {
        qWarning().noquote() << "[Rtk] 地图坐标未启用，跳过标定回填（融合继续用旧值）";
        return;
    }
    _fusion.setCalibFromMap(_map.scale(), _map.refYaw());
}


void MainController::compensateOdomJump(const DogOdom &odom)
{
    // 原始模式：位置跳变原样进地图，不做参考平移（现场要看到狗体的真实数据）
    if (_cfg.poseRawOdom)
    {
        _lastOdomValid = false;
        return;
    }
    if (!odom.valid)
    {
        _lastOdomValid = false;
        return;
    }

    const qint64 now = nowMs();
    if (!_lastOdomValid)
    {
        _lastOdomValid = true;
        _lastOdomX = odom.position[0];
        _lastOdomY = odom.position[1];
        _lastOdomMs = now;
        return;
    }

    const double dx = odom.position[0] - _lastOdomX;
    const double dy = odom.position[1] - _lastOdomY;
    const double dt = static_cast<double>(now - _lastOdomMs) / 1000.0;

    _lastOdomX = odom.position[0];
    _lastOdomY = odom.position[1];
    _lastOdomMs = now;

    // 采样间隔异常（断线重连/暂停）时不判定，避免误补偿
    if (dt <= 0.0 || dt > 2.0)
        return;

    const double dist = std::sqrt(dx * dx + dy * dy);
    const double vBody = std::sqrt(static_cast<double>(odom.vBody[0]) * odom.vBody[0]
                                   + static_cast<double>(odom.vBody[1]) * odom.vBody[1]);
    const double plausible = 1.8 * vBody * dt + 0.5;
    if (dist <= plausible)
        return;

    if (!_map.isActive() || !_map.params().jumpCompensate)
        return;

    _map.shiftReference(dx, dy);
    qWarning().noquote()
        << QStringLiteral("[Map] 里程计跳变 %1m (dt=%2ms, vBody=%3m/s)，已平移地图参考保持连续: %4")
               .arg(dist, 0, 'f', 2)
               .arg(static_cast<int>(dt * 1000.0))
               .arg(vBody, 0, 'f', 2)
               .arg(_map.describe());
}

