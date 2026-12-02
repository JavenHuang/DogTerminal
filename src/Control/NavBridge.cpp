// ============================================================
// 机器狗驱动节拍与运行模式 —— 实现
//
// 三个入口的分工：
//   acquireTick()  只关心"控制权拿到了没有"，成功后切移动模式并停表；
//   tick()         20Hz 节拍，先保直控、再判断位姿是否过期、最后才推进导航；
//   stepFromCache() 单拍推进，状态包路径与节拍路径共用，保证算法只有一套。
// 顺序不能调换：先判过期再推进，才能避免用几秒前的位姿继续驱动狗。
// ============================================================
#include "Control/NavBridge.h"

#include <cmath>
#include <QDateTime>
#include <QDebug>
#include <QTimer>

#include "Common/DogText.h"
#include "Config/TerminalConfig.h"
#include "Control/MotionState.h"
#include "Control/Navigator.h"
#include "Convert/RtkFusion.h"
#include "Convert/RtkPoseTracker.h"
#include "DogLink/DogClientBase.h"
#include "DogLink/ZsibotDefs.h"
#include "Report/ReportService.h"

NavBridge::NavBridge(const TerminalConfig &cfg, Navigator &navigator, RtkPoseTracker &rtk,
                     DogClientBase *&dog, MotionState &st, ReportService &report,
                     QTimer *acquireTimer, QTimer *velocityTimer,
                     bool &running, bool &controlAcquired, bool &velCtrlActive,
                     bool &rtkHold)
    : _cfg(cfg), _navigator(navigator), _rtk(rtk), _dog(dog), _st(st), _report(report),
      _acquireTimer(acquireTimer), _velocityTimer(velocityTimer),
      _running(running), _controlAcquired(controlAcquired), _velCtrlActive(velCtrlActive),
      _rtkHold(rtkHold)
{
}

void NavBridge::acquireTick()
{
    if (!_dog->isConnected() || _controlAcquired)
    {
        _acquireTimer->stop();
        return;
    }

    // 控制权获取成功判定：狗反馈 functionMode == sdk
    if (_dog->feedback().valid && _dog->feedback().functionMode == Zsibot::FM_SDK)
    {
        _controlAcquired = true;
        _acquireTimer->stop();
        _dog->sendCmd(Zsibot::CMD_MOVE_MODE);  // 进入移动模式
        // 切速度档位：遥控器有三档，而 SDK 角色默认停在慢速档，摇杆满量程
        // 实测只有 ~1.2m/s，服务端下发 2.0 也追不上去。拿到控制权后立刻切一次，
        // 服务端后续仍可用 ParamCmd(速度档位) 动态改档。
        {
            const quint32 lvCode = (_cfg.dogSpeedLevel == 0) ? Zsibot::CMD_SLOW_SPEED
                                 : (_cfg.dogSpeedLevel == 1) ? Zsibot::CMD_NORMAL_SPEED
                                                             : Zsibot::CMD_FAST_SPEED;
            _dog->sendCmd(lvCode);
            qInfo().noquote() << QStringLiteral("[Main] 已切换速度档位：%1")
                .arg(_cfg.dogSpeedLevel == 0 ? QStringLiteral("慢速")
                     : _cfg.dogSpeedLevel == 1 ? QStringLiteral("中速")
                                               : QStringLiteral("快速"));
        }
        qInfo() << "[Main] 已取得SDK控制权，进入移动模式";
        _report.update();
        return;
    }

    if (_acquireAttempts >= _cfg.acquireRetryCount)
    {
        if (!_acquireRetryDone)
        {
            _acquireRetryDone = true;
            // 重试耗尽就把定时器停掉：否则它每拍空转，recoverTick 看到 isActive()
            // 就永远不会再补申请，现场表现是"控权拿不到、任务还挂在那里不动"。
            _acquireTimer->stop();
            qWarning() << "[Main] SDK控制权未确认，已按配置停止重复申请"
                       << "(AcquireRetryCount=" << _cfg.acquireRetryCount << ")，继续等待狗端反馈";
            // 没有控权就动不了：把在跑的任务明确收尾，别让它挂在"执行中"耗超时
            if (_navigator.isActive())
            {
                qWarning() << "[Main] 未取得控制权，取消在跑任务" << _navigator.taskId();
                _navigator.cancel();
            }
        }
        else
        {
            _acquireTimer->stop();
        }
        return;
    }

    ++_acquireAttempts;
    _dog->sendCmd(Zsibot::CMD_SDK_CONTROL_RIGHT);
}

void NavBridge::beginAcquire()
{
    // 服务端可能在终端尚未连上狗时下发申请（如开机自动申请关闭的场景），
    // 此时直接下发无效，明确提示并放弃，避免重试定时器空转
    if (!_dog->isConnected())
    {
        qWarning() << "[Main] 申请SDK控制权被忽略：机器狗尚未连接";
        return;
    }

    qInfo() << "[Main] 申请SDK控制权（重试次数="
            << _cfg.acquireRetryCount << "，0=仅本次）...";
    _acquireAttempts = 0;
    _acquireRetryDone = false;
    _dog->sendCmd(Zsibot::CMD_SDK_CONTROL_RIGHT);
    _acquireTimer->start();
}

void NavBridge::remote(double forwardJoy, double turnJoy)
{
    if (_velCtrlActive)
    {
        qWarning() << "[Nav] 速度直控模式激活中，导航输出被忽略";
        return;
    }

    // ============================================================
    // 【稳态发包】这里只缓存，不发包
    //
    // 旧实现（P0）在本函数里按 Nav/CtrlTickMs 做"最小间隔节流"，但本函数的
    // 调用节奏由状态包决定（现场实测 110~262Hz，且到达时刻不规律），节流器
    // 只能在"包到达那一刻"决定发不发，于是实测发包只有 16.2pps（62ms 间隔），
    // 达不到设计的 20Hz/50ms。狗端遥控看门狗一旦按 50ms 判超时，表现为
    // "指令断续 → 走走停停"，日志里就是"turnJoy 有输出但位置不动"。
    //
    // 现改为：本函数只写最新值，发包交给控制节拍定时器（Nav/CtrlTickMs，
    // 默认 50ms，MainControllerSetup 里的 _ctrlTimer）在 flushNavRemote() 中
    // 统一发出。收益：
    //   ① 发包间隔恒定 20Hz，与状态包到达率无关，不受狗端推流抖动影响；
    //   ② 永远发最新值——积压的旧指令不会排队发出，天然做到"发最快最新的"；
    //   ③ Navigator 仍按每一帧位姿计算，闭环精度不变，最大滞后一拍（50ms）。
    // ============================================================
    _pendFwd = forwardJoy;
    _pendTurn = turnJoy;
    _pendRtkHold = _rtkHold;
    _pendMs = QDateTime::currentMSecsSinceEpoch();
    _pendValid = true;

    // 1Hz 打印导航闭环输出，便于确认 Navigator 是否真的在算
    const qint64 nowMs = QDateTime::currentMSecsSinceEpoch();
    if (nowMs - _lastNavOutMs >= 1000)
    {
        _lastNavOutMs = nowMs;
        qInfo() << "[Nav] 输出 forwardJoy=" << forwardJoy << "turnJoy=" << turnJoy;
    }
}

// 控制节拍（Nav/CtrlTickMs，默认 50ms）里的唯一发包出口。
// 状态包路径也会不断刷新缓存，但只有本函数会真正下发，所以发包节奏由定时器
// 决定，不被狗端推流节奏带偏。
void NavBridge::flushNavRemote()
{
    if (!_pendValid)
        return;
    // 不能在这里判 isConnected()："收不到状态包"和"发不出遥控"是两件独立的事
    // ——遥控走 8081、状态走 8080，是两条方向的 UDP 流，且
    // UdpDogClient::sendRemote 是纯盲发（没有任何连接检查）。
    // isConnected() 按 Dog/TimeoutMs（默认 5s）收不到状态包就变假，若拿它当门控，
    // 停推的第 5 秒起就会静默掐断遥控，5~60s 这段窗口变成"既不发也不走"，
    // 现场表现正是"任务在跑但狗不动"。停发条件与 tick 里的导航分支保持同一套：
    // linkLost（差分也断 或 停推超过 Nav/DogSilenceLostMs）。
    if (!_controlAcquired)
        return;
    if (linkLost(nowMs()))
        return;

    // ============================================================
    // 【档位动态管理 2026-12-01】
    // 原地对准/旋转阶段（Phase_Align / Phase_Rotate）强制切慢速档：
    //   快档满杆 3.2m/s 时 turnJoy=0.5 就已经是大角速度，现场转身太快 →
    //   打滑 / 过冲 / 来回摆头。慢速档下同样 turnJoy 对应的物理角速度慢 2~3 倍，
    //   对准更稳。对准完成进入 Phase_Move / Phase_Settle 后立刻切回配置档位
    //   （直行速度不受影响）。
    // 档位自愈也认这个动态档位（不再硬拉 _cfg.dogSpeedLevel），每 5s 确认一次
    // 狗端确实在期望档位，避免"慢速档被配置自愈拉回去"的冲突。
    // 【单位】SDK 枚举 1=慢/2=正常/3=快速，终端 0/1/2，比较要 +1。
    // ============================================================
    {
        const qint64 gnow = nowMs();
        const auto &fb = _dog->feedback();
        const bool navActive = _navigator.isActive();
        const bool aligning = navActive && _navigator.isAligning();
        // 对准/旋转阶段 → 强制慢速档 (0)；其他阶段 → 配置档位
        const int desiredLv = aligning ? 0 : _cfg.dogSpeedLevel;

        // 边沿检测：期望档位变化时立刻切档（不等 5s 自愈周期）
        if (_desiredGearLv != desiredLv)
        {
            _desiredGearLv = desiredLv;
            const quint32 lvCode = (desiredLv == 0) ? Zsibot::CMD_SLOW_SPEED
                                 : (desiredLv == 1) ? Zsibot::CMD_NORMAL_SPEED
                                                     : Zsibot::CMD_FAST_SPEED;
            _dog->sendCmd(lvCode);
            const char *lvNames[] = {"慢速", "中速", "快速"};
            const char *reason = aligning ? "原地对准/旋转中（强制慢速）"
                                : navActive ? "直行/校核阶段"
                                            : "导航空闲（回到配置档位）";
            qInfo().noquote()
                << QStringLiteral("[Dog] 档位切换 → %1（%2，命令 0x%3）")
                       .arg(QString::fromUtf8(lvNames[desiredLv]))
                       .arg(QString::fromUtf8(reason))
                       .arg(lvCode, 0, 16);
            _gearFixMs = gnow;  // 重置自愈计时
        }

        // 档位自愈：每 5s 确认一次狗端档位确实在期望值，漂移就补发切档
        const int desiredSdkLv = desiredLv + 1;   // 0→1, 1→2, 2→3
        if (fb.valid && fb.speedLevel > 0 && fb.speedLevel != desiredSdkLv
            && (gnow - _gearFixMs) > 5000)
        {
            _gearFixMs = gnow;
            const quint32 lvCode = (desiredLv == 0) ? Zsibot::CMD_SLOW_SPEED
                                 : (desiredLv == 1) ? Zsibot::CMD_NORMAL_SPEED
                                                     : Zsibot::CMD_FAST_SPEED;
            _dog->sendCmd(lvCode);
            qWarning().noquote()
                << QStringLiteral("[Dog] 档位不一致（狗端=%1 期望=%2）→ 补发切档命令")
                       .arg(fb.speedLevel).arg(desiredSdkLv);
        }
    }

    // 缓存过期保护：超过 3 个控制节拍没有新输出，说明导航这一拍没推进
    // （位姿未就绪 / 算法被跳过）。此时如果继续发旧值，狗会拿一条陈旧指令
    // 一直走。明确改发一次零速并作废缓存，等新输出再继续。
    const qint64 tickMs = (_cfg.navCtrlTickMs > 0) ? _cfg.navCtrlTickMs : 50;
    const qint64 age = QDateTime::currentMSecsSinceEpoch() - _pendMs;
    if (_pendMs > 0 && age > static_cast<qint64>(3) * tickMs)
    {
        _pendValid = false;
        _pendFwd = 0.0;
        _pendTurn = 0.0;
        qWarning() << "[Nav] 导航输出已停" << age << "ms，改发零速";
        _dog->sendZeroRemote();
        return;
    }

    // 差分异常（坐标跳动 / 长时间未上报）：先停车，等数据恢复再继续走。
    // 这里零速而不是"停了但姿势还在走"：现场实测差分会在相邻格点间来回跳
    // （同一段行走 x 反复落在 0.40/1.02/1.63/2.24/2.85），单帧还出现 2~3.2m 整段跳，
    // 断流 1.5~3.0s 出现过 8 次。此时导航算出来的转向量是拿错位姿算的，
    // 继续走等于把位姿误差走成实位移；停下不动最多原地多等 1~2s。
    if (_pendRtkHold)
    {
        _dog->sendZeroRemote();
        return;
    }

    // 【2026-11-29 状态包 stale 不再"降速硬跑"，改为停车等待】
    // 原实现把前进量乘 DegradedSpeedScale(0.4) 继续跑。两个问题：
    //   ① 与"服务端下发多少就走多少"直接对立（2m/s 会变成 0.8m/s）；
    //   ② 速度一变，剩下的路径距离也跟着变，到点判定同样失准。
    // 现场 3~5s 的状态空洞并不罕见（[Link] 10s 体检里的"空洞"计数就是它）。
    // 现在 stale 超过 CtrlStaleStopMs 就发零速并告警，等状态恢复后再由
    // Navigator 下一拍重新给量（_st.staleStopped 由 onDogStateData 复位）。
    const qint64 flushNow = nowMs();
    const qint64 silence = (_st.ms > 0) ? (flushNow - _st.ms) : 0;
    const bool degradedNow = (_st.ms > 0)
        && (_cfg.navCtrlStaleStopMs > 0)
        && (silence > static_cast<qint64>(_cfg.navCtrlStaleStopMs));

    if (degradedNow)
    {
        if (!_st.staleStopped)
        {
            _st.staleStopped = true;
            qWarning().noquote()
                << QStringLiteral("[Nav] 状态包已 %1ms 未更新（门限 %2ms）：停车等待恢复，"
                                  "不降速继续跑")
                       .arg(silence)
                       .arg(_cfg.navCtrlStaleStopMs);
        }
        _dog->sendZeroRemote();
        return;
    }

    _dog->sendRemote(static_cast<float>(_pendFwd), static_cast<float>(_pendTurn),
                     0.0f, 0.0f);
}

void NavBridge::stepFromCache()
{
    if (!_st.valid)
        return;
    // ============================================================
    // 2026-12-01 彻底切差分驱动：导航主链路不再用狗状态的航向/角速度/速度
    //
    // 现场日志反复证明：狗状态（_st.yaw / _st.yawRate / _st.vx）不可信——
    //   陀螺零偏 3°/s、狗自旋时 IMU gyro 被带飞、extBias 校准被差分延迟污染、
    //   SDK 档位没生效导致速度反馈全错。
    //
    // 差分（3.8Hz，1.2s 延迟）是唯一真值：
    //   - 位置：本来就用 fusedLocalPose（directPose 时是差分直通）
    //   - 航向：连续 2 帧差分位移 atan2 → map→local 变换
    //   - 角速度：连续 3 帧差分航向差 / dt（限幅 ±60°/s）
    //   - 速度：差分位移 / dt
    //
    // 狗自旋/漂移/任何狗状态异常 → 直接反映在差分航向变化率里 →
    // spinDampK 自然正确抵消（不再依赖 IMU gyro 的黑盒符号约定）
    // 差分派生失败时 fallback 到狗状态（但 PathLegMode 直行阶段不依赖）
    // ============================================================
    double nx = _st.x;
    double ny = _st.y;
    double nyaw = _st.yaw;       // fallback
    int src = RtkFusion::SrcNone;
    const bool directPose = (_cfg.rtkEnabled && (_cfg.rtkPosFollow || _cfg.rtkYawFollow));
    if (!directPose && _rtk.fusedLocalPose(&nx, &ny, &nyaw, &src))
        _rtk.setPoseSrc(src);
    else
        _rtk.setPoseSrc(directPose ? RtkFusion::SrcRtk : RtkFusion::SrcNone);

    // ---- 差分派生航向：覆盖 fusedLocalPose / directPose 的输出 ----
    double diffYaw = 0.0;
    if (_rtk.diffLocalYaw(&diffYaw))
    {
        nyaw = diffYaw;   // 差分真值！
    }

    // ---- 差分派生角速度：替代 _st.yawRate（IMU gyro）----
    double diffYawRate = 0.0;
    double yawRate = _st.yawRate;    // fallback
    if (_rtk.diffLocalYawRate(&diffYawRate))
    {
        yawRate = diffYawRate;        // 差分真值！
    }

    // ---- 差分派生速度：替代 _st.vx ----
    double diffSpeed = 0.0;
    double vx = _st.vx;              // fallback
    if (_rtk.diffLocalSpeed(&diffSpeed))
    {
        vx = diffSpeed;               // 差分真值！
    }

    // 5Hz 日志：差分派生值 vs 狗状态值（对比用）
    static qint64 _lastDiffLog = 0;
    const qint64 nowLog = nowMs();
    if ((nowLog - _lastDiffLog) > 200)
    {
        _lastDiffLog = nowLog;
        qInfo().noquote() << QStringLiteral(
            "[RtkDiff] yaw=%1°(diff) vs %2°(dog) | yawRate=%3°/s(diff) vs %4°/s(dog) | "
            "speed=%5m/s(diff) vs %6m/s(dog)")
            .arg(nyaw * 180.0 / M_PI, 0, 'f', 1)
            .arg(_st.yaw * 180.0 / M_PI, 0, 'f', 1)
            .arg(yawRate * 180.0 / M_PI, 0, 'f', 1)
            .arg(_st.yawRate * 180.0 / M_PI, 0, 'f', 1)
            .arg(vx, 0, 'f', 2)
            .arg(_st.vx, 0, 'f', 2);
    }

    const qint64 now = nowMs();
    pushOdomSample(now);
    const bool dogStale = (_st.ms > 0)
        && (_cfg.navCtrlStaleStopMs > 0)
        && ((now - _st.ms) > static_cast<qint64>(_cfg.navCtrlStaleStopMs));
    if (dogStale)
    {
        // 狗状态包停推，但差分还在——差分值已经在上面用了，这里只补 dogStale 标志
        // （fallbackVelocity 已经被差分派生替代，不再需要）
    }
    else
    {
        // ============================================================
        // 【yawRate 时效判定】
        // 状态包 1Hz、控制节拍 20Hz（Nav/CtrlTickMs=50ms），缓存里的同一个
        // yawRate 会被连续复用 20 拍。现场日志实证：-113.33°/s 连 4 条、
        // -9.50°/s 连 6 条，值一模一样 —— 那不是狗在匀速转，是一条旧数据被重复读。
        // 后果：所有拿它做判断的地方都在用过期量——
        //   · updateRotation 的 creep 分档(|yawRate|>20°/s 收油) 会误判；
        //   · RotateKick 起转判据(|yawRate|<25°/s) 会误判；
        //   · PpYawDamp 阻尼项会把一个陈旧角速度乘 0.8 打进 turnRate；
        //   · 航向跳变抑制拿它做预测会把航向拖走。
        // 超过 300ms 就当"没有有效角速度"：按 0 处理，比用旧值更安全
        // （0 的语义是"不确定"，不会主动把舵量往某个方向推）。
        // ============================================================
        if (_st.ms > 0 && (now - _st.ms) > 300)
            yawRate = 0.0;
        // 状态正常时同步采样基准，保证降级瞬间就有一份 400ms 前的历史
        _fbPrevMs = now;
        _fbPrevX = nx;
        _fbPrevY = ny;
        _fbPrevYaw = nyaw;
    }

    // 航向一阶低通。现场稳定航向一秒内还在 -31°→-68° 摆 37°，纯追踪按这个
    // 朝向算 α，转向量在正负之间翻（157 个样本里 84 次为负），轨迹就是锯齿。
    // 只用低通后的值喂导航：位置不动，只压朝向毛刺；原地转正阶段(Aligning)
    // 不滤波，避免转向滞后导致转过头。
    if (_cfg.navParams.yawLpfTau > 0.0
        && !(_navigator.isActive() && _navigator.isAligning()))
    {
        if (!_yawLpfInit)
        {
            _yawLpf = nyaw;
            _yawLpfMs = now;
            _yawLpfInit = true;
        }
        else
        {
            const double dt = static_cast<double>(now - _yawLpfMs) / 1000.0;
            if (dt > 0.0 && dt < 0.5)
            {
                const double a = dt / (_cfg.navParams.yawLpfTau + dt);
                double d = nyaw - _yawLpf;
                while (d > 3.14159265358979323846) d -= 6.28318530717958647692;
                while (d < -3.14159265358979323846) d += 6.28318530717958647692;
                _yawLpf += d * a;
                _yawLpf = (_yawLpf > 3.14159265358979323846) ? _yawLpf - 6.28318530717958647692
                         : (_yawLpf < -3.14159265358979323846) ? _yawLpf + 6.28318530717958647692
                         : _yawLpf;
                nyaw = _yawLpf;
            }
            else
            {
                // 间隔过长（卡顿/断流恢复）：直接对齐到当前值，避免用旧值慢慢爬
                _yawLpf = nyaw;
            }
            _yawLpfMs = now;
        }
    }
    else
    {
        // 旁路时同步把滤波器拉到当前值，避免离开对准段时从旧值慢慢爬
        _yawLpf = nyaw;
        _yawLpfMs = now;
        _yawLpfInit = true;
    }

    // 到点前瞻的速度源：过去 1 秒的里程计位移（窗口正好 1 秒，数值即 m/s）。
    // 位姿是 1~1.5s 前的差分，而里程计是当下真值 —— 用它量"这段时间实际走了
    // 多远"比拿 dist 帧间差估速度稳得多：差分断流补帧会让 dist 一次性掉 1.8~2.9m,
    // 除出几十 m/s，前瞻被顶到上限，任务就停在离终点 1m 开外（实测 task4/task5）。
    double odomSpeed = 0.0;
    {
        double oax = 0.0, oay = 0.0, obx = 0.0, oby = 0.0;
        if (odomAt(now, &oax, &oay) && odomAt(now - 1000, &obx, &oby))
        {
            odomSpeed = std::hypot(oax - obx, oay - oby);
            // 1 秒走 3m 以上只可能是里程计重锚/坐标跳变，不是真速度：
            // 直接放弃这一拍，让 Navigator 退回 dist 差分估计
            if (odomSpeed > 3.0)
                odomSpeed = 0.0;
        }
    }

    _navigator.update(nx, ny, nyaw, vx, yawRate, odomSpeed);
    // 任务边界同步：导航开始前/结束后各让差分吸附一次，段内不再跟踪（见 Rtk/SyncOnlyOnTask）
    _rtk.setNavActive(_navigator.isActive());

    // ============================================================
    // 【任务起步补"可走姿态"】2026-11-30 18:22 现场（task22）：
    // UIEDC 在下发路径前一拍先发 action=1（AA_STAND_UP=站立），狗于是停在 stand；
    // 终端接着发 remote 摇杆，狗体 180s 内 yawRate 恒 0.2~0.4°/s、vx 0.00，
    // 满舵一点不吃，直到导航超时剩 6.41m。日志自己给的就是"满舵无响应：查狗端
    // stand/walk 状态"。stand/park 姿态下 MC 不执行 walk 分量，只发 MOVE_MODE
    // 也不够（那份日志里每 10s 重发过 MOVE_MODE，狗始终不动）。
    // 处置：在"导航从闲到忙"的那一拍补一条 STAND_UP + MOVE_MODE，先把姿态链路
    // 打通；它不碰地图参考、不碰标定、不碰速度上限。
    // ============================================================
    const bool navActiveNow = _navigator.isActive();
    if (navActiveNow && !_navKnownActive)
    {
        _dog->sendCmd(Zsibot::CMD_STAND_UP);
        _dog->sendCmd(Zsibot::CMD_MOVE_MODE);
        _navActiveSinceMs = nowMs();
        qInfo().noquote()
            << QStringLiteral("[Nav] 任务起步：补发站立+移动模式"
                              "（UIEDC 的 action=1 站立会把狗钉在 stand，摇杆不执行）");
    }
    _navKnownActive = navActiveNow;

    // ============================================================
    // 【满舵无响应 · 只唤醒不重标定】
    // 现场 18:39 段：turnJoy 饱和 1 连发 12s，狗体 gyro_z 恒 -0.2°/s、raw yaw 12 秒
    // 只漂 2.6°、位置 0.00m —— 遥控帧在发（上行 remote=20pps）、狗端没执行，
    // 怀疑 stand/jointlock 状态把 walk 分量吞掉（MATRiX 需 forward≠0 才走）。
    // 处置：只重发一次 CMD_MOVE_MODE（MatrixDogClient 内部会切回 walk action），
    // 不碰地图参考、不碰标定、不碰速度上限；10s 内最多一次，避免和步态打架。
    // ============================================================
    if (_navigator.isActive())
    {
        const bool turnSaturated = (std::fabs(_pendTurn) >= 0.95);
        const bool bodyFrozen = (std::fabs(_st.yawRate) < (2.0 * 3.14159265358979 / 180.0))
                                && (std::fabs(_st.vx) < 0.05);
        // 【信任基线版 2026-11-30】只在任务起步 3s 内允许唤醒。
        // 原来任何时候都触发：原地对准时 turnJoy 本来就接近满舵，而 bodyVx 只有
        // 1Hz 状态包、打滑时读数常在 0.05 以下，于是持续 3s 就发一次 STAND_UP
        // —— 狗先站一下，正在走的任务被打断。18:22 那次"满舵无响应"已确认是
        // 遥控器锁狗，不是终端能自救的，这个自愈留在起步窗口内就够。
        const bool inStartWindow =
            (_navActiveSinceMs != 0) && ((nowMs() - _navActiveSinceMs) <= 3000);
        if (inStartWindow && turnSaturated && bodyFrozen)
        {
            if (_stallMs == 0)
                _stallMs = nowMs();
        }
        else
        {
            _stallMs = 0;
        }
        if (_stallMs != 0 && (nowMs() - _stallMs) >= 3000
            && (nowMs() - _stallWakeMs) >= 5000)
        {
            _stallWakeMs = nowMs();
            _stallMs = 0;
            // 只发 MOVE_MODE 不够：stand/park 姿态下 MC 不执行 walk 分量，
            // 2026-11-30 18:22 那份日志每 10s 重发 MOVE_MODE 全程没唤醒。
            // 先补 STAND_UP 把姿态拉起来，再进移动模式，两包同拍、MC 顺序执行。
            _dog->sendCmd(Zsibot::CMD_STAND_UP);
            _dog->sendCmd(Zsibot::CMD_MOVE_MODE);
            qWarning().noquote()
                << QStringLiteral("[Nav] 满舵 3s 无响应 → 重发移动模式唤醒一次"
                                  "（turn=%1 yawRate=%2°/s vx=%3m/s）")
                       .arg(_pendTurn, 0, 'f', 2)
                       .arg(_st.yawRate * 57.2957795, 0, 'f', 2)
                       .arg(_st.vx, 0, 'f', 2);
        }
    }
    else
    {
        _stallMs = 0;
    }
}

// ============================================================
// 纯里程计位姿历史（环形缓冲）
// 只在 stepFromCache() 每拍推进时写一份，写的是狗体原始 odom.position，
// 不掺任何差分校正 —— 差分延时估计必须拿"未被真值拉过"的轨迹去对齐。
// ============================================================
void NavBridge::pushOdomSample(qint64 now)
{
    if (!_dog)
        return;
    const DogOdom &odom = _dog->odom();
    if (!odom.valid)
        return;
    // 控制节拍 20Hz、状态包路径也走这里，同一毫秒会重复写两份，跳过过密的
    if (_odomRingLastMs > 0 && (now - _odomRingLastMs) < 12)
        return;

    // 帧去重：狗端 odom_info 实为 1Hz，20Hz 节拍里同一帧被重复投递（位置/速度逐位相同）。
    // 旧实现把这些重复帧都写进环，环里塞满同一坐标，odomAt() 线性插值退化成
    // "位置冻结"——日志里"vx=1.60 但 |Δ|=0.00m 连续两帧"就是这一现象。
    // 位置与最新样本一致时不写，只推进时间基准，静置时环里保留 1 个有效点。
    if (_odomRingCount > 0)
    {
        const int lastIdx = (_odomRingHead - 1 + kOdomRingN) % kOdomRingN;
        const double dxSame = static_cast<double>(odom.position[0]) - _odomRing[lastIdx].x;
        const double dySame = static_cast<double>(odom.position[1]) - _odomRing[lastIdx].y;
        if (std::fabs(dxSame) < 1e-4 && std::fabs(dySame) < 1e-4)
        {
            _odomRingLastMs = now;
            return;
        }
    }

    _odomRing[_odomRingHead].ms = now;
    _odomRing[_odomRingHead].x  = static_cast<double>(odom.position[0]);
    _odomRing[_odomRingHead].y  = static_cast<double>(odom.position[1]);
    _odomRingHead = (_odomRingHead + 1) % kOdomRingN;
    if (_odomRingCount < kOdomRingN)
        ++_odomRingCount;
    _odomRingLastMs = now;
}

bool NavBridge::odomAt(qint64 targetMs, double *x, double *y) const
{
    if (_odomRingCount <= 0 || !x || !y)
        return false;

    // 环里按时间升序（写满后 head 指向最旧），线性插值取 targetMs 时刻位姿
    int prevIdx = -1;
    for (int k = 0; k < _odomRingCount; ++k)
    {
        const int i = (_odomRingHead - _odomRingCount + k + kOdomRingN * 2) % kOdomRingN;
        const qint64 t = _odomRing[i].ms;
        if (t >= targetMs)
        {
            if (prevIdx < 0)
            {
                // 目标早于全部历史：只能用最旧样本
                *x = _odomRing[i].x;
                *y = _odomRing[i].y;
                return true;
            }
            const OdomSample &a = _odomRing[prevIdx];
            const OdomSample &b = _odomRing[i];
            const double span = static_cast<double>(b.ms - a.ms);
            const double f = (span > 1e-9)
                                 ? static_cast<double>(targetMs - a.ms) / span : 0.0;
            *x = a.x + (b.x - a.x) * f;
            *y = a.y + (b.y - a.y) * f;
            return true;
        }
        prevIdx = i;
    }

    // 目标晚于全部历史：用最新样本
    const int lastIdx = (_odomRingHead - 1 + kOdomRingN) % kOdomRingN;
    *x = _odomRing[lastIdx].x;
    *y = _odomRing[lastIdx].y;
    return true;
}

bool NavBridge::rtkFresh(qint64 now) const
{
    if (!_rtk.seen())
        return false;
    const qint64 age = now - _rtk.lastRecvMs();
    const qint64 limit = (_cfg.rtkGuardStaleMs > 0)
        ? static_cast<qint64>(_cfg.rtkGuardStaleMs) : 3000;
    return age <= limit;
}

bool NavBridge::linkLost(qint64 now) const
{
    // 狗正常推状态 → 不可能是失联
    if (_dog->isConnected())
        return false;
    // 差分也断流：手里没有任何可信位姿，必须停
    if (!rtkFresh(now))
        return true;
    // 差分还在、只是狗不报状态：压住盲走时间，超了才认失联
    if (_cfg.navDogSilenceLostMs <= 0)
        return false;
    const qint64 silence = (_st.ms > 0) ? (now - _st.ms) : 0;
    return silence > static_cast<qint64>(_cfg.navDogSilenceLostMs);
}

bool NavBridge::dogReallyLost(qint64 now) const
{
    if (_dog->isConnected())
        return false;
    if (_cfg.navDogSilenceLostMs <= 0)
        return false;
    const qint64 silence = (_st.ms > 0) ? (now - _st.ms) : 0;
    return silence > static_cast<qint64>(_cfg.navDogSilenceLostMs);
}

void NavBridge::fallbackVelocity(double x, double y, double yaw, double *vx, double *yawRate)
{
    static const double kPi = 3.14159265358979323846;
    static const qint64 kMinSpanMs = 400;   // 差分格点周期约 0.6/0.4m，采样太密全是量化锯齿
    static const qint64 kMaxSpanMs = 3000;  // 间隔过大（断流/停机）不作数，重新建基准

    const qint64 now = nowMs();
    if (_fbPrevMs <= 0)
    {
        _fbPrevMs = now; _fbPrevX = x; _fbPrevY = y; _fbPrevYaw = yaw;
        *vx = 0.0; *yawRate = 0.0;
        return;
    }

    const qint64 span = now - _fbPrevMs;
    if (span < kMinSpanMs)
    {
        // 采样窗口还不够：沿用上一次结果（一阶保持），避免每拍都算出一个锯齿速度
        *vx = _fbVx; *yawRate = _fbYawRate;
        return;
    }
    if (span > kMaxSpanMs)
    {
        _fbPrevMs = now; _fbPrevX = x; _fbPrevY = y; _fbPrevYaw = yaw;
        _fbVx = 0.0; _fbYawRate = 0.0;
        *vx = 0.0; *yawRate = 0.0;
        return;
    }

    const double dt = static_cast<double>(span) / 1000.0;
    const double dx = x - _fbPrevX;
    const double dy = y - _fbPrevY;
    // 前向速度取"位移在机头方向上的投影"：航向口径与导航完全一致，
    // 横移/侧滑不会被当成前进量（增益自适应会据此算出离谱的 m/s per joy）
    const double rawVx = (dx * std::cos(yaw) + dy * std::sin(yaw)) / dt;

    double dyaw = yaw - _fbPrevYaw;
    while (dyaw > kPi) dyaw -= 2.0 * kPi;
    while (dyaw < -kPi) dyaw += 2.0 * kPi;
    const double rawRate = dyaw / dt;

    // 一阶低通：差分是 0.61×0.42m 的格点值，单段位移天然带 ±半格抖动
    const double kLpf = 0.5;
    _fbVx += kLpf * (rawVx - _fbVx);
    _fbYawRate += kLpf * (rawRate - _fbYawRate);
    _fbPrevMs = now; _fbPrevX = x; _fbPrevY = y; _fbPrevYaw = yaw;

    // 限幅：差分跳格会算出 3~5m/s 的假速度，导航只拿它做前馈/阻尼，不需要极端值
    *vx = qBound(-0.5, _fbVx, 2.0);
    *yawRate = qBound(-1.5, _fbYawRate, 1.5);
}

void NavBridge::tick()
{
    // 差分断流观测（判断与打印都在跟踪器内部，这里只触发）
    _rtk.checkStale();

    // 链路自愈必须跑在所有 return 之前：掉线时下面的分支全都直接返回，
    // 没人会再去握手，只能人工拿遥控器点一下——这正是现场反复"断线"的观感。
    recoverTick();

    // 导航结束边沿：任务完成/取消、控制权丢失、运行标志清零都会让
    // _navigator.isActive() 变假。缓存式发包此时不会再有新值，若不在这里
    // 明确停一次，狗会保持最后一条非零遥控量自己继续走。边沿精度即一拍（50ms）。
    const bool navNow = _running && _controlAcquired && _navigator.isActive();
    if (_navWasActive && !navNow)
    {
        // 刹车也必须盲发：停推期间收不到状态，但零速指令仍要送出去
        if (_controlAcquired)
            _dog->sendZeroRemote();
        _pendValid = false;
        _pendFwd = 0.0;
        _pendTurn = 0.0;
    }
    _navWasActive = navNow;

    if (!_running || !_controlAcquired)
        return;

    const qint64 now = nowMs();

    // 速度直控优先（导航执行中不允许直控，二者不会同时激活）：
    // 按节拍续发最近一次直控量，使低频服务器指令也能被狗端持续接收
    if (_velCtrlActive)
    {
        if (linkLost(now))
        {
            if (!_st.staleStopped)
            {
                _st.staleStopped = true;
                qWarning() << "[Main] 状态包与差分同时中断，暂停速度直控输出";
                _dog->sendZeroRemote();
            }
            return;
        }
        _dog->sendRemote(static_cast<float>(_velFwd), static_cast<float>(_velTurn),
                         static_cast<float>(_velShift), 0.0f);
        return;
    }

    if (!_navigator.isActive())
        return;

    // 只有"硬失联"才停输出：狗状态包停推 3~7s 时差分仍是好的，
    // 位姿可信就继续走——否则一次挤占就报废整条路径（现场症状就是走走停停）。
    if (linkLost(now))
    {
        if (!_st.staleStopped)
        {
            _st.staleStopped = true;
            const qint64 silence = (_st.ms > 0) ? (now - _st.ms) : 0;
            qWarning() << "[Main] 状态包中断" << silence
                       << "ms 且差分不可用（或超过硬失联容差"
                       << _cfg.navDogSilenceLostMs << "ms），暂停导航输出";
            _dog->sendZeroRemote();
        }
        return;
    }

    // 降级运行：狗不报状态，但差分仍在。日志一进一出各一条，不刷屏。
    // 判据与 stepFromCache 里的 dogStale 一致（都用 CtrlStaleStopMs），
    // 不能只看 isConnected()：断连判定是 5s，比降级阈值晚 2s。
    const qint64 silence = (_st.ms > 0) ? (now - _st.ms) : 0;
    const bool degradedNow = (_st.ms > 0)
        && (_cfg.navCtrlStaleStopMs > 0)
        && (silence > static_cast<qint64>(_cfg.navCtrlStaleStopMs));
    if (degradedNow && !_degraded)
    {
        _degraded = true;
        _st.staleStopped = false;
        qWarning().noquote()
            << QStringLiteral("[Main] 状态包停推 %1ms，差分仍在：任务继续执行"
                              "（速度量改用差分位移推算，前进量×%2，硬失联容差 %3ms）")
                   .arg(silence)
                   .arg(_cfg.navDegradedSpeedScale, 0, 'f', 2)
                   .arg(_cfg.navDogSilenceLostMs);
    }
    else if (!degradedNow && _degraded)
    {
        _degraded = false;
        _st.staleStopped = false;
        qInfo() << "[Main] 状态包恢复，速度量回到狗端 odom";
    }

    // 用最近一次状态推进一拍：Navigator 内部按本拍时间做速度平滑与超时判定
    stepFromCache();
    // 本拍唯一发包出口：stepFromCache 触发的 remote() 只更新缓存，这里发出去
    flushNavRemote();
}

void NavBridge::recoverTick()
{
    // 关闭态直接返回：0 表示沿用"人工处理"的老行为（与遥控器共存时更安全）
    if (_cfg.dogAutoRecoverMs <= 0 || !_dog->isRunning())
        return;

    // 任务执行中、且没到硬失联：控制权还在、差分还在供位姿，重新握手是多余的。
    // 这时每 3s 发一次"申请SDK控制权"只会把现场刷满，还可能打断狗端当前模式；
    // 真正的重新握手留给"任务已被取消 / 狗真的没了"之后的恢复阶段。
    if (_navigator.isActive() && !dogReallyLost(nowMs()))
        return;

    if (_dog->isConnected())
    {
        _recoverTries = 0;
        _lastRecoverMs = 0;
        _linkWasOk = true;
        // 链路回来了但控制权还没拿到：自动补一次申请。
        // 原来只有服务器显式下发 control 才会走 beginAcquire，掉线后就卡死在这里。
        if (!_controlAcquired && !_acquireTimer->isActive())
            beginAcquire();
        return;
    }

    const qint64 now = nowMs();
    if (_linkWasOk)
    {
        _linkWasOk = false;
        _lastRecoverMs = 0;   // 掉线边沿：不等周期，立刻发一次
        qWarning().noquote()
            << QStringLiteral("[Main] 状态包停推，链路自愈启动：每 %1ms 重发申请SDK控制权"
                              "（狗端只向会话持有者推状态，遥控器接管会打断该会话）")
                   .arg(_cfg.dogAutoRecoverMs);
    }

    if (_cfg.dogAutoRecoverMax > 0 && _recoverTries >= _cfg.dogAutoRecoverMax)
        return;   // 到上限后静默，不再无意义刷屏

    if (_lastRecoverMs != 0 && (now - _lastRecoverMs) < _cfg.dogAutoRecoverMs)
        return;

    _lastRecoverMs = now;
    ++_recoverTries;
    _dog->sendCmd(Zsibot::CMD_SDK_CONTROL_RIGHT);
    qWarning().noquote()
        << QStringLiteral("[Main] 链路自愈 %1/%2：已重发申请SDK控制权")
               .arg(_recoverTries)
               .arg(_cfg.dogAutoRecoverMax > 0 ? QString::number(_cfg.dogAutoRecoverMax)
                                               : QStringLiteral("不限"));
}

void NavBridge::enterVelocityMode()
{
    _velCtrlActive = true;
    _velocityTimer->start();  // 刷新死手定时器
    _report.update();
}

void NavBridge::exitVelocityMode(bool sendZero)
{
    if (_velCtrlActive)
    {
        _velCtrlActive = false;
        _velocityTimer->stop();
        // 清空续发缓存：避免退出直控后控制节拍把旧量再发出去
        _velFwd = 0.0;
        _velTurn = 0.0;
        _velShift = 0.0;
        // 同时作废导航发包缓存：直控期间 remote() 被忽略、缓存不会刷新，
        // 若不清掉，退出直控后的第一拍会把一条很旧的导航量发出去
        _pendValid = false;
        _pendFwd = 0.0;
        _pendTurn = 0.0;
    }
    if (sendZero && _dog->isConnected() && _controlAcquired)
        _dog->sendZeroRemote();
}
