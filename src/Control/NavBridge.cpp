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
    // 【档位动态管理 2026-12-01 · 2026-12-21 已恢复】
    // 原地对准/旋转阶段（Phase_Align / Phase_Rotate）强制切慢速档：
    //   快档满杆 3.2m/s 时 turnJoy=0.5 就已经是大角速度，现场转身太快 →
    //   打滑 / 过冲 / 来回摆头。慢速档下同样 turnJoy 对应的物理角速度慢 2~3 倍，
    //   对准更稳。对准完成进入 Phase_Move 后切回配置档位（直行速度不受影响）。
    // 2026-12-21 曾把档位钉死成慢速档（"只走低速档"），当天 18:10 现场证明
    // 慢档根本转不动（170° 要 10.3s、直行满杆 0.13~0.8m/s），已撤销回本逻辑。
    // 档位自愈也认这个动态档位（不再硬拉 _cfg.dogSpeedLevel），每 5s 确认一次
    // 狗端确实在期望档位，避免"慢速档被配置自愈拉回去"的冲突。
    // 【单位】SDK 枚举 1=慢/2=正常/3=快速，终端 0/1/2，比较要 +1。
    // ============================================================
    {
        const qint64 gnow = nowMs();
        const auto &fb = _dog->feedback();
        const bool navActive = _navigator.isActive();
        const bool aligning = navActive && _navigator.isAligning();
        // 【档位去抖 2026-12-04】只在对准持续 >1.5s 时才切慢速档。
        // 现场 18:22 那跑 13 分钟切了 54 次档，18:33:08~19 的 11 秒里
        // 慢/快/慢/快/慢/快 切了 6 次：每次切档狗都要重新进一次步态，
        // 用户看到的"起步太慢、走起来总停"有一半是切档切出来的。
        // 短对准（<1.5s，占多数）就不切，继续用配置档位。
        if (aligning)
        {
            if (_alignGearSinceMs == 0)
                _alignGearSinceMs = gnow;
        }
        else
        {
            _alignGearSinceMs = 0;
        }
        const bool gearSlow = aligning && (_alignGearSinceMs > 0)
                              && ((gnow - _alignGearSinceMs) > 1500);
        // 对准/旋转阶段 → 强制慢速档 (0)；其他阶段 → 配置档位
        // 【2026-12-21 18:10 现场 · 撤销"恒定低速档"】上一版把档位钉死在慢速，
        // 结果比想象严重：慢速档下原地转的角速度只有快档 1/3 左右
        //   18:14:27 段1 转 170° 用了 10.3s（快档同量级只要 4.8s），
        //   18:11 那次干脆 60s 没转过来；直行满杆实测也只有 0.13~0.8m/s。
        // 用户口径：太慢了，调回原样。所以恢复"对准慢速、直行回配置档位"，
        // 让 ini 的 SpeedLevel=fast 重新生效。安全靠横距硬门 + 航向不可信限速兜，
        // 不再靠压档位。
        const int desiredLv = gearSlow ? 0 : _cfg.dogSpeedLevel;

        // 边沿检测：期望档位变化时立刻切档（不等 5s 自愈周期）
        if (_desiredGearLv != desiredLv)
        {
            _desiredGearLv = desiredLv;
            const quint32 lvCode = (desiredLv == 0) ? Zsibot::CMD_SLOW_SPEED
                                 : (desiredLv == 1) ? Zsibot::CMD_NORMAL_SPEED
                                                     : Zsibot::CMD_FAST_SPEED;
            _dog->sendCmd(lvCode);
            const char *lvNames[] = {"慢速", "中速", "快速"};
            const char *reason = gearSlow ? "原地对准/旋转中（强制慢速）"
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
    // 位姿/航向的唯一来源：MotionState
    //
    // 位置 = 差分真值 + 差分速度积分（MainControllerPose 每帧钉入，见 syncRtkFollow）
    // 航向 = 陀螺链 + 差分偏置（syncRtkFollow 用"差分帧时刻的陀螺航向"对齐后钉入）
    // 角速度/速度 = 狗状态包（与上面同口径，见 MainControllerPose 的 yawRate 取负）
    //
    // 这里不再自己做"差分派生航向/角速度/速度"：那种做法拿位移方向当航向，
    // 0.6m 格点量化 + τ 延迟下只有跨格时才更新，原地转和低速时直接失效，
    // 与"差分标定后角度就是真值"的前提相矛盾，会让航向在两种来源之间来回跳。
    // ============================================================
    const double nx = _st.x;
    const double ny = _st.y;
    double nyaw = _st.yaw;
    double yawRate = _st.yawRate;
    double vx = _st.vx;
    const bool directPose = (_cfg.rtkEnabled && (_cfg.rtkPosFollow || _cfg.rtkYawFollow));
    _rtk.setPoseSrc(directPose ? RtkFusion::SrcRtk : RtkFusion::SrcNone);

    const qint64 now = nowMs();
    pushOdomSample(now);
    // ============================================================
    // 【yawRate 时效判定】
    // 状态包与 IMU 的实际刷新率远低于包到达率，缓存里的同一个 yawRate 会被连续
    // 复用多拍。超过 300ms 就当"没有有效角速度"（按 0 处理），比用旧值安全：
    // 0 的语义是"不确定"，不会主动把舵量往某个方向推。
    // ============================================================
    if (_st.ms > 0 && (now - _st.ms) > 300)
        yawRate = 0.0;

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

    // 【航向不可信 → 限速】差分与里程计航向绝对差 >20° 持续 ≥1.5s 时，
    // RtkPoseTracker 置位；导航侧把现实速度压到 0.5m/s（不动转向、不清任务）。
    // 2026-12-21 17:49 现场那条 37→58° 的脱开就是这么撞上障碍物的。
    _navigator.setYawSuspect(_rtk.yawSuspect());
    _navigator.update(nx, ny, nyaw, vx, yawRate, odomSpeed);
    // 任务边界同步：导航开始前/结束后各让差分吸附一次，段内不再跟踪（见 Rtk/SyncOnlyOnTask）
    _rtk.setNavActive(_navigator.isActive());

    // ============================================================
    // 【起步/卡住时的"可走姿态"处置 · 2026-12-04 现场实测改口径】
    // 12-04 17:29 两次运行狗全程不动，日志给全了因果链：
    //   17:29:10.581 action=3(AA_BALANCE_STAND)→0x9A：狗 control_mode 变 6(stay)，
    //                但姿态仍是站立（pitch 0.4~1.0°、odom z=0.32），能站不能走
    //                （motion_mode=3 forbid）。
    //   17:29:18.570 action=1(AA_STAND_UP)→0x7A：0.5s 后狗开始前倾下沉，
    //                pitch 0.13°→-12.85°、odom z 0.32→0.29，之后 3 分钟钉死在
    //                (-17.62,-1.57)、vBody=0.00、yawRate≈0.2°/s。
    // 结论：0x7A 在这台固件上不是"站起来"，而是把狗放倒（趴下保持），
    //       发它等于主动把狗按在地上 —— 旧代码在起步时补的 STAND_UP 正是元凶。
    // 新口径：站着的狗绝不发 0x7A；唤醒只用 0x8A(MOVE_MODE)，压不住再用
    //       实测无害的 0x9A 重置姿态；只有 pitch<-5°（确实被放倒）才允许
    //       按原义试一次 0x7A，因为它已经在地上，试错成本为零。
    // ============================================================
    const bool navActiveNow = _navigator.isActive();
    if (navActiveNow && !_navKnownActive)
    {
        _dog->sendCmd(Zsibot::CMD_MOVE_MODE);
        _wakeStage = 1;
        _wakeStandMs = nowMs();
        _stallWakes = 0;
        _navActiveSinceMs = nowMs();
        qInfo().noquote()
            << QStringLiteral("[Nav] 任务起步：发移动模式（不再补 STAND_UP：实测 0x7A 会把狗放倒）"
                              " pitch=%1° z=%2")
                   .arg(_dog->imu().rpy[1] * 57.2957795, 0, 'f', 1)
                   .arg(_dog->odom().position[2], 0, 'f', 2);
    }
    _navKnownActive = navActiveNow;

    // ============================================================
    // 【走不动检测 · 分级唤醒 2026-12-04】
    // 判定：正在发指令(|turn|≥0.30 或 |fwd|≥0.10)、狗体却完全不动
    //      (|vBody|<0.05 且 |yawRate|<3°/s) 连续 1.5s → 唤醒一次，5s 内最多一次。
    // 旧实现要求 |turn|≥0.95 且只在起步 3s 内，而原地对准舵量只有 0.71，
    // 条件永不成立 → 180s 一次都没唤醒。
    // 每一步都打印 pitch（>0 站立 / ≈-13° 已被放倒）与 mode，现场一眼能判。
    // ============================================================
    if (navActiveNow)
    {
        const qint64 wnow = nowMs();
        const auto &fbm = _dog->feedback();
        const double pitchDeg = _dog->imu().rpy[1] * 57.2957795;
        const bool cmdMove = !_pendRtkHold
                            && ((std::fabs(_pendTurn) >= 0.30) || (std::fabs(_pendFwd) >= 0.10));
        // 【2026-12-17】停车等差分（_pendRtkHold）期间不算"走不动"：
        // 那时 NavBridge 只发零速、狗当然不动。不加这一条，一次 3 分钟的
        // 掉固定停车会被判成"卡住"——每 5s 唤醒一次（MOVE_MODE/0x9A 轮流发），
        // 日志还会写出"狗端持续 stay/forbid，需人工"这种指向错误的结论。
        if (_pendRtkHold)
        {
            _stallMs = 0;
            _wakeStage = 0;
        }
        const bool bodyFrozen = (std::fabs(_st.yawRate) < (3.0 * 3.14159265358979 / 180.0))
                                && (std::fabs(_st.vx) < 0.05);
        if (_pendValid && cmdMove && bodyFrozen)
        {
            if (_stallMs == 0)
                _stallMs = wnow;
        }
        else
        {
            _stallMs = 0;
            // 狗确实动起来了 → 唤醒链收尾，下一段若再卡住可重新唤醒
            if (!bodyFrozen && _wakeStage != 0)
                _wakeStage = 0;
        }

        if (_wakeStage == 1 && bodyFrozen && (wnow - _wakeStandMs) >= 2500)
        {
            if (pitchDeg < -5.0)
            {
                // 已被放倒（趴下保持）：这时只能按 0x7A=站立的原义再试一次；
                // 站着的狗绝不给 0x7A（17:29 那次就是它把狗放倒的）
                _dog->sendCmd(Zsibot::CMD_STAND_UP);
                qWarning().noquote()
                    << QStringLiteral("[Nav] 移动模式未生效且狗已放倒（pitch=%1°，"
                                      "mode=%2/%3/%4/%5）→ 补一次站立")
                           .arg(pitchDeg, 0, 'f', 1)
                           .arg(fbm.functionMode).arg(fbm.controlMode)
                           .arg(fbm.motionMode).arg(fbm.motionType);
            }
            else
            {
                // 站着却走不了（stay+forbid）：用实测无害的 0x9A 把姿态链路重置
                _dog->sendCmd(Zsibot::CMD_BALANCE_STAND_MODE);
                qWarning().noquote()
                    << QStringLiteral("[Nav] 移动模式未生效（pitch=%1°，mode=%2/%3/%4/%5）"
                                      "→ 先回平衡站立")
                           .arg(pitchDeg, 0, 'f', 1)
                           .arg(fbm.functionMode).arg(fbm.controlMode)
                           .arg(fbm.motionMode).arg(fbm.motionType);
            }
            _wakeStage = 2;
            _wakeStandMs = wnow;
        }
        else if (_wakeStage == 2 && (wnow - _wakeStandMs) >= 2500)
        {
            _dog->sendCmd(Zsibot::CMD_MOVE_MODE);
            _wakeStage = 3;
            _wakeStandMs = wnow;
            qInfo().noquote()
                << QStringLiteral("[Nav] 平衡站立后补发移动模式（pitch=%1° z=%2）")
                       .arg(pitchDeg, 0, 'f', 1)
                       .arg(_dog->odom().position[2], 0, 'f', 2);
        }
        // 三步走完 3s 还不动：本轮作废，退回待唤醒态等 5s 节流再重试
        else if (_wakeStage == 3 && bodyFrozen && (wnow - _wakeStandMs) >= 3000)
        {
            _wakeStage = 0;
            _stallMs = wnow;
            qWarning().noquote()
                << QStringLiteral("[Nav] 站立+移动模式均未生效（mode=%1/%2/%3/%4 pitch=%5°）→ 下轮重试")
                       .arg(fbm.functionMode).arg(fbm.controlMode)
                       .arg(fbm.motionMode).arg(fbm.motionType)
                       .arg(pitchDeg, 0, 'f', 1);
        }
        else if (_wakeStage == 0 && _stallMs != 0
                 && (wnow - _stallMs) >= 1500 && (wnow - _stallWakeMs) >= 5000)
        {
            _stallMs = 0;
            _stallWakeMs = wnow;
            ++_stallWakes;
            _dog->sendCmd(Zsibot::CMD_MOVE_MODE);
            _wakeStage = 1;
            _wakeStandMs = wnow;
            qWarning().noquote()
                << QStringLiteral("[Nav] 指令在发但狗体不动（vBody=%1 yawRate=%2°/s pitch=%3° · "
                                  "mode=%4/%5/%6/%7）→ 第%8次唤醒：移动模式")
                       .arg(_st.vx, 0, 'f', 2)
                       .arg(_st.yawRate * 57.2957795, 0, 'f', 2)
                       .arg(pitchDeg, 0, 'f', 1)
                       .arg(fbm.functionMode).arg(fbm.controlMode)
                       .arg(fbm.motionMode).arg(fbm.motionType)
                       .arg(_stallWakes);
        }
        // 长期 stay/forbid：把结论直接写进日志，现场不用再猜
        if (_stallWakes >= 2 && fbm.valid && fbm.controlMode == 6 && fbm.motionMode == 3
            && (wnow - _stallWakeMs) >= 4000)
        {
            static qint64 s_lastForbidLogMs = 0;
            if ((wnow - s_lastForbidLogMs) >= 10000)
            {
                s_lastForbidLogMs = wnow;
                qWarning().noquote()
                    << QStringLiteral("[Nav] 狗端持续 control=stay(6)/motion=forbid(3)、pitch=%1°："
                                      "终端已重发移动模式%2次仍不执行。"
                                      "pitch≈-13° 说明狗被放倒（趴下保持），需人工让它站起后再下发任务；"
                                      "pitch≈0 说明站立但 MC 拒绝 SDK 运动指令（查遥控器锁/双控抢权）")
                           .arg(pitchDeg, 0, 'f', 1)
                           .arg(_stallWakes);
            }
        }
    }
    else
    {
        _stallMs = 0;
        _wakeStage = 0;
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
                              "（位姿由差分跟随维持，硬失联容差 %2ms）")
                   .arg(silence)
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
