// ============================================================
// MainController 的驱动侧槽函数
//
// 本文件只剩"信号 → 转调 NavBridge"这一层：所有会改变驱动行为的逻辑
// （控制权申请、节拍推进、直控续发、任务取消）都在 Control/NavBridge，
// 这里保留槽是因为信号连接必须挂在 QObject 上，而不是因为逻辑该放这。
// ============================================================

#include "MainController.h"

#include <QDataStream>
#include <QDateTime>
#include <QDebug>
#include <cmath>

#include "Common/DogText.h"
#include "DogLink/ZsibotDefs.h"

void MainController::onDogConnectedChanged(bool connected)
{
    if (connected)
    {
        const bool wasLost = (_linkLostSinceMs != 0);
        _linkLostSinceMs = 0;
        if (wasLost && _navigator->isActive() && _controlAcquired)
        {
            // 停推期间任务一直在跑、控制权也没丢：只报一声，别把控制权清零，
            // 否则下一拍 NavBridge 直接 return，狗就在半路停住了。
            qInfo() << "[Main] 机器狗连接状态: 已连接（状态包恢复，任务继续执行）";
        }
        else
        {
            qInfo() << "[Main] 机器狗连接状态: 已连接";
            _controlAcquired = false;
            if (_cfg.autoAcquireControl)
                _nav->beginAcquire();
        }
    }
    else
    {
        // 只是"状态包停推"，不等于"狗没了"：差分（MQ）仍在供位姿，
        // 先保持任务与控制权继续走，硬失联判定放在 20Hz 控制节拍里。
        if (_linkLostSinceMs == 0)
            _linkLostSinceMs = nowMs();
        qWarning().noquote()
            << QStringLiteral("[Main] 机器狗连接状态: 状态包停推（超过 %1ms 未收到狗状态包）"
                              "· 差分仍在则任务继续，超过 %2ms 或差分也断流才判失联")
                   .arg(_cfg.dogTimeoutMs)
                   .arg(_cfg.navDogSilenceLostMs <= 0 ? -1 : _cfg.navDogSilenceLostMs);
    }
    _report->update();
}

void MainController::onControlAcquireTick()
{
    _nav->acquireTick();
}

void MainController::beginControlAcquire()
{
    _nav->beginAcquire();
}

void MainController::onNavRemote(double forwardJoy, double turnJoy)
{
    _nav->remote(forwardJoy, turnJoy);
}

void MainController::onNavStop()
{
    _dog->sendZeroRemote();
}

void MainController::onNavFinished(quint32 taskId, DogProtocol::MoveResult result,
                                   double remainingDist, const QString &message)
{
    qInfo() << "[Main] 导航结束 task" << taskId << "result =" << result
            << "剩余距离" << remainingDist << message;

    // ---- 到点复核（[Nav] ArriveVerify）----
    // 只对"到达"生效：到达那一下 Navigator 已经发过 stopRequested、狗在停，
    // 正好是等一个静置锚点把位姿钉准的时机。钉准后再看"地图目标 vs 实际位姿"
    // 的残差，超过门限就补一小段（最多 ArriveMaxFix 段），避免把 0.4m 的落点
    // 误差当成"已到达"上报。差分格点 0.61×0.42m、单点 ±0.2~0.3m，
    // 只靠到达半径 0.2/0.3m 判定是判不准的。
    // 复核期间若同一任务又收到其它结论（被 stop 取消、补段超时等），以新结论为准：
    // 手上的"到达"结果作废，否则同一 taskId 会先后发出两条互相矛盾的结果
    // 同一个 taskId 的"到达"会来两次：软到达（2×半径，Navigator 仍 active、狗还在走）
    // 与硬到达（进入半径，Phase_Idle、已停车）。复核只认"已经停住"的那一次：
    // 第二次到达只刷新等待窗口，绝不当成"新结论"把窗口作废——否则硬到达几秒后
    // 到来时复核刚建立就被清空，锚点还没出就直接上报，等于复核没做。
    if (_avHold && _avTaskId == taskId && result == DogProtocol::MR_ARRIVED)
    {
        _avRemain = remainingDist;
        _avMsg    = message;
        _avDeadlineMs = nowMs() + _cfg.navArriveWaitMs;
        qInfo().noquote()
            << QStringLiteral("[Arrive] task%1 再次到达（%2）：复核窗口重置为 %3ms")
                   .arg(taskId)
                   .arg(_navigator->isActive() ? QStringLiteral("软到达，狗仍在走")
                                               : QStringLiteral("硬到达，已停车"))
                   .arg(_cfg.navArriveWaitMs);
        return;
    }

    if (_avHold && _avTaskId == taskId)
    {
        _avHold = false;
        _avFixLeft = 0;
        qWarning().noquote()
            << QStringLiteral("[Arrive] 复核期间 task%1 收到新结论 result=%2，作废待发布的到达结果")
                   .arg(taskId).arg(static_cast<int>(result));
    }

    if (_cfg.navArriveVerify && result == DogProtocol::MR_ARRIVED
        && !_navigator->lastWasRotate()
        && !_avHold && (_avFixLeft > 0 || _avTaskId != taskId))
    {
        // 补段配额按"任务"计：只有换了 taskId 才重置（必须在覆盖 _avTaskId 之前判定）。
        // 若每次进入复核都无条件重置，补段完成后重新进入复核就把配额加回满值，
        // 残差长期落在 0.15~1.5m 的点会无限"补段→复核→再补段"。
        const bool isNewTask = (_avTaskId != taskId);
        _avHold   = true;
        _avTaskId = taskId;
        _avResult = result;
        _avRemain = remainingDist;
        _avMsg    = message;
        if (isNewTask)
            _avFixLeft = _cfg.navArriveMaxFix;
        _avAnchorSeq = _anchorSeq;
        _avDeadlineMs = nowMs() + _cfg.navArriveWaitMs;
        qWarning().noquote()
            << QStringLiteral("[Arrive] 到点复核开始 task%1：等静置锚点（≤%2ms）后按残差决定是否补段")
                   .arg(taskId).arg(_cfg.navArriveWaitMs);
        return;
    }

    // 任务结束报文多带一个剩余距离，与普通 feedback 不同，单独走一条
    _report->publishTaskResult(taskId, result, remainingDist, message);
}

// 到点复核的判定拍：锚点已到 或 等超时 → 算残差 → 补段 / 发布
void MainController::maybeFinishArriveVerify(qint64 nowMs)
{
    if (!_avHold)
        return;

    // 服务器已经下发新任务在跑：手上的旧结果立刻发布，不再占用复核窗口
    if (_navigator->isActive() && _navigator->taskId() != _avTaskId)
    {
        publishHeldArrive();
        return;
    }

    const bool newAnchor = (_anchorSeq != _avAnchorSeq);
    const bool timedOut  = (nowMs >= _avDeadlineMs);
    if (!newAnchor && !timedOut)
        return;   // 既没新锚点也没超时：继续等（狗刚停稳，锚点要 3.2s 才出）

    // 目标点与当前位姿都必须先落到"同一套坐标"再相减。
    //   _navigator->targetLocalX/Y 是局部坐标；_st.x/_st.y 也是局部坐标（MapTransform 之前的值）。
    //   地图启用时两者都要用同一个 MapTransform 换成地图坐标，否则只要 mapreset 建参考时
    //   狗不在局部原点，残差就凭空多出"参考点偏移"（数米）→ 复核永远判超范围、永不补段，
    //   并把假残差写进"剩余距离"。
    double wantMx = _navigator->targetLocalX();
    double wantMy = _navigator->targetLocalY();
    double curMx  = _st.x;
    double curMy  = _st.y;
    if (_map.isActive())
    {
        _map.toMap(wantMx, wantMy, 0.0, &wantMx, &wantMy, nullptr);
        _map.toMap(curMx, curMy, _st.yaw, &curMx, &curMy, nullptr);
    }

    const double resX = curMx - wantMx;
    const double resY = curMy - wantMy;
    const double residual = std::sqrt(resX * resX + resY * resY);

    // 补一段的条件：残差超门限、还能补、且残差在可修正范围内。
    // >1.5m 说明不是"到点差一点"，而是地图/方向出了问题——补段救不了，
    // 直接如实上报，让现场看到真实残差。
    if (newAnchor && residual >= _cfg.navArriveResidualM && residual <= 1.5
        && _avFixLeft > 0 && !_navigator->isActive())
    {
        --_avFixLeft;
        // 目标是"同一任务的地图目标"，重新换算成局部坐标后补一小段
        double tx = wantMx;
        double ty = wantMy;
        if (_map.isActive())
            _map.toLocal(wantMx, wantMy, 0.0, &tx, &ty, nullptr);
        _avHold = false;
        qWarning().noquote()
            << QStringLiteral("[Arrive] 复核残差 %1m ≥ %2m，补第 %3 段修正"
                              "（到达半径 %4m，剩余可补 %5 段）")
                   .arg(residual, 0, 'f', 2)
                   .arg(_cfg.navArriveResidualM, 0, 'f', 2)
                   .arg(_cfg.navArriveMaxFix - _avFixLeft)
                   .arg(_cfg.navArriveFixRadiusM, 0, 'f', 2)
                   .arg(_avFixLeft);
        // 修正段用小速度：到达半径只有 0.18m，按巡航速度冲进去必然过冲、
        // 再反向找点，来回蹭几次就把复核窗口耗掉。0.35m/s 时单帧位移 1.7cm。
        // 【2026-12-11】半径 0.10→0.18、超时 30s→60s：0.10m 比定位精度还小，
        // 19:08 那次补段绕圈 30s 仍剩 0.267m，直接超时失败。
        // 【注意】MaxLinearSpeed 现在可为 0（= 不钳、按服务端值），不能直接拿来取 min，
        // 否则 0 会让补段速度变 0、狗原地卡死。只在配置为正时才参与取小。
        const double cfgCap = _navigator->params().maxLinearSpeed;
        const double fixSpeed = (cfgCap > 0.0) ? qMin(cfgCap, 0.35) : 0.35;
        _navigator->start(_avTaskId, tx, ty, fixSpeed,
                          _cfg.navArriveFixRadiusM, 60000);
        return;
    }

    qWarning().noquote()
        << QStringLiteral("[Arrive] 复核结束 task%1：残差 %2m（门限 %3m）%4")
               .arg(_avTaskId)
               .arg(residual, 0, 'f', 2)
               .arg(_cfg.navArriveResidualM, 0, 'f', 2)
               .arg(newAnchor ? QStringLiteral("· 锚点已生效")
                              : QStringLiteral("· 等锚点超时（狗可能没停稳或差分断流）"));
    // 补段用尽仍超门限：不能只把残差写进 message 却继续报"到达"。
    // 现场要的是"服务端也能看出这次没到精度"，所以改报 MR_FAILED 并把残差写清楚。
    if (residual >= _cfg.navArriveResidualM)
    {
        _avResult = DogProtocol::MR_FAILED;
        qWarning().noquote()
            << QStringLiteral("[Arrive] 精度未达标 task%1：残差 %2m ≥ %3m（已补 %4 段用尽）"
                              "→ 上报 MR_FAILED，服务器按未到点处理")
                   .arg(_avTaskId)
                   .arg(residual, 0, 'f', 2)
                   .arg(_cfg.navArriveResidualM, 0, 'f', 2)
                   .arg(_cfg.navArriveMaxFix);
    }
    _avRemain = residual;   // 上报真实残差，让服务器/现场看到落点偏差
    _avMsg = _avMsg + QStringLiteral("；到点复核残差 %1m（差分锚点）")
                          .arg(residual, 0, 'f', 2);
    publishHeldArrive();
}

void MainController::publishHeldArrive()
{
    if (!_avHold)
        return;
    _avHold = false;
    _avFixLeft = 0;
    _report->publishTaskResult(_avTaskId, _avResult, _avRemain, _avMsg);
}

// 取消旧任务"待发布的到点复核结果"。
// 现场口径：新任务必须立刻接管，旧任务直接作废。若不取消，旧任务会在新任务
// 已经开始跑之后才冒出一条迟到的 ARRIVED，服务端看到的就是"任务乱序完成"。
bool MainController::cancelPendingArrive(quint32 taskId, const QString &why)
{
    if (!_avHold || _avTaskId != taskId)
        return false;
    _avHold = false;
    _avFixLeft = 0;
    qWarning().noquote()
        << QStringLiteral("[Arrive] task%1 的到点复核被取消：%2")
               .arg(taskId).arg(why);
    _report->publishTaskResult(taskId, DogProtocol::MR_CANCELLED, _avRemain, why);
    return true;
}

void MainController::onVelocityTimeout()
{
    if (!_velCtrlActive)
        return;
    qWarning() << "[Main] 速度直控超时（死手保护），自动零速";
    _nav->exitVelocityMode(true);
    _report->update();
}

void MainController::onControlTick()
{
    // 差分异常守门先跑：断流/坐标跳动时先停车，20Hz 节拍里判，不依赖差分帧到达
    updateRtkGuard();

    // ---- 定位解门槛：每拍刷新一次（只读差分状态成员，开销可忽略）----
    // ① 供 DogState.calibrated 上报（见 ReportService::buildDogState）
    // ② 供下面的"运行中掉固定"判定；fixAge = 解状态帧多久没更新
    qint64 fixAge = -1;
    _rtkFixedNow = rtkPosFixed(&fixAge);

    // ---- 运行中掉固定解：就地停车等解恢复（2026-12-17 起不再中止任务）----
    // 为什么必须停：定位解一旦退回单点/浮点，位置误差是米级，继续拿它闭环
    // 等于闭着眼走，到点判定也跟着错（服务端按同一份错位置判到达，看着"到点"
    // 实际偏 1~2m）。掉固定期间宁可停着等。
    //
    // 与"断流"共用同一条停车通道（_rtkHold）：解回到固定后 updateRtkGuard
    // 原地把位姿钉到差分再放行，同一个任务接着跑，剩余距离不丢。
    // 只有停满 [Rtk] LossAbortMs（默认 180s）还回不来才判失败。
    // 去抖：连续不达标超过 Rtk/LossStopMs（默认 500ms）才停，躲开单帧抖动。
    const bool fixFrameLost = (fixAge < 0)
                              || (fixAge > static_cast<qint64>(_cfg.rtkGuardStaleMs));
    // 停车等待通道是否可用：释放条件写在 updateRtkGuard 里，而它开头就按这三个
    // 开关早退。开关关了却还置 _rtkHold，没人负责放行 → 狗永远零速。
    // 这种情况退回老口径（直接中止任务）。
    const bool canHoldLoss = _cfg.rtkGuardStop && _cfg.rtkPosFollow
                             && _cfg.posePosSourceDr;
    if (_navigator->isActive() || _velCtrlActive)
    {
        if (_rtkFixedNow || fixFrameLost)
        {
            _rtkUnfixedSinceMs = 0;              // 达标 / 断流暂挂：都不算"掉解"
            _rtkLossHoldMs = 0;                  // 解回来了：清"等了多久"的计时
        }
        else if (_rtkUnfixedSinceMs == 0)
        {
            _rtkUnfixedSinceMs = nowMs();
        }
        else if ((nowMs() - _rtkUnfixedSinceMs) >= _cfg.rtkLossStopMs)
        {
            // ============================================================
            // 【2026-12-17】掉固定不再直接判任务失败，改成和"断流"同一条路：
            // 置 _rtkHold → NavBridge 只发零速、不推进导航；解回到固定后由
            // updateRtkGuard 原地把位姿钉到差分、再清 _rtkHold，同一个任务从
            // 停下这一点接着跑（导航内部的剩余距离保留，不用服务端重发）。
            //
            // 为什么改：原来这里直接 abortTaskForRtkLoss → MR_FAILED 把整条
            // 路径报废。现场表现是"差分恢复了狗也不动"，服务端重发又被
            // "首点距本机 >3m" 拒掉（那一轮位姿在断流里跑飞了 6.4m），狗就
            // 一直站到收工。停着等最多损失几秒，报废整条路径的代价大得多。
            // 兜底：停满 [Rtk] LossAbortMs（默认 180s）还回不来才 FAILED ——
            // 那时基本只能人工介入，再等也没意义。
            // ============================================================
            if (!canHoldLoss)
            {
                // 停车通道不可用：退回"就地停车 + 中止任务"，等业务侧重发
                const QString why = QStringLiteral(
                    "差分定位解丢失（定位解状态 < %1，解状态帧 %2ms 前更新），就地停车中止任务")
                    .arg(_cfg.rtkFixMinState).arg(fixAge);
                _rtkUnfixedSinceMs = 0;
                abortTaskForRtkLoss(why);
                _report->update();
                return;
            }

            if (_rtkLossHoldMs == 0)
            {
                _rtkLossHoldMs = nowMs();
                if (!_rtkHold)
                {
                    _rtkHold = true;
                    _rtkHoldWhy = QStringLiteral("定位解不足（解状态帧 %1ms 前更新）").arg(fixAge);
                    qWarning().noquote()
                        << QStringLiteral("[Rtk] 定位解掉固定（解状态帧 %1ms 前更新，需定位解≥%2）"
                                          "→ 先停车等解恢复，恢复后自动继续当前任务；"
                                          "停满 %3s 仍不恢复才判失败")
                               .arg(fixAge).arg(_cfg.rtkFixMinState)
                               .arg(_cfg.rtkLossAbortMs / 1000);
                }
            }
            else if (_cfg.rtkLossAbortMs > 0
                     && (nowMs() - _rtkLossHoldMs) >= _cfg.rtkLossAbortMs)
            {
                const QString why = QStringLiteral(
                    "差分定位解丢失（定位解状态 < %1，已停 %2s 未恢复），就地停车中止任务")
                    .arg(_cfg.rtkFixMinState)
                    .arg((nowMs() - _rtkLossHoldMs) / 1000);
                _rtkUnfixedSinceMs = 0;
                _rtkLossHoldMs = 0;
                abortTaskForRtkLoss(why);
                _report->update();
                return;
            }
        }
    }
    else
    {
        _rtkUnfixedSinceMs = 0;                  // 空闲时不累计，只在跑任务时管
        _rtkLossHoldMs = 0;
    }

    // 硬失联判定：只有"狗状态包停推超过 Nav/DogSilenceLostMs"才取消任务。
    // 差分断流不算失联——那种情况只是暂时没有可信位姿，NavBridge 会停输出，
    // 等差分回来同一个任务从原地继续（取消任务等于把整条路径报废）。
    if (_linkLostSinceMs != 0 && !_dog->isConnected())
    {
        const qint64 now = nowMs();
        if (_nav->dogReallyLost(now))
        {
            const qint64 silence = (_st.ms > 0) ? (now - _st.ms) : (now - _linkLostSinceMs);
            _linkLostSinceMs = 0;
            _acquireTimer->stop();
            _controlAcquired = false;
            qWarning().noquote()
                << QStringLiteral("[Main] 机器狗确认失联：状态包中断 %1ms（超过硬失联容差），"
                                  "取消在跑任务并零速")
                       .arg(silence);
            if (_navigator->isActive())
                cancelActiveTask(DogProtocol::MR_FAILED, QStringLiteral("机器狗断连"));
            _nav->exitVelocityMode(false);
            _report->update();
        }
    }

    _nav->tick();
}

void MainController::abortTaskForRtkLoss(const QString &reason)
{
    qWarning().noquote() << QStringLiteral("[Main] 差分掉固定，中止在跑任务：%1").arg(reason);
    if (_navigator->isActive())
    {
        // 一条 MR_FAILED（原因原样带出去）：Navigator 的 finished 信号走
        // onNavFinished → publishTaskResult，这里不要再补发，否则同一 taskId 两条终态。
        _navigator->abortWithReason(reason);
    }
    if (_velCtrlActive)
    {
        // 速度直控没有 taskId：退出直控（零速且节拍不再续发摇杆量），单独回一条原因。
        _nav->exitVelocityMode(true);
        _report->publishFeedback(0, DogProtocol::MR_FAILED, reason);
    }
    _dog->sendZeroRemote();
    // 【2026-12-17 现场】差分速度也当场作废：位姿是按"差分速度积分"推进的，
    // 掉固定后这个速度就没人更新了，继续用它外推等于闭着眼往前走（那次
    // 4.5s 里按 1.45m/s 推出 6.4m 幻影位移，之后整张图都错）。
    _rkVelValid = false;
    _rkVelX = 0.0;
    _rkVelY = 0.0;
    // 必须一起清停车通道：不清的话 NavBridge 会一直只发零速，下一条任务也走不动
    _rtkHold = false;
    _rtkHoldWhy.clear();
    qInfo().noquote()
        << QStringLiteral("[Main] 已停车（定位解持续不达标，已超过 %1s 等待上限），任务按失败处理，需重新下发")
               .arg(_cfg.rtkLossAbortMs / 1000);
}

void MainController::updateNavigatorFromCache()
{
    _nav->stepFromCache();
}

void MainController::enterVelocityMode()
{
    _nav->enterVelocityMode();
}

void MainController::exitVelocityMode(bool sendZero)
{
    _nav->exitVelocityMode(sendZero);
}

void MainController::cancelActiveTask(DogProtocol::MoveResult result, const QString &reason)
{
    const quint32 taskId = _navigator->taskId();
    _navigator->cancel();
    _dog->sendZeroRemote();
    _report->publishFeedback(taskId, result, reason);
}
