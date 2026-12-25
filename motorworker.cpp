#include "MotorWorker.h"
#include "MotorController.h"

#include <QDebug>
#include <QCoreApplication>
#include <QDateTime>
#include <QEventLoop>
#include <QElapsedTimer>
#include <QThread>
#include <QtGlobal>

#include <cmath>

namespace
{
constexpr float kHomePositionTolerance = 0.05f;
constexpr int kMaxConsecutivePollFailures = 3;
}

MotorWorker::MotorWorker(QObject* parent)
    : QObject(parent)
{
}

MotorWorker::~MotorWorker()
{
    shutdown();
}

void MotorWorker::initialize()
{
    if (!m_controller) {
        /* controller 和轮询定时器都在 worker 线程内创建，避免跨线程 QObject 归属问题。 */
        m_controller = std::make_unique<MotorController>();
    }

    if (!m_pollTimer) {
        m_pollTimer = new QTimer(this);
        m_pollTimer->setTimerType(Qt::CoarseTimer);

        connect(m_pollTimer, &QTimer::timeout,
                this, &MotorWorker::pollStatusOnce);
    }

    qInfo() << "[MotorWorker] initialized, thread =" << QThread::currentThread();
}

void MotorWorker::shutdown()
{
    /*
     * Worker 线程退出前统一停止轮询并断开控制器。
     * 这能避免定时器超时事件在控制器销毁后继续访问空指针。
     */
    if (m_pollTimer && m_pollTimer->isActive()) {
        m_pollTimer->stop();
        qInfo() << "[MotorWorker] polling stopped in shutdown";
    }

    if (m_controller) {
        m_controller->disconnectController();
        m_controller.reset();
    }
    m_consecutivePollFailures = 0;

    qInfo() << "[MotorWorker] shutdown";
}

void MotorWorker::emitUiError(const QString& title, const QString& message)
{
    emit errorOccurred(title, message);
}

void MotorWorker::notifyIfFailed(const QString& opName, bool ok, const QString& fallbackMessage)
{
    if (ok) {
        return;
    }

    /* 如果 DLL 已经给了更细的错误文本，优先直接透传给界面。 */
    QString detail = fallbackMessage;
    if (m_controller) {
        const QString lastErr = m_controller->lastError();
        if (!lastErr.isEmpty()) {
            detail = lastErr;
        }
    }

    emitUiError(opName, detail);
}

void MotorWorker::connectSerial(quint8 comPort)
{
    if (!m_controller) {
        initialize();
    }

    /* 连接成功后立即开始轮询，让 UI 尽快拿到第一帧真实轴状态。 */
    qInfo() << "[MotorWorker] connectSerial, COM =" << comPort;
    const bool ok = m_controller->connectSerial(comPort);

    if (ok) {
        m_consecutivePollFailures = 0;
        startPolling();
        pollStatusOnce();
    } else {
        stopPolling();
    }

    emit connectedChanged(ok);
    emit operationFinished("connectSerial", ok,
                           ok ? QString("Connected to COM%1.").arg(comPort)
                              : QString("Failed to connect to COM%1.").arg(comPort));

    notifyIfFailed("Motor Connection Error",
                   ok,
                   QString("Failed to connect to COM%1.").arg(comPort));
}

void MotorWorker::connectNetwork(const QString& ip, qint32 port)
{
    if (!m_controller) {
        initialize();
    }

    /* 网络路径与串口路径保持同构，方便后续界面无缝切换。 */
    qInfo() << "[MotorWorker] connectNetwork, ip =" << ip << ", port =" << port;
    const bool ok = m_controller->connectNetwork(ip, port);

    if (ok) {
        m_consecutivePollFailures = 0;
        startPolling();
        pollStatusOnce();
    } else {
        stopPolling();
    }

    emit connectedChanged(ok);
    emit operationFinished("connectNetwork", ok,
                           ok ? QString("Connected to %1:%2.").arg(ip).arg(port)
                              : QString("Failed to connect to %1:%2.").arg(ip).arg(port));

    notifyIfFailed("Motor Connection Error",
                   ok,
                   QString("Failed to connect to %1:%2.").arg(ip).arg(port));
}

void MotorWorker::disconnectController()
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] disconnectController ignored: controller is null";
        return;
    }

    stopPolling();

    qInfo() << "[MotorWorker] disconnectController";
    const bool ok = m_controller->disconnectController();

    emit connectedChanged(false);
    emit operationFinished("disconnectController", ok,
                           ok ? "Disconnected."
                              : "Failed to disconnect controller.");

    notifyIfFailed("Motor Disconnection Error",
                   ok,
                   "Failed to disconnect controller.");
}

void MotorWorker::absMove(quint8 axisId, float pos, float vel, float acc)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] absMove ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    const bool ok = m_controller->absMove(axisId, pos, vel, acc);

    emit operationFinished("absMove", ok,
                           ok ? QString("Axis %1 absolute move succeeded.").arg(axisId)
                              : QString("Axis %1 absolute move failed.").arg(axisId));

    notifyIfFailed("Motor Move Error",
                   ok,
                   QString("Axis %1 absolute move failed.").arg(axisId));
}

void MotorWorker::relMove(quint8 axisId, float dist, float vel, float acc)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] relMove ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    const bool ok = m_controller->relMove(axisId, dist, vel, acc);

    emit operationFinished("relMove", ok,
                           ok ? QString("Axis %1 relative move succeeded.").arg(axisId)
                              : QString("Axis %1 relative move failed.").arg(axisId));

    notifyIfFailed("Motor Move Error",
                   ok,
                   QString("Axis %1 relative move failed.").arg(axisId));
}

void MotorWorker::moveAtSpeed(quint8 axisId, float vel, float acc)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] moveAtSpeed ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    const bool ok = m_controller->moveAtSpeed(axisId, vel, acc);

    emit operationFinished("moveAtSpeed", ok,
                           ok ? QString("Axis %1 move-at-speed succeeded.").arg(axisId)
                              : QString("Axis %1 move-at-speed failed.").arg(axisId));

    notifyIfFailed("Motor Move Error",
                   ok,
                   QString("Axis %1 move-at-speed failed.").arg(axisId));
}

void MotorWorker::absMoveAndWait(quint8 axisId,
                                 float pos,
                                 float vel,
                                 float acc,
                                 float tolerance,
                                 int timeoutMs)
{
    moveAndWait(axisId, false, pos, pos, vel, acc, tolerance, timeoutMs);
}

void MotorWorker::moveAndWait(quint8 axisId,
                              bool relativeMove,
                              float targetOrDistance,
                              float expectedTarget,
                              float vel,
                              float acc,
                              float tolerance,
                              int timeoutMs)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] moveAndWait ignored: controller is null";
        const QString msg = "Motor controller is not initialized.";
        emitUiError("Motor Error", msg);
        emit axisSettled(axisId,
                         expectedTarget,
                         false,
                         0.0f,
                         0.0f,
                         0,
                         0.0f,
                         QDateTime::currentMSecsSinceEpoch(),
                         msg);
        return;
    }

    qInfo() << "[MotorWorker] moveAndWait:"
            << "axis =" << axisId
            << "relativeMove =" << relativeMove
            << "targetOrDistance =" << targetOrDistance
            << "expectedTarget =" << expectedTarget
            << "vel =" << vel
            << "acc =" << acc
            << "tolerance =" << tolerance
            << "timeoutMs =" << timeoutMs;

    const bool moveOk = relativeMove
        ? m_controller->relMove(axisId, targetOrDistance, vel, acc)
        : m_controller->absMove(axisId, targetOrDistance, vel, acc);

    if (!moveOk) {
        QString msg = m_controller->lastError();
        if (msg.isEmpty()) {
            msg = relativeMove
                ? QString("Axis %1 relative move failed.").arg(axisId)
                : QString("Axis %1 absolute move failed.").arg(axisId);
        }
        emit operationFinished("moveAndWait", false, msg);
        notifyIfFailed("Motor Move Error", false, msg);
        emit axisSettled(axisId,
                         expectedTarget,
                         false,
                         0.0f,
                         0.0f,
                         0,
                         0.0f,
                         QDateTime::currentMSecsSinceEpoch(),
                         msg);
        return;
    }

    QElapsedTimer timer;
    timer.start();

    float lastCommand = 0.0f;
    float lastActual = 0.0f;
    float lastSpeed = 0.0f;
    qint32 lastRunningState = 0;
    int stableStoppedSamples = 0;
    QString lastError;
    const int effectiveTimeoutMs = qMax(timeoutMs, 100);
    const float effectiveTolerance = qMax(tolerance, 0.0f);
    const float stoppedSpeedTolerance = qMax(effectiveTolerance, 0.001f);

    while (timer.elapsed() <= effectiveTimeoutMs) {
        QVector<float> commandPos;
        if (!m_controller->getAxisPos(MotorController::kAllAxis, commandPos) ||
            axisId >= commandPos.size()) {
            lastError = m_controller->lastError();
            if (lastError.isEmpty()) {
                lastError = QString("Axis %1 command position is unavailable.").arg(axisId);
            }
            break;
        }
        lastCommand = commandPos.at(axisId);

        QVector<float> actualPos;
        if (!m_controller->getAxisActualPos(MotorController::kAllAxis, actualPos) ||
            axisId >= actualPos.size()) {
            lastError = m_controller->lastError();
            if (lastError.isEmpty()) {
                lastError = QString("Axis %1 actual position is unavailable.").arg(axisId);
            }
            break;
        }

        lastActual = actualPos.at(axisId);

        QVector<float> spd;
        if (!m_controller->getAxisSpd(MotorController::kAllAxis, spd) ||
            axisId >= spd.size()) {
            lastError = m_controller->lastError();
            if (lastError.isEmpty()) {
                lastError = QString("Axis %1 speed is unavailable.").arg(axisId);
            }
            break;
        }
        lastSpeed = spd.at(axisId);

        QVector<qint32> runningStates;
        if (!m_controller->getAxisRunningStates(runningStates)) {
            lastError = m_controller->lastError();
            break;
        }

        lastRunningState = axisId < runningStates.size() ? runningStates.at(axisId) : 0;
        const bool running = lastRunningState != 0;
        const float commandError = std::fabs(lastCommand - expectedTarget);
        const float actualError = std::fabs(lastActual - expectedTarget);
        const bool commandReached = commandError <= effectiveTolerance;
        const bool actualReached = actualError <= effectiveTolerance;
        const bool speedStopped = std::fabs(lastSpeed) <= stoppedSpeedTolerance;

        if (!running && commandReached && speedStopped) {
            ++stableStoppedSamples;
        } else {
            stableStoppedSamples = 0;
        }

        // 必须连续三次确认 running=0、速度为零且指令位置到位，
        // 防止控制器刚报到位或机械仍在衰减时立即触发探测器曝光。
        if (stableStoppedSamples >= 3 && (actualReached || commandReached)) {
            const QString msg = QString("Axis %1 settled. target=%2, command=%3, actual=%4, running=%5, speed=%6.")
                                    .arg(axisId)
                                    .arg(QString::number(expectedTarget, 'f', 3))
                                    .arg(QString::number(lastCommand, 'f', 3))
                                    .arg(QString::number(lastActual, 'f', 3))
                                    .arg(lastRunningState)
                                    .arg(QString::number(lastSpeed, 'f', 3));
            emit operationFinished("moveAndWait", true, msg);
            const qint64 settledTimestampMs = QDateTime::currentMSecsSinceEpoch();
            emit axisSettled(axisId, expectedTarget, true,
                             lastCommand, lastActual, lastRunningState, lastSpeed,
                             settledTimestampMs, msg);
            pollStatusOnce();
            return;
        }

        QThread::msleep(20);
    }

    if (lastError.isEmpty()) {
        lastError = QString("Axis %1 settle timeout. target=%2, command=%3, actual=%4, running=%5, speed=%6, tolerance=%7")
                        .arg(axisId)
                        .arg(QString::number(expectedTarget, 'f', 3))
                        .arg(QString::number(lastCommand, 'f', 3))
                        .arg(QString::number(lastActual, 'f', 3))
                        .arg(lastRunningState)
                        .arg(QString::number(lastSpeed, 'f', 3))
                        .arg(QString::number(effectiveTolerance, 'f', 4));
    }

    m_controller->stopAxis(axisId, acc);
    emit operationFinished("moveAndWait", false, lastError);
    emitUiError("Motor Move Error", lastError);
    emit axisSettled(axisId, expectedTarget, false,
                     lastCommand, lastActual, lastRunningState, lastSpeed,
                     QDateTime::currentMSecsSinceEpoch(), lastError);
    pollStatusOnce();
}

void MotorWorker::stopAxis(quint8 axisId, float dec)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] stopAxis ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    const bool ok = m_controller->stopAxis(axisId, dec);

    emit operationFinished("stopAxis", ok,
                           ok ? QString("Axis %1 stop succeeded.").arg(axisId)
                              : QString("Axis %1 stop failed.").arg(axisId));

    notifyIfFailed("Motor Stop Error",
                   ok,
                   QString("Axis %1 stop failed.").arg(axisId));
}

void MotorWorker::emergencyStopAxis(quint8 axisId)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] emergencyStopAxis ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    const bool ok = m_controller->emergencyStopAxis(axisId);

    emit operationFinished("emergencyStopAxis", ok,
                           ok ? QString("Axis %1 emergency stop succeeded.").arg(axisId)
                              : QString("Axis %1 emergency stop failed.").arg(axisId));

    notifyIfFailed("Motor Emergency Stop Error",
                   ok,
                   QString("Axis %1 emergency stop failed.").arg(axisId));
}

void MotorWorker::pauseAxis(quint8 axisId)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] pauseAxis ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    const bool ok = m_controller->pauseAxis(axisId);

    emit operationFinished("pauseAxis", ok,
                           ok ? QString("Axis %1 pause succeeded.").arg(axisId)
                              : QString("Axis %1 pause failed.").arg(axisId));

    notifyIfFailed("Motor Pause Error",
                   ok,
                   QString("Axis %1 pause failed.").arg(axisId));
}

void MotorWorker::restartAxis(quint8 axisId)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] restartAxis ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    const bool ok = m_controller->restartAxis(axisId);

    emit operationFinished("restartAxis", ok,
                           ok ? QString("Axis %1 restart succeeded.").arg(axisId)
                              : QString("Axis %1 restart failed.").arg(axisId));

    notifyIfFailed("Motor Restart Error",
                   ok,
                   QString("Axis %1 restart failed.").arg(axisId));
}

void MotorWorker::seekZero(quint8 axisId, float vel, float acc)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] seekZero ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    const bool ok = m_controller->seekZero(axisId, vel, acc);

    emit operationFinished("seekZero", ok,
                           ok ? QString("Axis %1 seek-zero succeeded.").arg(axisId)
                              : QString("Axis %1 seek-zero failed.").arg(axisId));

    notifyIfFailed("Motor Homing Error",
                   ok,
                   QString("Axis %1 seek-zero failed.").arg(axisId));
}

void MotorWorker::cancelSeekZero(quint8 axisId)
{
    if (!m_controller) {
        qWarning() << "[MotorWorker] cancelSeekZero ignored: controller is null";
        emitUiError("Motor Error", "Motor controller is not initialized.");
        return;
    }

    m_homeWaitCancelled.store(true, std::memory_order_relaxed);
    const bool ok = m_controller->cancelSeekZero(axisId);

    emit operationFinished("cancelSeekZero", ok,
                           ok ? QString("Axis %1 cancel seek-zero succeeded.").arg(axisId)
                              : QString("Axis %1 cancel seek-zero failed.").arg(axisId));

    notifyIfFailed("Motor Homing Error",
                   ok,
                   QString("Axis %1 cancel seek-zero failed.").arg(axisId));
}

void MotorWorker::ensureAxisHomed(quint8 axisId, float vel, float acc, int timeoutMs)
{
    if (!m_controller) {
        const QString msg = QStringLiteral("电机控制器未初始化。");
        emit axisHomed(axisId, false, 0U, msg);
        return;
    }

    auto readAxisSnapshot = [this, axisId](quint32* homeState,
                                            qint32* runningState,
                                            float* commandPosition,
                                            float* actualPosition,
                                            QString* error) {
        QVector<quint32> homeStates;
        QVector<qint32> runningStates;
        QVector<float> commandPositions;
        QVector<float> actualPositions;
        if (!m_controller->getHomeState(homeStates) ||
            !m_controller->getAxisRunningStates(runningStates) ||
            !m_controller->getAxisPos(MotorController::kAllAxis, commandPositions) ||
            !m_controller->getAxisActualPos(MotorController::kAllAxis, actualPositions) ||
            axisId >= homeStates.size() ||
            axisId >= runningStates.size() ||
            axisId >= commandPositions.size() ||
            axisId >= actualPositions.size()) {
            if (error) {
                *error = m_controller->lastError();
                if (error->isEmpty()) {
                    *error = QStringLiteral("无法读取 Z 轴归零状态。");
                }
            }
            return false;
        }

        *homeState = homeStates.at(axisId);
        *runningState = runningStates.at(axisId);
        *commandPosition = commandPositions.at(axisId);
        *actualPosition = actualPositions.at(axisId);
        return true;
    };

    quint32 homeState = 0U;
    qint32 runningState = 0;
    float commandPosition = 0.0f;
    float actualPosition = 0.0f;
    QString error;
    if (!readAxisSnapshot(&homeState, &runningState, &commandPosition, &actualPosition, &error)) {
        emit axisHomed(axisId, false, homeState, error);
        return;
    }

    const auto homeConfirmed = [&]() {
        return runningState == 0 &&
               std::fabs(commandPosition) <= kHomePositionTolerance &&
               std::fabs(actualPosition) <= kHomePositionTolerance;
    };

    if (homeConfirmed()) {
        const QString msg = QStringLiteral("Z 轴已归零，位置=%1。")
                                .arg(QString::number(actualPosition, 'f', 3));
        qInfo() << "[MotorWorker] ensureAxisHomed: already homed,"
                << "axis =" << axisId
                << ", homeState =" << QString::number(homeState, 16)
                << ", command =" << commandPosition
                << ", actual =" << actualPosition;
        emit axisHomed(axisId, true, homeState, msg);
        pollStatusOnce();
        return;
    }

    qInfo() << "[MotorWorker] ensureAxisHomed: starting seek-zero,"
            << "axis =" << axisId
            << ", homeState =" << QString::number(homeState, 16)
            << ", command =" << commandPosition
            << ", actual =" << actualPosition;
    m_homeWaitCancelled.store(false, std::memory_order_relaxed);
    if (!m_controller->seekZero(axisId, vel, acc)) {
        QString msg = m_controller->lastError();
        if (msg.isEmpty()) {
            msg = QStringLiteral("Z 轴索零命令执行失败。");
        }
        emit axisHomed(axisId, false, homeState, msg);
        return;
    }

    QElapsedTimer timer;
    timer.start();
    const int effectiveTimeoutMs = qMax(timeoutMs, 1000);
    while (timer.elapsed() <= effectiveTimeoutMs) {
        QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
        if (m_homeWaitCancelled.load(std::memory_order_relaxed)) {
            error = QStringLiteral("Z 轴索零已取消。");
            break;
        }

        error.clear();
        if (!readAxisSnapshot(&homeState, &runningState, &commandPosition, &actualPosition, &error)) {
            break;
        }

        if (homeConfirmed()) {
            const QString msg = QStringLiteral("Z 轴索零完成，位置=%1。")
                                    .arg(QString::number(actualPosition, 'f', 3));
            qInfo() << "[MotorWorker] ensureAxisHomed: completed,"
                    << "axis =" << axisId
                    << ", homeState =" << QString::number(homeState, 16)
                    << ", command =" << commandPosition
                    << ", actual =" << actualPosition;
            emit operationFinished(QStringLiteral("ensureAxisHomed"), true, msg);
            emit axisHomed(axisId, true, homeState, msg);
            pollStatusOnce();
            return;
        }
        QThread::msleep(50);
    }

    m_controller->cancelSeekZero(axisId);
    if (error.isEmpty()) {
        error = QStringLiteral("Z 轴索零等待超时：状态=0x%1，指令位置=%2，实际位置=%3，运行状态=%4。")
                    .arg(homeState, 8, 16, QLatin1Char('0'))
                    .arg(QString::number(commandPosition, 'f', 3))
                    .arg(QString::number(actualPosition, 'f', 3))
                    .arg(runningState);
    }
    qWarning() << "[MotorWorker] ensureAxisHomed failed:" << error;
    emit operationFinished(QStringLiteral("ensureAxisHomed"), false, error);
    emit axisHomed(axisId, false, homeState, error);
    pollStatusOnce();
}

void MotorWorker::startPolling(int intervalMs)
{
    /*
     * 状态轮询由 worker 自己的 QTimer 驱动。
     * 定时器属于 worker 线程，因此所有 DLL 查询都在同一线程内串行执行。
     */
    if (!m_controller) {
        initialize();
    }

    if (!m_pollTimer) {
        qWarning() << "[MotorWorker] startPolling ignored: timer is null";
        return;
    }

    if (intervalMs < 50) {
        intervalMs = 50;
    }

    m_pollTimer->start(intervalMs);
    qInfo() << "[MotorWorker] polling started, interval =" << intervalMs << "ms";
}

void MotorWorker::stopPolling()
{
    if (m_pollTimer && m_pollTimer->isActive()) {
        m_pollTimer->stop();
        qInfo() << "[MotorWorker] polling stopped";
    }
}

void MotorWorker::pollStatusOnce()
{
    if (!m_controller || !m_controller->isConnected()) {
        return;
    }

    /* 一次读取六轴整帧状态，避免界面标签在不同轮询周期内出现前后不一致。 */
    QVector<float> pos;
    QVector<float> actualPos;
    QVector<float> spd;
    QVector<qint32> runningStates;
    QVector<quint32> homeState;

    const bool ok1 = m_controller->getAxisPos(MotorController::kAllAxis, pos);
    const bool ok2 = m_controller->getAxisActualPos(MotorController::kAllAxis, actualPos);
    const bool ok3 = m_controller->getAxisSpd(MotorController::kAllAxis, spd);
    const bool ok4 = m_controller->getAxisRunningStates(runningStates);
    const bool ok5 = m_controller->getHomeState(homeState);

    if (ok1 && ok2 && ok3 && ok4 && ok5) {
        m_consecutivePollFailures = 0;
        // 只有整组状态都读成功才发给 UI，避免界面显示半旧半新的轴状态。
        emit statusUpdated(pos, actualPos, spd, runningStates, homeState);
        return;
    }

    ++m_consecutivePollFailures;
    qWarning() << "[MotorWorker] pollStatusOnce failed"
               << m_consecutivePollFailures << "/" << kMaxConsecutivePollFailures;

    if (m_consecutivePollFailures >= kMaxConsecutivePollFailures) {
        stopPolling();
        const QString detail = m_controller->lastError().isEmpty()
                                   ? QStringLiteral("电机状态连续读取失败，连接已关闭，请检查链路后重连。")
                                   : m_controller->lastError();
        m_controller->disconnectController();
        emit connectedChanged(false);
        emit operationFinished(QStringLiteral("connectionLost"), false, detail);
        emitUiError(QStringLiteral("Motor Connection Error"), detail);
        m_consecutivePollFailures = 0;
    }
}
