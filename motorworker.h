#ifndef MOTORWORKER_H
#define MOTORWORKER_H

#include <QObject>
#include <QTimer>
#include <QVector>
#include <atomic>
#include <memory>

class MotorController;

/*
 * MotorWorker 是主窗口和 MotorController 之间的异步边界。
 *
 * 它把运动控制相关的阻塞操作放进工作线程：
 * - 连接/断开控制器；
 * - 六轴运动命令；
 * - 定时读取位置、速度、运行/回零状态；
 * - 把底层错误转换成 UI 信号。
 *
 * MainWindow 只负责参数校验和按钮状态，不直接调用 MCC6 DLL。
 */
class MotorWorker : public QObject
{
    Q_OBJECT

public:
    explicit MotorWorker(QObject* parent = nullptr);
    ~MotorWorker() override;

public slots:
    void initialize();
    void shutdown();

    void connectSerial(quint8 comPort);
    void connectNetwork(const QString& ip, qint32 port);
    void disconnectController();

    void absMove(quint8 axisId, float pos, float vel, float acc);
    void relMove(quint8 axisId, float dist, float vel, float acc);
    void moveAtSpeed(quint8 axisId, float vel, float acc);
    void absMoveAndWait(quint8 axisId,
                        float pos,
                        float vel,
                        float acc,
                        float tolerance,
                        int timeoutMs);
    void moveAndWait(quint8 axisId,
                     bool relativeMove,
                     float targetOrDistance,
                     float expectedTarget,
                     float vel,
                     float acc,
                     float tolerance,
                     int timeoutMs);

    void stopAxis(quint8 axisId, float dec);
    void emergencyStopAxis(quint8 axisId);
    void pauseAxis(quint8 axisId);
    void restartAxis(quint8 axisId);

    void seekZero(quint8 axisId, float vel, float acc);
    void cancelSeekZero(quint8 axisId);
    // 联动采集专用：实时确认归零状态；未归零时自动索零，并等待状态、停止和零位同时满足。
    void ensureAxisHomed(quint8 axisId, float vel, float acc, int timeoutMs);

    void startPolling(int intervalMs = 200);
    void stopPolling();
    // 一次读取六轴快照，并作为同一帧状态统一推给 UI。
    void pollStatusOnce();

signals:
    void connectedChanged(bool connected);
    void statusUpdated(QVector<float> pos,
                       QVector<float> actualPos,
                       QVector<float> spd,
                       QVector<qint32> runningStates,
                       QVector<quint32> homeState);
    void operationFinished(const QString& opName, bool ok, const QString& message);
    void axisSettled(quint8 axisId,
                     float targetPos,
                     bool ok,
                     float commandPos,
                     float actualPos,
                     qint32 runningState,
                     float speed,
                     qint64 settledTimestampMs,
                     const QString& message);
    void axisHomed(quint8 axisId,
                   bool ok,
                   quint32 homeState,
                   const QString& message);
    void errorOccurred(const QString& title, const QString& message);

private:
    void emitUiError(const QString& title, const QString& message);
    // 把底层失败统一折叠成 UI 可以直接展示的错误路径。
    void notifyIfFailed(const QString& opName, bool ok, const QString& fallbackMessage);

private:
    std::unique_ptr<MotorController> m_controller;
    QTimer* m_pollTimer = nullptr;
    std::atomic_bool m_homeWaitCancelled{false};
    int m_consecutivePollFailures = 0;
};

#endif // MOTORWORKER_H
