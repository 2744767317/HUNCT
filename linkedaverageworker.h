#pragma once

#include <QByteArray>
#include <QMutex>
#include <QObject>
#include <QQueue>
#include <QString>

#include <vector>

// 联动采集逐角度平均工作对象。
// MainWindow 只负责筛选电机到位后的有效帧；本对象在独立线程中完成
// float32 累加和 uint16 输出，不阻塞探测器预览与电机调度。
class LinkedAverageWorker : public QObject
{
    Q_OBJECT

public:
    explicit LinkedAverageWorker(QObject* parent = nullptr);

    // 这些入口可由 UI 线程直接调用，内部只做参数检查、浅拷贝入队和状态切换。
    bool beginSession(quint64 sessionId, int framesPerProjection);
    bool beginContinuousSession(quint64 sessionId,
                                const QString& sessionDir,
                                int frameCount);
    bool enqueueFrame(quint64 sessionId,
                      const QString& sessionDir,
                      int sequenceNo,
                      int sampleIndex,
                      int sampleCount,
                      const QByteArray& image,
                      int width,
                      int height,
                      int bytesPerPixel,
                      int detectorFrameNo,
                      qint64 arrivalTimestampMs,
                      QString* error = nullptr);
    void endSession(quint64 sessionId);
    void endContinuousSession(quint64 sessionId);
    void cancelSession(quint64 sessionId);
    int pendingFrameCount() const;

public slots:
    // 与 DetectorWorker::continuousFrameReady 采用 DirectConnection，只负责有界入队。
    void enqueueContinuousFrame(const QByteArray& image,
                                int imageSize,
                                int frameNo,
                                int width,
                                int height,
                                int bytesPerPixel);
    void flushPendingFrames();

signals:
    // averagedImage 始终是与探测器原始方向一致的 uint16 缓冲区。
    void averageReady(quint64 sessionId,
                      const QString& sessionDir,
                      int sequenceNo,
                      const QByteArray& averagedImage,
                      int width,
                      int height,
                      int bytesPerPixel);
    void projectionAveraged(quint64 sessionId,
                            int sequenceNo,
                            int detectorFrameNo,
                            qint64 arrivalTimestampMs);
    void processingFailed(quint64 sessionId, const QString& message);
    void sessionDrained(quint64 sessionId);
    void queueDepthChanged(int pending);
    void continuousFrameAccepted(int accepted, int frameCount);
    // 普通连续采集的指定帧数全部成功入队后，立即通知探测器停止出图。
    void continuousFrameLimitReached(int frameCount);
    void continuousFrameRejected(quint64 sessionId, const QString& message);

private:
    struct PendingFrame
    {
        quint64 sessionId = 0;
        QString sessionDir;
        int sequenceNo = 0;
        int sampleIndex = 0;
        int sampleCount = 0;
        QByteArray image;
        int width = 0;
        int height = 0;
        int bytesPerPixel = 0;
        int detectorFrameNo = -1;
        qint64 arrivalTimestampMs = 0;
    };

    void processQueuedFrames();
    bool accumulateFrame(const PendingFrame& frame, QString* error);
    void resetAccumulator();

    static constexpr int kMaxPendingFrames = 8;
    mutable QMutex m_mutex;
    QQueue<PendingFrame> m_pendingFrames;
    bool m_drainScheduled = false;
    bool m_processing = false;
    bool m_accepting = false;
    bool m_endRequested = false;
    quint64 m_sessionId = 0;
    int m_framesPerProjection = 0;
    bool m_continuousSession = false;
    QString m_continuousSessionDir;
    int m_continuousNextSampleIndex = 1;

    int m_currentSequenceNo = 0;
    int m_nextSampleIndex = 1;
    int m_accumulatorWidth = 0;
    int m_accumulatorHeight = 0;
    std::vector<float> m_accumulator;
};
