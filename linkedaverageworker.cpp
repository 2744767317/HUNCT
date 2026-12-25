#include "linkedaverageworker.h"

#include <QMetaObject>
#include <QMutexLocker>
#include <QtGlobal>

#include <algorithm>
#include <cstring>
#include <limits>
#include <utility>

LinkedAverageWorker::LinkedAverageWorker(QObject* parent)
    : QObject(parent)
{
}

bool LinkedAverageWorker::beginSession(quint64 sessionId, int framesPerProjection)
{
    if (sessionId == 0 || framesPerProjection <= 0) {
        return false;
    }

    QMutexLocker locker(&m_mutex);
    if (m_accepting || m_processing || !m_pendingFrames.isEmpty() ||
        !m_accumulator.empty()) {
        return false;
    }

    m_sessionId = sessionId;
    m_framesPerProjection = framesPerProjection;
    m_accepting = true;
    m_endRequested = false;
    m_drainScheduled = false;
    m_continuousSession = false;
    m_continuousSessionDir.clear();
    m_continuousNextSampleIndex = 1;
    resetAccumulator();
    return true;
}

bool LinkedAverageWorker::beginContinuousSession(quint64 sessionId,
                                                 const QString& sessionDir,
                                                 int frameCount)
{
    if (sessionDir.trimmed().isEmpty() || !beginSession(sessionId, frameCount)) {
        return false;
    }

    QMutexLocker locker(&m_mutex);
    m_continuousSession = true;
    m_continuousSessionDir = sessionDir;
    m_continuousNextSampleIndex = 1;
    return true;
}

bool LinkedAverageWorker::enqueueFrame(quint64 sessionId,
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
                                       QString* error)
{
    const qint64 pixelCount = static_cast<qint64>(width) * height;
    const qint64 expectedBytes = pixelCount * bytesPerPixel;
    if (sessionId == 0 || sessionDir.trimmed().isEmpty() || sequenceNo <= 0 ||
        sampleIndex <= 0 || sampleCount <= 0 || sampleIndex > sampleCount ||
        width <= 0 || height <= 0 || bytesPerPixel != 2 ||
        pixelCount <= 0 || expectedBytes > image.size()) {
        if (error) {
            *error = QStringLiteral("联动平均帧参数无效: sequence=%1, sample=%2/%3, size=%4x%5x%6, bytes=%7")
                         .arg(sequenceNo)
                         .arg(sampleIndex)
                         .arg(sampleCount)
                         .arg(width)
                         .arg(height)
                         .arg(bytesPerPixel)
                         .arg(image.size());
        }
        return false;
    }

    PendingFrame frame;
    frame.sessionId = sessionId;
    frame.sessionDir = sessionDir;
    frame.sequenceNo = sequenceNo;
    frame.sampleIndex = sampleIndex;
    frame.sampleCount = sampleCount;
    frame.image = image;
    frame.width = width;
    frame.height = height;
    frame.bytesPerPixel = bytesPerPixel;
    frame.detectorFrameNo = detectorFrameNo;
    frame.arrivalTimestampMs = arrivalTimestampMs;

    bool scheduleDrain = false;
    int pending = 0;
    {
        QMutexLocker locker(&m_mutex);
        if (!m_accepting || sessionId != m_sessionId ||
            sampleCount != m_framesPerProjection) {
            if (error) {
                *error = QStringLiteral("联动平均会话已结束或平均张数发生变化。");
            }
            return false;
        }
        if (m_pendingFrames.size() >= kMaxPendingFrames) {
            if (error) {
                *error = QStringLiteral("联动平均队列已满（%1 张），处理速度低于出图速度。")
                             .arg(kMaxPendingFrames);
            }
            return false;
        }

        m_pendingFrames.enqueue(std::move(frame));
        pending = m_pendingFrames.size();
        if (!m_drainScheduled) {
            m_drainScheduled = true;
            scheduleDrain = true;
        }
    }

    emit queueDepthChanged(pending);
    if (scheduleDrain) {
        QMetaObject::invokeMethod(this,
                                  &LinkedAverageWorker::processQueuedFrames,
                                  Qt::QueuedConnection);
    }
    return true;
}

void LinkedAverageWorker::endSession(quint64 sessionId)
{
    bool scheduleDrain = false;
    {
        QMutexLocker locker(&m_mutex);
        if (sessionId == 0 || sessionId != m_sessionId) {
            return;
        }
        m_accepting = false;
        m_endRequested = true;
        if (!m_drainScheduled) {
            m_drainScheduled = true;
            scheduleDrain = true;
        }
    }

    if (scheduleDrain) {
        QMetaObject::invokeMethod(this,
                                  &LinkedAverageWorker::processQueuedFrames,
                                  Qt::QueuedConnection);
    }
}

void LinkedAverageWorker::endContinuousSession(quint64 sessionId)
{
    {
        QMutexLocker locker(&m_mutex);
        if (!m_continuousSession || sessionId != m_sessionId) {
            return;
        }
        m_continuousSession = false;
    }
    endSession(sessionId);
}

void LinkedAverageWorker::cancelSession(quint64 sessionId)
{
    bool scheduleDrain = false;
    {
        QMutexLocker locker(&m_mutex);
        if (sessionId == 0 || sessionId != m_sessionId) {
            return;
        }
        m_accepting = false;
        m_endRequested = true;
        m_pendingFrames.clear();
        if (!m_drainScheduled) {
            m_drainScheduled = true;
            scheduleDrain = true;
        }
    }

    if (scheduleDrain) {
        QMetaObject::invokeMethod(this,
                                  &LinkedAverageWorker::processQueuedFrames,
                                  Qt::QueuedConnection);
    }
}

int LinkedAverageWorker::pendingFrameCount() const
{
    QMutexLocker locker(&m_mutex);
    return m_pendingFrames.size();
}

void LinkedAverageWorker::enqueueContinuousFrame(const QByteArray& image,
                                                 int imageSize,
                                                 int frameNo,
                                                 int width,
                                                 int height,
                                                 int bytesPerPixel)
{
    Q_UNUSED(imageSize);

    quint64 sessionId = 0;
    QString sessionDir;
    int sampleIndex = 0;
    int sampleCount = 0;
    bool limitReached = false;
    {
        QMutexLocker locker(&m_mutex);
        if (!m_continuousSession || !m_accepting ||
            m_continuousNextSampleIndex > m_framesPerProjection) {
            return;
        }
        sessionId = m_sessionId;
        sessionDir = m_continuousSessionDir;
        sampleIndex = m_continuousNextSampleIndex++;
        sampleCount = m_framesPerProjection;
        limitReached = sampleIndex == sampleCount;
        if (limitReached) {
            m_continuousSession = false;
        }
    }

    QString error;
    if (!enqueueFrame(sessionId,
                      sessionDir,
                      1,
                      sampleIndex,
                      sampleCount,
                      image,
                      width,
                      height,
                      bytesPerPixel,
                      frameNo,
                      0,
                      &error)) {
        cancelSession(sessionId);
        emit continuousFrameRejected(sessionId, error);
        emit processingFailed(sessionId, error);
        return;
    }

    emit continuousFrameAccepted(sampleIndex, sampleCount);
    if (limitReached) {
        endSession(sessionId);
        emit continuousFrameLimitReached(sampleCount);
    }
}

void LinkedAverageWorker::flushPendingFrames()
{
    processQueuedFrames();
}

void LinkedAverageWorker::processQueuedFrames()
{
    for (;;) {
        PendingFrame frame;
        quint64 drainedSessionId = 0;
        {
            QMutexLocker locker(&m_mutex);
            if (m_pendingFrames.isEmpty()) {
                m_processing = false;
                m_drainScheduled = false;
                if (m_endRequested) {
                    drainedSessionId = m_sessionId;
                    m_sessionId = 0;
                    m_framesPerProjection = 0;
                    m_endRequested = false;
                    m_continuousSession = false;
                    m_continuousSessionDir.clear();
                    m_continuousNextSampleIndex = 1;
                    resetAccumulator();
                }
            } else {
                frame = m_pendingFrames.dequeue();
                m_processing = true;
            }
        }

        if (frame.sessionId == 0) {
            emit queueDepthChanged(0);
            if (drainedSessionId != 0) {
                emit sessionDrained(drainedSessionId);
            }
            return;
        }

        QString error;
        if (!accumulateFrame(frame, &error)) {
            const quint64 failedSessionId = frame.sessionId;
            {
                QMutexLocker locker(&m_mutex);
                m_pendingFrames.clear();
                m_processing = false;
                m_drainScheduled = false;
                m_accepting = false;
                m_endRequested = false;
                m_sessionId = 0;
                m_framesPerProjection = 0;
                m_continuousSession = false;
                m_continuousSessionDir.clear();
                m_continuousNextSampleIndex = 1;
                resetAccumulator();
            }
            emit queueDepthChanged(0);
            emit processingFailed(failedSessionId, error);
            emit sessionDrained(failedSessionId);
            return;
        }

        emit queueDepthChanged(pendingFrameCount());
    }
}

bool LinkedAverageWorker::accumulateFrame(const PendingFrame& frame, QString* error)
{
    if (frame.bytesPerPixel != 2 || frame.sampleCount != m_framesPerProjection) {
        if (error) {
            *error = QStringLiteral("联动平均仅支持 uint16，且每个角度的平均张数必须一致。");
        }
        return false;
    }

    if (m_currentSequenceNo == 0) {
        if (frame.sampleIndex != 1) {
            if (error) {
                *error = QStringLiteral("联动平均样本顺序错误: sequence=%1 从 sample=%2 开始。")
                             .arg(frame.sequenceNo)
                             .arg(frame.sampleIndex);
            }
            return false;
        }
        m_currentSequenceNo = frame.sequenceNo;
        m_nextSampleIndex = 1;
        m_accumulatorWidth = frame.width;
        m_accumulatorHeight = frame.height;
        m_accumulator.assign(static_cast<size_t>(frame.width) * frame.height, 0.0f);
    }

    if (frame.sequenceNo != m_currentSequenceNo ||
        frame.sampleIndex != m_nextSampleIndex ||
        frame.width != m_accumulatorWidth ||
        frame.height != m_accumulatorHeight) {
        if (error) {
            *error = QStringLiteral("联动平均帧顺序或尺寸不一致: sequence=%1, sample=%2, size=%3x%4。")
                         .arg(frame.sequenceNo)
                         .arg(frame.sampleIndex)
                         .arg(frame.width)
                         .arg(frame.height);
        }
        return false;
    }

    const char* source = frame.image.constData();
    const size_t pixelCount = m_accumulator.size();
    const float divisor = static_cast<float>(frame.sampleCount);
    for (size_t i = 0; i < pixelCount; ++i) {
        quint16 value = 0;
        std::memcpy(&value, source + i * sizeof(quint16), sizeof(value));
        m_accumulator[i] += static_cast<float>(value) / divisor;
    }
    ++m_nextSampleIndex;

    if (frame.sampleIndex < frame.sampleCount) {
        return true;
    }

    QByteArray averagedImage;
    averagedImage.resize(static_cast<qsizetype>(pixelCount * sizeof(quint16)));
    char* output = averagedImage.data();
    for (size_t i = 0; i < pixelCount; ++i) {
        const float mean = std::clamp(m_accumulator[i], 0.0f, 65535.0f);
        const quint16 value = static_cast<quint16>(mean);
        std::memcpy(output + i * sizeof(quint16), &value, sizeof(value));
    }

    emit averageReady(frame.sessionId,
                      frame.sessionDir,
                      frame.sequenceNo,
                      averagedImage,
                      frame.width,
                      frame.height,
                      2);
    emit projectionAveraged(frame.sessionId,
                            frame.sequenceNo,
                            frame.detectorFrameNo,
                            frame.arrivalTimestampMs);
    resetAccumulator();
    return true;
}

void LinkedAverageWorker::resetAccumulator()
{
    m_currentSequenceNo = 0;
    m_nextSampleIndex = 1;
    m_accumulatorWidth = 0;
    m_accumulatorHeight = 0;
    m_accumulator.clear();
}
