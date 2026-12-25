#include "acquisitionsaveworker.h"

#include <QDir>
#include <QFile>
#include <QMetaObject>
#include <QMutexLocker>
#include <QSaveFile>
#include <QTextStream>
#include <QtGlobal>

#include <cstring>
#include <limits>
#include <utility>

namespace
{
bool transposeImage(const QByteArray& source,
                    int width,
                    int height,
                    int bytesPerPixel,
                    QByteArray* destination,
                    QString* error)
{
    if (!destination || width <= 0 || height <= 0 || bytesPerPixel <= 0) {
        if (error) {
            *error = QStringLiteral("Invalid image dimensions or destination for transpose.");
        }
        return false;
    }

    const qint64 pixelCount = static_cast<qint64>(width) * static_cast<qint64>(height);
    if (pixelCount > std::numeric_limits<qsizetype>::max() / bytesPerPixel) {
        if (error) {
            *error = QStringLiteral("Image is too large to transpose safely: %1x%2, %3 Bpp")
                         .arg(width)
                         .arg(height)
                         .arg(bytesPerPixel);
        }
        return false;
    }

    const qsizetype expectedSize = static_cast<qsizetype>(pixelCount * bytesPerPixel);
    if (source.size() < expectedSize) {
        if (error) {
            *error = QStringLiteral("Image buffer too small for transpose: expected %1 bytes, got %2 bytes")
                         .arg(expectedSize)
                         .arg(source.size());
        }
        return false;
    }

    destination->resize(expectedSize);
    const char* sourceData = source.constData();
    char* destinationData = destination->data();
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const qint64 sourcePixel = static_cast<qint64>(y) * width + x;
            const qint64 destinationPixel = static_cast<qint64>(x) * height + y;
            std::memcpy(destinationData + destinationPixel * bytesPerPixel,
                        sourceData + sourcePixel * bytesPerPixel,
                        static_cast<size_t>(bytesPerPixel));
        }
    }
    return true;
}
}

AcquisitionSaveWorker::AcquisitionSaveWorker(QObject* parent)
    : QObject(parent)
{
}

bool AcquisitionSaveWorker::beginContinuousSession(const QString& sessionDir,
                                                    int frameLimit,
                                                    int firstSequenceNo)
{
    const QString cleanDir = QDir::cleanPath(sessionDir.trimmed());
    if (cleanDir.isEmpty() || frameLimit <= 0 || firstSequenceNo <= 0) {
        return false;
    }

    QMutexLocker locker(&m_queueMutex);
    if (!m_pendingFrames.isEmpty() || m_writeInProgress) {
        return false;
    }

    m_continuousSessionDir = cleanDir;
    m_continuousNextSequenceNo = firstSequenceNo;
    m_continuousFramesRemaining = frameLimit;
    m_continuousAccepting = true;
    return true;
}

void AcquisitionSaveWorker::endContinuousSession()
{
    QMutexLocker locker(&m_queueMutex);
    m_continuousAccepting = false;
    m_continuousFramesRemaining = 0;
}

int AcquisitionSaveWorker::pendingFrameCount() const
{
    QMutexLocker locker(&m_queueMutex);
    return m_pendingFrames.size();
}

bool AcquisitionSaveWorker::enqueueFrame(const QString& sessionDir,
                                         int sequenceNo,
                                         const QByteArray& image,
                                         int width,
                                         int height,
                                         int bytesPerPixel,
                                         int detectorFrameNo)
{
    PendingFrame frame;
    frame.sessionDir = sessionDir;
    frame.sequenceNo = sequenceNo;
    frame.detectorFrameNo = detectorFrameNo;
    frame.image = image;
    frame.width = width;
    frame.height = height;
    frame.bytesPerPixel = bytesPerPixel;
    return enqueueFrameInternal(std::move(frame));
}

bool AcquisitionSaveWorker::enqueueFrameInternal(PendingFrame frame)
{
    const int queuedSequenceNo = frame.sequenceNo;
    const int queuedDetectorFrameNo = frame.detectorFrameNo;
    const qint64 expectedBytes = static_cast<qint64>(frame.width) *
                                 static_cast<qint64>(frame.height) *
                                 static_cast<qint64>(frame.bytesPerPixel);
    if (frame.sessionDir.trimmed().isEmpty() || frame.sequenceNo <= 0 ||
        frame.width <= 0 || frame.height <= 0 || frame.bytesPerPixel <= 0 ||
        expectedBytes <= 0 || expectedBytes > frame.image.size()) {
        const QString message = QStringLiteral("采集帧参数无效，未进入保存队列: sequence=%1, frame=%2, size=%3x%4x%5, bytes=%6")
                                    .arg(frame.sequenceNo)
                                    .arg(frame.detectorFrameNo)
                                    .arg(frame.width)
                                    .arg(frame.height)
                                    .arg(frame.bytesPerPixel)
                                    .arg(frame.image.size());
        emit frameSaveFailed(frame.sequenceNo, message);
        emit saveFailed(message);
        return false;
    }

    bool scheduleDrain = false;
    bool rejected = false;
    int pending = 0;
    {
        QMutexLocker locker(&m_queueMutex);
        if (m_pendingFrames.size() >= kMaxPendingFrames) {
            m_continuousAccepting = false;
            pending = m_pendingFrames.size();
            rejected = true;
        } else {
            m_pendingFrames.enqueue(std::move(frame));
            pending = m_pendingFrames.size();
            if (!m_drainScheduled) {
                m_drainScheduled = true;
                scheduleDrain = true;
            }
        }
    }

    if (rejected) {
        const QString message = QStringLiteral("保存队列已满（%1 帧）。磁盘写入速度低于探测器出图速度，采集已停止以避免静默丢帧。")
                                    .arg(kMaxPendingFrames);
        emit frameSaveFailed(queuedSequenceNo, message);
        emit saveFailed(message);
        return false;
    }

    emit frameQueued(queuedSequenceNo, queuedDetectorFrameNo, pending);
    emit queueDepthChanged(pending);

    if (scheduleDrain) {
        QMetaObject::invokeMethod(this,
                                  &AcquisitionSaveWorker::processQueuedFrames,
                                  Qt::QueuedConnection);
    }
    return true;
}

void AcquisitionSaveWorker::enqueueContinuousFrame(const QByteArray& image,
                                                    int imageSize,
                                                    int frameNo,
                                                    int width,
                                                    int height,
                                                    int bytesPerPixel)
{
    Q_UNUSED(imageSize);

    QString sessionDir;
    int sequenceNo = 0;
    bool limitReached = false;
    {
        QMutexLocker locker(&m_queueMutex);
        if (!m_continuousAccepting || m_continuousFramesRemaining <= 0) {
            return;
        }
        sessionDir = m_continuousSessionDir;
        sequenceNo = m_continuousNextSequenceNo++;
        --m_continuousFramesRemaining;
        limitReached = m_continuousFramesRemaining == 0;
        if (limitReached) {
            m_continuousAccepting = false;
        }
    }

    const bool queued = enqueueFrame(sessionDir,
                                     sequenceNo,
                                     image,
                                     width,
                                     height,
                                     bytesPerPixel,
                                     frameNo);
    if (queued && limitReached) {
        emit continuousFrameLimitReached(sequenceNo);
    }
}

void AcquisitionSaveWorker::saveFrame(const QString& sessionDir,
                                      int sequenceNo,
                                      const QByteArray& image,
                                      int width,
                                      int height,
                                      int bytesPerPixel)
{
    enqueueFrame(sessionDir,
                 sequenceNo,
                 image,
                 width,
                 height,
                 bytesPerPixel);
}

void AcquisitionSaveWorker::flushPendingFrames()
{
    processQueuedFrames();
}

void AcquisitionSaveWorker::processQueuedFrames()
{
    for (;;) {
        PendingFrame frame;
        {
            QMutexLocker locker(&m_queueMutex);
            if (m_pendingFrames.isEmpty()) {
                m_drainScheduled = false;
                emit queueDepthChanged(0);
                return;
            }
            frame = m_pendingFrames.dequeue();
            m_writeInProgress = true;
        }

        // 每次采集通常会产生一批投影图像。这里先确保批次目录存在。
        QDir dir(frame.sessionDir);
        QString errMsg;
        QString filePath;
        bool saved = true;
        if (!dir.exists() && !dir.mkpath(".")) {
            errMsg = QString("Failed to create acquisition session directory: %1")
                         .arg(frame.sessionDir);
            saved = false;
        } else {
            const QString fileName = QString("proj_%1.mha")
                                         .arg(frame.sequenceNo, 6, 10, QChar('0'));
            filePath = dir.filePath(fileName);
            saved = writeMhaFile(filePath,
                                 frame.image,
                                 frame.width,
                                 frame.height,
                                 frame.bytesPerPixel,
                                 errMsg);
        }

        {
            QMutexLocker locker(&m_queueMutex);
            m_writeInProgress = false;
        }

        if (saved)
            emit frameSaved(frame.sequenceNo, filePath);
        else {
            emit frameSaveFailed(frame.sequenceNo, errMsg);
            emit saveFailed(errMsg);
        }
        emit queueDepthChanged(pendingFrameCount());
    }
}

bool AcquisitionSaveWorker::writeMhaFile(const QString& filePath,
                                         const QByteArray& image,
                                         int width,
                                         int height,
                                         int bytesPerPixel,
                                         QString& errMsg) const
{
    // 先做基础参数校验，避免写出尺寸非法但文件头看似正常的坏数据。
    if (width <= 0 || height <= 0) {
        errMsg = QString("Invalid image size for %1: %2x%3").arg(filePath).arg(width).arg(height);
        return false;
    }

    // MetaImage 使用 ElementType 描述像素类型。
    // 当前探测器链路只支持 8 bit 和 16 bit 无符号灰度图；如后续接入新探测器，
    // 需要在这里扩展 bytesPerPixel 与 ElementType 的映射关系。
    QString elementType;
    switch (bytesPerPixel) {
    case 1:
        elementType = "MET_UCHAR";
        break;
    case 2:
        elementType = "MET_USHORT";
        break;
    default:
        errMsg = QString("Unsupported bytes per pixel for %1: %2").arg(filePath).arg(bytesPerPixel);
        return false;
    }

    // 探测器缓存按 height 行、width 列解释。保存前执行严格矩阵转置，
    // 使目标像素满足 dst[x, y] = src[y, x]，同时将 MHA 宽高写成 height、width。
    QByteArray transposedImage;
    QString transposeError;
    if (!transposeImage(image, width, height, bytesPerPixel, &transposedImage, &transposeError)) {
        errMsg = QStringLiteral("Failed to transpose detector frame for %1: %2")
                     .arg(filePath, transposeError);
        return false;
    }
    const qsizetype expectedSize = transposedImage.size();

    // .mha 采用文本头 + 二进制像素数据的结构。
    // 使用 QSaveFile 在同目录完整写入后原子替换，避免磁盘或进程异常留下半个投影文件。
    QSaveFile file(filePath);
    if (!file.open(QIODevice::WriteOnly)) {
        errMsg = QString("Failed to open %1 for writing: %2").arg(filePath, file.errorString());
        return false;
    }

    // MetaImage 头部说明：
    // - NDims = 2：单张投影图，而不是三维体数据。
    // - BinaryDataByteOrderMSB = False：按 Windows/x86 小端序写入。
    // - ElementDataFile = LOCAL：像素数据紧跟在本文件头部后面，不再生成独立 raw 文件。
    QTextStream stream(&file);
    stream << "ObjectType = Image\n";
    stream << "NDims = 2\n";
    stream << "BinaryData = True\n";
    stream << "BinaryDataByteOrderMSB = False\n";
    stream << "CompressedData = False\n";
    stream << "TransformMatrix = 1 0 0 1\n";
    stream << "Offset = 0 0\n";
    stream << "CenterOfRotation = 0 0\n";
    stream << "ElementSpacing = 1 1\n";
    stream << "DimSize = " << height << ' ' << width << '\n';
    stream << "ElementType = " << elementType << '\n';
    stream << "ElementDataFile = LOCAL\n";
    stream.flush();

    // 只写 expectedSize，允许上游缓存比单帧实际图像更大；
    // 但必须检查返回值，防止磁盘满、权限变化或设备断开导致半截文件。
    const qint64 written = file.write(transposedImage.constData(), expectedSize);
    if (written != expectedSize) {
        errMsg = QString("Failed to write pixel data to %1. Wrote %2 of %3 bytes")
                     .arg(filePath)
                     .arg(written)
                     .arg(expectedSize);
        return false;
    }

    if (!file.commit()) {
        errMsg = QStringLiteral("Failed to commit transposed projection %1: %2")
                     .arg(filePath, file.errorString());
        return false;
    }

    return true;
}
