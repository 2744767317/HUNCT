#pragma once

#include <QObject>
#include <QByteArray>
#include <QMutex>
#include <QQueue>
#include <QString>

// 采集帧保存工作对象。
// 该对象通常被移动到独立 QThread 中，由主线程通过信号触发 saveFrame()。
// 这样磁盘写入不会阻塞探测器预览、界面刷新和后续采集调度。
class AcquisitionSaveWorker : public QObject
{
    Q_OBJECT

public:
    explicit AcquisitionSaveWorker(QObject* parent = nullptr);

    // 连续采集专用入口。该方法可由 UI 线程直接调用，内部使用互斥锁保护，
    // 用于在探测器启动前冻结本批次目录和序号。
    bool beginContinuousSession(const QString& sessionDir,
                                int frameLimit,
                                int firstSequenceNo = 1);
    void endContinuousSession();

    // 普通单帧/联动单帧从 UI 线程调用；连续帧则走 enqueueContinuousFrame()。
    // 返回 false 表示有界队列已满或参数无效，上层必须停止采集，不能静默丢帧。
    bool enqueueFrame(const QString& sessionDir,
                      int sequenceNo,
                      const QByteArray& image,
                      int width,
                      int height,
                      int bytesPerPixel,
                      int detectorFrameNo = -1);
    int pendingFrameCount() const;

public slots:
    // 保存一帧探测器图像。
    // sessionDir: 当前采集批次目录。
    // sequenceNo: 帧序号，最终写成 proj_000001.mha 这类可排序文件名。
    // image/width/height/bytesPerPixel: 原始像素缓存及其图像尺寸信息。
    void saveFrame(const QString& sessionDir,
                   int sequenceNo,
                   const QByteArray& image,
                   int width,
                   int height,
                   int bytesPerPixel);

    // 与 DetectorWorker::continuousFrameReady 采用 DirectConnection。
    // 这里只做常数时间的入队和一次隐式共享，不执行磁盘 I/O。
    void enqueueContinuousFrame(const QByteArray& image,
                                int imageSize,
                                int frameNo,
                                int width,
                                int height,
                                int bytesPerPixel);

    // 程序退出前在保存线程中同步调用，保证已经入队的帧全部处理完。
    void flushPendingFrames();

signals:
    // 保存失败时通知主线程，主线程负责显示错误或终止采集流程。
    void saveFailed(const QString& message);
    // 带投影序号的失败信号供异步联动采集精确移除对应待保存项。
    void frameSaveFailed(int sequenceNo, const QString& message);

    // 单帧保存成功后回报序号和落盘路径，便于界面统计进度或记录日志。
    void frameSaved(int sequenceNo, const QString& filePath);

    // 入队统计用于区分“探测器已接收”和“磁盘已保存”，pending 是当前积压数。
    void frameQueued(int sequenceNo, int detectorFrameNo, int pending);
    void queueDepthChanged(int pending);
    // 指定数量的连续帧都已成功进入保存队列，上层应立即停止探测器。
    void continuousFrameLimitReached(int frameCount);

private:
    struct PendingFrame
    {
        QString sessionDir;
        int sequenceNo = 0;
        int detectorFrameNo = -1;
        QByteArray image;
        int width = 0;
        int height = 0;
        int bytesPerPixel = 0;
    };

    bool enqueueFrameInternal(PendingFrame frame);
    void processQueuedFrames();

    // 将探测器二维数组转置后写成独立的 2D MetaImage(.mha) 文件。
    // 转置后宽高互换；.mha 头部和像素数据在同一个文件中。
    bool writeMhaFile(const QString& filePath,
                      const QByteArray& image,
                      int width,
                      int height,
                      int bytesPerPixel,
                      QString& errMsg) const;

    static constexpr int kMaxPendingFrames = 32;
    mutable QMutex m_queueMutex;
    QQueue<PendingFrame> m_pendingFrames;
    bool m_drainScheduled = false;
    bool m_writeInProgress = false;
    bool m_continuousAccepting = false;
    QString m_continuousSessionDir;
    int m_continuousNextSequenceNo = 1;
    int m_continuousFramesRemaining = 0;
};
