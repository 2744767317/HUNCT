#pragma once

#include <QObject>
#include <QTimer>
#include <memory>
#include <atomic>
#include <QVariantList>

#include "detectorcontroller.h"
#include "detectorframepolicy.h"

/*
 * DetectorWorker 是探测器子系统的线程边界对象。
 *
 * MainWindow 通过 queued connection 调用它的 slots；
 * DetectorWorker 在自己的线程中顺序调用 DetectorController；
 * 采集图像、SDK 事件和错误再通过 signals 返回 MainWindow。
 *
 * 这样可以避免 SDK 调用、图像缓存读取和设备等待阻塞 UI 线程。
 */
class DetectorWorker : public QObject
{
    Q_OBJECT
public:
    explicit DetectorWorker(QObject* parent = nullptr);
    ~DetectorWorker();

public slots:
    void initialize(const QString& workDir);
    void shutdown();

    void scanOnce(const QString& ip);
    void detectorIsConnected();

    void setAttrInt(int attrId, int value);
    void setAttrFloat(int attrId, float value);
    void setAttrStr(int attrId, const QString& value);

    void getAttrInt(int attrId);
    void getAttrFloat(int attrId);
    void getAttrStr(int attrId);

    void invoke(int cmdId, const QVariantList& args);
    void syncInvoke(int cmdId, const QVariantList& args, int timeoutMs);

    void readCurrentCorrectOption();
    // 把 UI 上的 Offset/Gain/Defect 三个校正开关合成为 SDK 当前校正位掩码。
    void applyCorrectionSelection(bool enableOffset, bool enableGain, bool enableDefect);
    // 根据当前应用模式切换对应的校正子集。
    void setCaliSubset(const QString& subset);
    // 将 Binning / ExposureMode 等采集参数下发到 SDK，确保单帧和连续采集
    // 使用与 DynamicApplicationMode.ini 一致的硬件参数。
    void applyAcqModeParams(int binning, int exposureMode);
    void setCaliSubsetAndVerify(const QString& subset,
                                int expectedBinning,
                                int expectedFrequency,
                                int expectedExposureMode);

    void useImageBuffer(quint64 bufSizeBytes);
    void clearImageBuffer();
    void fetchOneImage();

    // 启动 SDK 回调出图。单帧在丢弃预热帧并取得一张有效帧后自动停止；
    // 连续采集把每个 SDK 图像回调都上送，直到 stopAcquisition()。
    void startSingleAcquisition(int expectedWidth, int expectedHeight, int expectedBytesPerPixel = 2);
    void startContinuousAcquisition(int expectedWidth, int expectedHeight, int expectedBytesPerPixel = 2);
    // 只启动探测器连续出图供界面预览，不把帧送入保存或平均队列。
    void startPreviewAcquisition(int expectedWidth, int expectedHeight, int expectedBytesPerPixel = 2);
    void stopAcquisition();
    void generateOffsetTemplate(const QString& subset);

signals:
    void initialized(bool ok);
    void connected(bool ok);

    void attrIntRead(int attrId, int value);
    void attrFloatRead(int attrId, float value);
    void attrStrRead(int attrId, const QString& value);

    void detectorEvent(int detectorId,
                       int eventId,
                       int eventLevel,
                       const QString& msg,
                       int param1,
                       int param2);

    void currentCorrectOptionRead(int option);
    void currentCorrectOptionApplied(int option);
    void applicationModeVerified(bool ok, const QString& summary, int currentCorrectOption);

    void acquisitionStateChanged(bool running, bool continuous);
    void offsetTemplateProgress(int validFrames, int totalFrames, const QString& status);
    void offsetTemplateFinished(bool ok, const QString& message);

    void imageReady(const QByteArray& image,
                    int imageSize,
                    int frameNo,
                    int width,
                    int height,
                    int bytesPerPixel,
                    qint64 arrivalTimestampMs);

    // 连续采集原始帧专用通道。MainWindow 将它用 DirectConnection 接到
    // AcquisitionSaveWorker 的有界队列，避免大图先进入 UI 消息队列。
    void continuousFrameReady(const QByteArray& image,
                              int imageSize,
                              int frameNo,
                              int width,
                              int height,
                              int bytesPerPixel);
    void continuousFrameGapDetected(int previousFrameNo, int currentFrameNo);

    void errorOccurred(const QString& message);

private slots:
    void onControllerError(const QString& msg);
    void onControllerEvent(int detectorId,
                           int eventId,
                           int eventLevel,
                           const QString& msg,
                           int param1,
                           int param2);
    void onControllerImage(const QByteArray& image,
                           int imageSize,
                           int frameNo,
                           int width,
                           int height,
                           int bytesPerPixel,
                           qint64 arrivalTimestampMs,
                           bool singleFrameAcceptedAtArrival);
    void pollBufferedImages();

private:
    bool ensureController(QString& errMsg);
    bool stopSdkAcquisition(bool allowAlreadyStopped, QString& errMsg);
    bool validateGainTemplate(QString& errMsg) const;
    bool validateOffsetTemplate(QString& errMsg) const;
    bool resetSdkTransaction(QString& errMsg);
    bool switchToCallbackMode(QString& errMsg);
    void clearCallbackImageBufferBestEffort(const char* phase);
    bool prepareSingleCallbackAttempt(const char* phase,
                                      int expectedWidth,
                                      int expectedHeight,
                                      int expectedBytesPerPixel,
                                      QString& errMsg);
    bool startSingleStableStream(const char* phase, QString& errMsg);
    bool restartSingleAcquisition(QString& errMsg);
    void startContinuousAcquisitionInternal(int expectedWidth,
                                            int expectedHeight,
                                            int expectedBytesPerPixel,
                                            bool previewOnly);
    bool isInvalidSingleFrame(const QByteArray& image,
                              int width,
                              int height,
                              int bytesPerPixel,
                              QString& reason) const;
    // 将 INI 中的 Enm_ExpMode (129/131) 映射为 SDK 的 Enm_AcqMode (4/5)。
    static int exposureModeToAcqMode(int exposureMode);
    // 根据预期图像尺寸配置 SDK 缓存，并保留一个保守的最小缓存容量。
    // 如果应用模式宽高与实际返回不一致，后续 onControllerImage 会按回调尺寸上报。
    bool prepareImageBuffer(int expectedWidth, int expectedHeight, int expectedBytesPerPixel, QString& errMsg);
    void stopPollingInternal(bool emitStateChanged);
    void emitError(const QString& msg);

private:
    std::unique_ptr<DetectorController> m_controller;
    QTimer* m_imagePollTimer = nullptr;
    bool m_acquisitionActive = false;
    bool m_continuousAcquisition = false;
    DetectorAcquisitionPurpose m_acquisitionPurpose = DetectorAcquisitionPurpose::SingleFrame;
    std::atomic_bool m_singleFrameAcceptEnabled{false};
    bool m_singleFrameDelivered = false;
    int m_singleFrameRetryCount = 0;
    int m_singleWarmupFramesSeen = 0;
    quint64 m_singleRequestId = 0;
    int m_singleExpectedWidth = 0;
    int m_singleExpectedHeight = 0;
    int m_singleExpectedBytesPerPixel = 2;
    int m_continuousExpectedWidth = 0;
    int m_continuousExpectedHeight = 0;
    int m_continuousExpectedBytesPerPixel = 2;
    int m_lastContinuousFrameNo = -1;
    int m_currentCorrectOption = Enm_CorrectOp_Null;
    bool m_offsetGenerationRunning = false;
    bool m_offsetGenerationFinished = false;
    bool m_offsetGenerationSucceeded = false;
    int m_offsetGenerationErrorCode = 0;
    QString m_workDir;
    QString m_currentCaliSubset;
};
