#ifndef MAINWINDOW_H
#define MAINWINDOW_H

#include <array>

#include <QMainWindow>
#include <QFileDialog>
#include <QImage>
#include <QHash>
#include <QMessageBox>
#include <QPixmap>
#include <QThread>
#include <QVector>

#include "acquisitionsaveworker.h"
#include "linkedaverageworker.h"
#include "workdirmanager.h"
#include "xraycontroller.h"
#include "xrayworker.h"
#include "motorworker.h"
#include "detectorworker.h"
#include "reconworker.h"
#include "imageviewer.h"
#include "histogramwidget.h"

class QResizeEvent;
class QLabel;
class QComboBox;
class QDoubleSpinBox;
class QPushButton;
class QWidget;
class SystemCorrectWidget;

QT_BEGIN_NAMESPACE
namespace Ui {
class HNUCT;
}
QT_END_NAMESPACE

// 主窗口总控层。
// 探测器、电机、X 光机、采集存盘、重建都在各自线程里工作；
// MainWindow 负责界面状态、线程生命周期以及跨模块信号连接。
class MainWindow : public QMainWindow
{
    Q_OBJECT

public:
    MainWindow(QWidget *parent = nullptr);
    ~MainWindow();

public slots:
    void on_btnSelectWorkDir_clicked();

    void on_btnMotorConnect_clicked();

    void on_btnMotorDisconnect_clicked();

    void on_cbReconAlgm_activated(int index);

    void on_cbAppMode_activated(int index);

    void on_btnDetectorConnect_clicked();

    void on_btnDetectorDisconnect_clicked();

    void on_btnChangeAppMode_clicked();

    void on_btnSelectXRayExePath_clicked();

    void on_btnXRayConnect_clicked();

    void on_btnXRayDisconnect_clicked();

    void on_btnSelectAcquireSaveDir_clicked();

    void on_btnAcquireSingle_clicked();

    void on_btnAcquirePreview_clicked();

    void on_btnAcquireStart_clicked();

    void on_btnAcquireStop_clicked();

    void on_btnLinkedAcquireStart_clicked();

    void on_cbCorrectionOffset_toggled(bool checked);

    void on_cbCorrectionGain_toggled(bool checked);

    void on_cbCorrectionDefect_toggled(bool checked);

    // 可视化页面相关槽函数
    void on_btnVisLoadImage_clicked();
    void on_btnVisSaveImage_clicked();
    void on_dSpinVisLevel_valueChanged(double value);
    void on_dSpinVisWidth_valueChanged(double value);
    void on_sliderVisLevel_valueChanged(int value);
    void on_sliderVisWidth_valueChanged(int value);
    void on_sliderVisZoom_valueChanged(int value);
    void on_spinVisZoom_valueChanged(int value);
    void on_sliderVisSlice_valueChanged(int value);
    void on_spinVisSlice_valueChanged(int value);
    void on_cbVisHistogramMode_currentIndexChanged(int index);
    void on_btnVisLoadTestImage_clicked();
    void on_cbVisBackgroundColor_currentIndexChanged(int index);

signals:
    void saveAcquiredFrame(const QString& sessionDir,
                           int sequenceNo,
                           const QByteArray& image,
                           int width,
                           int height,
                           int bytesPerPixel);

private slots:
    void on_btnReconEx_clicked();

    void on_cbFDKFoV_checkStateChanged(const Qt::CheckState &arg1);

    void on_cbSARTFoV_checkStateChanged(const Qt::CheckState &arg1);

    void on_btnReconCancel_clicked();

    void on_btnSelectProjFolder_clicked();

    void on_btSelectReconSavePath_clicked();

    void onDetectorInitialized(bool ok);
    void onDetectorCurrentCorrectOptionRead(int option);
    void onDetectorCurrentCorrectOptionApplied(int option);
    void onDetectorApplicationModeVerified(bool ok, const QString& summary, int currentCorrectOption);
    void onDetectorEvent(int detectorId,
                         int eventId,
                         int eventLevel,
                         const QString& msg,
                         int param1,
                         int param2);
    void onOffsetTemplateProgress(int validFrames, int totalFrames, const QString& status);
    void onOffsetTemplateFinished(bool ok, const QString& message);
    void onDetectorAcquisitionStateChanged(bool running, bool continuous);
    void onDetectorImageReady(const QByteArray& image,
                              int imageSize,
                              int frameNo,
                              int width,
                              int height,
                              int bytesPerPixel,
                              qint64 arrivalTimestampMs);
    void onAcquireFrameSaved(int sequenceNo, const QString& filePath);
    void onAcquireFrameSaveFailed(int sequenceNo, const QString& message);
    void onLinkedProjectionAveraged(quint64 sessionId,
                                    int sequenceNo,
                                    int detectorFrameNo,
                                    qint64 arrivalTimestampMs);
    void onLinkedAverageFailed(quint64 sessionId, const QString& message);
    void onLinkedAverageDrained(quint64 sessionId);
    void onLinkedAxisSettled(quint8 axisId,
                             float targetPos,
                             bool ok,
                             float commandPos,
                             float actualPos,
                             qint32 runningState,
                             float speed,
                             qint64 settledTimestampMs,
                             const QString& message);
    void onLinkedHomeFinished(quint8 axisId,
                              bool ok,
                              quint32 homeState,
                              const QString& message);
    void onXRayInitialized(bool ok);
    void onXRayConnectionChanged(bool connected);
    void onMotorConnectedChanged(bool connected);
    void onMotorStatusUpdated(const QVector<float>& pos,
                              const QVector<float>& actualPos,
                              const QVector<float>& spd,
                              const QVector<qint32>& runningStates,
                              const QVector<quint32>& homeState);
    void onMotorOperationFinished(const QString& opName, bool ok, const QString& message);

protected:
    void resizeEvent(QResizeEvent* event) override;
    bool eventFilter(QObject* watched, QEvent* event) override;

private:
    static constexpr int kMotorAxisCount = 6;

    // 一行电机轴控件的缓存。
    // 这样刷新状态时可以按“轴索引”统一更新，而不用写 6 套重复代码。
    struct MotorAxisWidgets
    {
        QLabel* commandPosValue = nullptr;
        QLabel* actualPosValue = nullptr;
        QLabel* speedValue = nullptr;
        QLabel* runningValue = nullptr;
        QLabel* homeValue = nullptr;
        QDoubleSpinBox* absPosSpin = nullptr;
        QDoubleSpinBox* relDistSpin = nullptr;
        QDoubleSpinBox* velocitySpin = nullptr;
        QDoubleSpinBox* accelerationSpin = nullptr;
        QPushButton* seekZeroButton = nullptr;
        QPushButton* cancelSeekZeroButton = nullptr;
        QPushButton* absMoveButton = nullptr;
        QPushButton* relMoveButton = nullptr;
        QPushButton* stopButton = nullptr;
        QPushButton* emergencyStopButton = nullptr;
    };

    // 采集页面的粗粒度状态机。
    // 这个状态机只描述 UI 层语义，不直接等价于底层 SDK 的全部状态。
    enum class AcquireState
    {
        Disconnected,
        Idle,
        StartingSingle,
        Single,
        StartingContinuous,
        Continuous,
        StartingPreview,
        Previewing,
        Stopping
    };

    // 探测器-电机联动采集的独立状态机。
    enum class LinkedAcquireState
    {
        Idle,
        Homing,
        StartingDetector,
        WaitingFrame,
        Moving,
        Settling,
        Draining,
        Stopping,
        Finished,
        Error
    };

    struct LinkedAcquireParams
    {
        int axisId = 0;
        int projectionCount = 0;
        double startPos = 0.0;
        double step = 0.0;
        double velocity = 0.0;
        double acceleration = 0.0;
        double tolerance = 0.0;
        int timeoutMs = 0;
        int framesPerProjection = 1;
        QString sessionDir;
    };

    struct LinkedPendingFrame
    {
        int sequenceNo = 0;
        int shotId = 0;
        int detectorFrameNo = -1;
        double targetPosition = 0.0;
        double commandPosition = 0.0;
        double actualPosition = 0.0;
        qint32 runningState = 0;
        double speed = 0.0;
        int discardedFrames = 0;
        qint64 motorSettledTimestampMs = 0;
        qint64 frameArrivalTimestampMs = 0;
        QString timestamp;
        bool averaged = false;
    };

    struct LinkedFrameRecord
    {
        int sequenceNo = 0;
        int shotId = 0;
        QString fileName;
        int detectorFrameNo = -1;
        double targetPosition = 0.0;
        double commandPosition = 0.0;
        double actualPosition = 0.0;
        qint32 runningState = 0;
        double speed = 0.0;
        int discardedFrames = 0;
        qint64 motorSettledTimestampMs = 0;
        qint64 frameArrivalTimestampMs = 0;
        QString timestamp;
    };

    // -------------------------
    // UI 初始化 / 线程生命周期 / 页面辅助函数
    // -------------------------
    void refreshSerialPorts();
    void initializeHomePageLayout();
    void initializeMotorUi();
    void initializeAcquireUi();
    void initializeXRayUi();
    void initializeVisualizationPage();
    void initializeVisualizationWidgets();
    void connectVisualizationSignals();
    void initializeReconstructionPageLayout();
    void resizeReconstructionHeader();
    QString buildAppStyleSheet() const;
    void loadVisualizationImage();
    void syncVisualizationControlsFromViewer();
    void syncVisualizationWindowLevelControls(double level, double width);
    void applyVisualizationWindowLevel(double level, double width);
    void applyVisualizationSlice(int slice);
    void applyVisualizationZoom(int zoom);
    bool ensureMotorWorkerThread();
    void cleanupMotorThread(bool invokeShutdown);
    void setAcquireState(AcquireState state);
    void updateMotorButtons();
    void updateAcquireButtons();
    void updateXRayButtons();
    void setMotorOperationStatusText(const QString& text);
    void resetMotorStatusUi();
    void requestMotorSeekZero(int axisId);
    void requestMotorCancelSeekZero(int axisId);
    void requestMotorAbsMove(int axisId);
    void requestMotorRelMove(int axisId);
    void requestMotorStop(int axisId);
    void requestMotorEmergencyStop(int axisId);
    bool validateMotorSeekZero(int axisId,
                               double velocity,
                               double acceleration,
                               QString* error) const;
    bool validateMotorMove(int axisId,
                           bool relativeMove,
                           double targetOrDistance,
                           double velocity,
                           double acceleration,
                           QString* error) const;
    void syncReconstructionParametersFromProjectionDir();
    // 将当前重建页参数汇总到右侧只读面板，方便执行前快速核对尺寸和资源开销。
    void updateReconstructionSummary();
    bool validateReconstructionInputs(QString* error) const;
    void updateAcquireStatusText(const QString& text);
    void updateAcquireFrameInfoText(int frameNo, int width, int height, int bytesPerPixel);
    void updateCorrectionUi(int option);
    void requestCurrentCorrectOption();
    void applyCorrectionSelection();
    void startOffsetTemplateGeneration();
    QString createAcquireSessionDir();
    void clearAcquireSession();
    void clearAcquirePreview();
    QImage buildPreviewImage(const QByteArray& image,
                             int width,
                             int height,
                             int bytesPerPixel,
                             const QSize& targetSize,
                             double windowLevel,
                             double windowWidth,
                             quint16* displayMin,
                             quint16* displayMax) const;
    void updatePreviewPixmap();
    void updateSingleFramePreviewWindowLevel();
    void setSingleFramePreviewAdjustable(bool enabled);
    bool startDetectorAcquisition(bool continuous);
    bool startDetectorPreview();
    void stopDetectorAcquisition(bool waitForStop);
    bool startLinkedAcquisition();
    bool linkedAcquisitionActive() const;
    bool linkedAcquisitionBusy() const;
    bool linkedCanStart(QString* error) const;
    void beginLinkedAcquisitionAfterHome();
    void updateLinkedAutoStepDisplay();
    void resetLinkedAcquisition();
    void updateLinkedAcquireControls();
    void handleLinkedFrame(const QByteArray& image,
                           int frameNo,
                           int width,
                           int height,
                           int bytesPerPixel,
                           qint64 arrivalTimestampMs);
    void startLinkedMotorMove(double targetPosition);
    void finishLinkedAcquisition(bool completed,
                                 const QString& failureStage = {},
                                 const QString& failureMessage = {});
    void tryFinalizeLinkedAcquisition();
    QString linkedShotSummary() const;
    QString buildLinkedFailureMessage(const QString& reason) const;
    void resetLinkedShotDiagnostics();
    void writeLinkedManifest(bool completed,
                             const QString& failureStage = {},
                             const QString& failureMessage = {}) const;
    void connectDetectorWorkerSignals();
    void cleanupXRayThread(bool invokeShutdown);
    bool parseXRayEndpoint(QString* host, quint16* port) const;
    void connectXRayWorkerSignals();
    bool detectorCanAcquire() const;
    bool detectorCanPreview() const;
    bool correctionControlsEnabled() const;
    void setDetectorConnectionStatusText(const QString& text);
    ReconWorker::Task buildReconstructionTask() const;
    // hetao03 对照基线：默认打开固定 I0、最终原点、面内旋转和正向扫描。
    // 这些值只作为本软件会话的重建初始值，用户仍可在高级参数中调整。
    double m_reconFixedI0 = 14244.0;
    bool m_reconOverrideOrigin = true;
    double m_reconOrigin[3] = {-32.85, -37.80, -44.50};
    bool m_reconOverrideInPlane = true;
    double m_reconInPlane = 0.190113765;
    int m_reconAngleDirection = 1; // 0=沿用标定或默认，1=正向，-1=反向
    void startReconstructionTask(const ReconWorker::Task& task);

private:
    Ui::HNUCT *ui;

    // 每个耗时子系统各占一个线程，避免任何硬件 I/O 或重建任务卡住主界面。
    QThread* m_detectorThread = nullptr;
    DetectorWorker* m_detectorWorker = nullptr;

    QThread* m_saveThread = nullptr;
    AcquisitionSaveWorker* m_saveWorker = nullptr;

    QThread* m_linkedAverageThread = nullptr;
    LinkedAverageWorker* m_linkedAverageWorker = nullptr;

    QThread* m_motorThread = nullptr;
    MotorWorker* m_motorWorker = nullptr;
    bool m_motorConnected = false;
    bool m_motorConnecting = false;
    QLabel* m_motorConnectionStatusValueLabel = nullptr;
    QLabel* m_motorOperationStatusValueLabel = nullptr;
    QWidget* m_motorAxesContainer = nullptr;
    std::array<MotorAxisWidgets, kMotorAxisCount> m_motorAxisWidgets;
    std::array<float, kMotorAxisCount> m_lastMotorCommandPos{};
    std::array<float, kMotorAxisCount> m_lastMotorActualPos{};
    std::array<float, kMotorAxisCount> m_lastMotorSpeed{};
    std::array<qint32, kMotorAxisCount> m_lastMotorRunningStates{};
    std::array<quint32, kMotorAxisCount> m_lastMotorHomeStates{};
    bool m_hasMotorStatusSnapshot = false;

    QThread* m_xrayThread = nullptr;
    XRayWorker* m_xrayWorker = nullptr;

    QString workdir = "";
    WorkdirManager* m_workdirManager = nullptr;

    ApplicationMode m_currentMode;

    QThread* m_reconThread = nullptr;
    ReconWorker* m_reconWorker = nullptr;

    // 只有用户从矫正页显式应用结果后才启用厂商 result -> RTK 的约定转换。
    bool m_hasAppliedCorrectionGeometry = false;
    int m_correctionAcquisitionDirection = 1;
    double m_correctionInPlaneAngleDeg = 0.0;

    AcquireState m_acquireState = AcquireState::Disconnected;
    bool m_detectorReady = false;
    bool m_detectorModeVerified = false;
    bool m_offsetTemplateGenerating = false;
    bool m_updatingCorrectionUi = false;
    bool m_correctionUpdatePending = false;
    bool m_xrayConnecting = false;
    bool m_xrayConnected = false;
    int m_currentCorrectOption = Enm_CorrectOp_Null;
    QString m_acquireSessionDir;
    int m_nextAcquireSequenceNo = 1;
    qint64 m_acquireDisplayedFrames = 0;
    int m_acquireSaveTarget = 1;
    int m_acquireQueuedFrames = 0;
    int m_acquireSavedFrames = 0;
    bool m_continuousFrameGapDetected = false;
    bool m_continuousPreviewActive = false;
    bool m_previewOnlyActive = false;
    bool m_currentSessionContinuous = false;
    bool m_continuousAverageEnabled = false;
    int m_continuousAverageFramesAccepted = 0;
    int m_continuousSourceFrameTarget = 1;
    quint64 m_continuousAverageSessionId = 0;
    quint64 m_nextContinuousAverageSessionId = (quint64(1) << 63);
    QImage m_lastPreviewImage;
    QByteArray m_lastSingleFramePreviewSource;
    int m_previewSourceWidth = 0;
    int m_previewSourceHeight = 0;
    int m_previewSourceBytesPerPixel = 0;
    bool m_singleFramePreviewAdjustable = false;
    bool m_previewWindowLevelManual = false;
    bool m_previewWindowLevelDragging = false;
    int m_previewDragStartX = 0;
    int m_previewDragStartY = 0;
    double m_previewAutoMinimum = 0.0;
    double m_previewAutoMaximum = 0.0;
    double m_previewAutoWindowLevel = 0.0;
    double m_previewAutoWindowWidth = 1.0;
    double m_previewDragStartWindowLevel = 0.0;
    double m_previewDragStartWindowWidth = 1.0;
    double m_previewWindowLevel = 0.0;
    double m_previewWindowWidth = 1.0;
    QPushButton* m_btnGenerateOffsetTemplate = nullptr;
    QLabel* m_acquirePreviewRangeLabel = nullptr;
    QLabel* m_detectorConnectionStatusValueLabel = nullptr;

    LinkedAcquireState m_linkedAcquireState = LinkedAcquireState::Idle;
    LinkedAcquireParams m_linkedAcquireParams;
    int m_linkedCurrentIndex = 0;
    int m_linkedCurrentSampleCount = 0;
    int m_linkedAveragedCount = 0;
    int m_linkedAverageQueueDepth = 0;
    double m_linkedCurrentTarget = 0.0;
    int m_linkedCurrentShotId = 0;
    bool m_linkedShotRunningSeen = false;
    bool m_linkedShotFrameReceived = false;
    int m_linkedDiscardFramesTarget = 0;
    int m_linkedDiscardFramesRemaining = 0;
    qint64 m_linkedMotorSettledTimestampMs = 0;
    double m_linkedSettledCommandPosition = 0.0;
    double m_linkedSettledActualPosition = 0.0;
    qint32 m_linkedSettledRunningState = 0;
    double m_linkedSettledSpeed = 0.0;
    quint64 m_linkedSessionId = 0;
    quint64 m_nextLinkedSessionId = 1;
    bool m_linkedAverageDrained = false;
    bool m_linkedAverageSessionStarted = false;
    bool m_linkedCompletionRequested = false;
    QString m_linkedFailureStage;
    QString m_linkedFailureMessage;
    QString m_lastDetectorEventDetail;
    QString m_lastDetectorWarningDetail;
    QString m_lastDetectorErrorDetail;
    QHash<int, LinkedPendingFrame> m_linkedPendingFrames;
    QVector<LinkedFrameRecord> m_linkedFrameRecords;


    // 可视化页面相关成员变量
    ImageViewer* m_imageViewer = nullptr;
    // 图像查看器负责切片显示，直方图控件负责窗宽窗位联动与分布展示。
    HistogramWidget* m_histogramWidget = nullptr;
    SystemCorrectWidget* m_systemCorrectWidget = nullptr;
    double m_visWindowLevel = 128.0;
    double m_visWindowWidth = 255.0;
};
#endif // MAINWINDOW_H
