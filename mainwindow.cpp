#include "mainwindow.h"
#include "./ui_mainwindow.h"
#include "cudautils.h"
#include "logger.h"
#include "mhaheader.h"
#include "reconlimits.h"
#include "systemcorrectwidget.h"

#include <QApplication>
#include <QDateTime>
#include <QAbstractSpinBox>
#include <QDesktopServices>
#include <QDir>
#include <QEvent>
#include <QFile>
#include <QFileInfo>
#include <QComboBox>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QLineEdit>
#include <QMetaObject>
#include <QDoubleSpinBox>
#include <QFormLayout>
#include <QDialog>
#include <QDialogButtonBox>
#include <QCheckBox>
#include <QFontMetrics>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QMetaType>
#include <QMouseEvent>
#include <QPushButton>
#include <QRadioButton>
#include <QResizeEvent>
#include <QSizePolicy>
#include <QScrollArea>
#include <QSerialPort>
#include <QSerialPortInfo>
#include <QSignalBlocker>
#include <QStringList>
#include <QSpinBox>
#include <QTimer>
#include <QUrl>
#include <QVariantList>
#include <QVBoxLayout>
#include <QtGlobal>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace
{
/*
 * 主窗口内部使用的采集和运动安全阈值。
 *
 * 这些值只在 UI 层做“软件保护”和显示解释，真正的硬件限制仍以控制器、
 * 电机和探测器 SDK 为准。后续更换硬件时，应优先从设备文档核对这里。
 */
constexpr int kExpectedDetectorBytesPerPixel = 2;
constexpr int kMotorAxisCountConst = 6;
constexpr int kLinkedMotorAxisCount = 3;
constexpr int kLinkedHomeAxisId = 2;
constexpr int kLinkedHomeTimeoutMs = 120000;
constexpr double kLinkedScanAngleDeg = 360.0;
constexpr double kMotorZeroPositionTolerance = 0.05;
constexpr double kMotorMinVelocity = 0.001;
constexpr double kMotorMinAcceleration = 0.0;
// 电机确认停止后，按当前帧率丢弃覆盖约 30 ms 的帧，避免保存到跨越运动结束时刻的曝光。
constexpr int kLinkedPostSettleGuardMs = 30;
constexpr int kVisualizationSliderSteps = 10000;

// 设备安装位置固定时，浏览对话框直接从现场常用路径打开，减少每次进入深层目录的操作。
// 若路径不存在，则由下面的槽函数自动回退到当前输入路径或系统默认目录。
const QString kDefaultDetectorWorkDir =
    QStringLiteral("D:/HNUCT/TanCeQiSDK/Tools/iDetector/x64/work_dir/NDT0506PHS");
const QString kDefaultXRayExePath =
    QStringLiteral("D:/HNUCT/xray/bin/Debug/1_微焦点250228.exe");

double visualizationRange(double minimum, double maximum)
{
    return std::max(maximum - minimum, 1e-12);
}

double visualizationMinimumWidth(double minimum, double maximum)
{
    return std::max(visualizationRange(minimum, maximum) * 1e-6, 1e-12);
}

int visualizationDecimals(double minimum, double maximum)
{
    const double step = visualizationRange(minimum, maximum) /
                        static_cast<double>(kVisualizationSliderSteps);
    if (!(step > 0.0) || !std::isfinite(step)) {
        return 3;
    }

    return qBound(2,
                  static_cast<int>(std::ceil(-std::log10(step))) + 1,
                  9);
}

int visualizationLevelToSlider(double level, double minimum, double maximum)
{
    const double ratio = (level - minimum) / visualizationRange(minimum, maximum);
    return qBound(0,
                  qRound(std::clamp(ratio, 0.0, 1.0) * kVisualizationSliderSteps),
                  kVisualizationSliderSteps);
}

double visualizationLevelFromSlider(int sliderValue, double minimum, double maximum)
{
    const double ratio = static_cast<double>(qBound(0, sliderValue, kVisualizationSliderSteps)) /
                         static_cast<double>(kVisualizationSliderSteps);
    return minimum + ratio * visualizationRange(minimum, maximum);
}

int visualizationWidthToSlider(double width, double minimum, double maximum)
{
    const double ratio = width / visualizationRange(minimum, maximum);
    return qBound(1,
                  qRound(std::clamp(ratio, 0.0, 1.0) * kVisualizationSliderSteps),
                  kVisualizationSliderSteps);
}

double visualizationWidthFromSlider(int sliderValue, double minimum, double maximum)
{
    const double ratio = static_cast<double>(qBound(1, sliderValue, kVisualizationSliderSteps)) /
                         static_cast<double>(kVisualizationSliderSteps);
    return std::max(visualizationMinimumWidth(minimum, maximum),
                    ratio * visualizationRange(minimum, maximum));
}

struct MotorAxisSafetyConfig
{
    /*
     * 每个轴的软件保护范围。
     * 这里的 min/max 用于阻止明显危险或误输入的运动命令，不替代控制器硬限位。
     */
    const char* label;
    double minPosition;
    double maxPosition;
    double maxVelocity;
    double maxAcceleration;
};

const std::array<MotorAxisSafetyConfig, kMotorAxisCountConst> kMotorAxisSafetyConfigs = {{
    {"X", -1000.0, 1000.0, 200.0, 1000.0},
    {"Y", -1000.0, 1000.0, 200.0, 1000.0},
    {"Z", -1000.0, 1000.0, 200.0, 1000.0},
    {"A", -360.0, 360.0, 180.0, 720.0},
    {"B", -360.0, 360.0, 180.0, 720.0},
    {"C", -360.0, 360.0, 180.0, 720.0},
}};

const MotorAxisSafetyConfig& motorAxisSafetyConfig(int axisId)
{
    Q_ASSERT(axisId >= 0 && axisId < kMotorAxisCountConst);
    return kMotorAxisSafetyConfigs[static_cast<std::size_t>(axisId)];
}

QString motorAxisName(int axisId)
{
    static const QStringList axisNames = {
        QStringLiteral("X"),
        QStringLiteral("Y"),
        QStringLiteral("Z"),
        QStringLiteral("A"),
        QStringLiteral("B"),
        QStringLiteral("C")
    };

    if (axisId >= 0 && axisId < axisNames.size()) {
        return axisNames.at(axisId);
    }

    return QStringLiteral("Axis%1").arg(axisId);
}

double linkedAngleStepDeg(int projectionCount)
{
    return projectionCount > 0
        ? kLinkedScanAngleDeg / static_cast<double>(projectionCount)
        : 0.0;
}

bool isSupportedLinkedProjectionCount(int projectionCount)
{
    if (projectionCount <= 0) {
        return false;
    }

    // 同时保留高密度采集（360 的整数倍），并支持整度步距采集（360 的约数）。
    return (projectionCount % 360 == 0) || (360 % projectionCount == 0);
}

int linkedDiscardFrameCount(int frequencyFps)
{
    const int validFrequency = qMax(frequencyFps, 1);
    return qMax(1, static_cast<int>(std::ceil(
                       validFrequency * kLinkedPostSettleGuardMs / 1000.0)));
}

QString formatMotorFloat(float value)
{
    return QString::number(value, 'f', 3);
}

QString motorRunningText(qint32 runningState)
{
    return runningState != 0 ? QStringLiteral("运行中")
                             : QStringLiteral("停止");
}

QString reconstructionOutputFileNameForProjectionDir(const QString& projectionDirPath)
{
    QString baseName;
    const QString trimmedProjectionDirPath = projectionDirPath.trimmed();
    if (!trimmedProjectionDirPath.isEmpty()) {
        baseName = QFileInfo(QDir::cleanPath(trimmedProjectionDirPath)).fileName().trimmed();
    }

    if (baseName.isEmpty()) {
        baseName = QStringLiteral("reconstruction");
    }

    if (!baseName.endsWith(QStringLiteral(".mha"), Qt::CaseInsensitive)) {
        baseName += QStringLiteral(".mha");
    }

    return baseName;
}

QString reconstructionOutputDirForProjectionDir(const QString& projectionDirPath,
                                                const QString& workdirPath)
{
    if (!workdirPath.trimmed().isEmpty()) {
        return QDir(workdirPath).filePath(QStringLiteral("recon"));
    }

    QFileInfo projectionInfo(QDir::cleanPath(projectionDirPath));
    QDir parentDir = projectionInfo.dir();
    if (QString::compare(parentDir.dirName(), QStringLiteral("Others"), Qt::CaseInsensitive) == 0) {
        QDir workdirCandidate = parentDir;
        if (workdirCandidate.cdUp()) {
            return workdirCandidate.filePath(QStringLiteral("recon"));
        }
    }

    if (!parentDir.path().isEmpty() && parentDir.path() != QStringLiteral(".")) {
        return parentDir.filePath(QStringLiteral("recon"));
    }

    return QDir::current().filePath(QStringLiteral("recon"));
}

QString reconstructionOutputPathForProjectionDir(const QString& projectionDirPath,
                                                 const QString& workdirPath)
{
    return QDir(reconstructionOutputDirForProjectionDir(projectionDirPath, workdirPath))
        .filePath(reconstructionOutputFileNameForProjectionDir(projectionDirPath));
}

QString reconstructionFileNameForSelectedDir(const QString& currentOutputPath,
                                             const QString& projectionDirPath)
{
    QString fileName = QFileInfo(currentOutputPath).fileName().trimmed();
    if (fileName.isEmpty()) {
        fileName = reconstructionOutputFileNameForProjectionDir(projectionDirPath);
    }

    if (!fileName.endsWith(QStringLiteral(".mha"), Qt::CaseInsensitive)) {
        fileName += QStringLiteral(".mha");
    }

    return fileName;
}

QString formatMotorHomeState(double commandPosition,
                             double actualPosition,
                             qint32 runningState)
{
    const bool atZero = runningState == 0 &&
                        std::abs(commandPosition) <= kMotorZeroPositionTolerance &&
                        std::abs(actualPosition) <= kMotorZeroPositionTolerance;
    return atZero
        ? QStringLiteral("已归零")
        : QStringLiteral("未归零");
}

QString motorRangeText(const MotorAxisSafetyConfig& config)
{
    return QStringLiteral("[%1, %2]")
        .arg(QString::number(config.minPosition, 'f', 3))
        .arg(QString::number(config.maxPosition, 'f', 3));
}
}

MainWindow::MainWindow(QWidget *parent)
    : QMainWindow(parent)
    , ui(new Ui::HNUCT)
{
    ui->setupUi(this);
    setWindowTitle(QStringLiteral("湖南大学微焦点工业CT"));
    qApp->setStyleSheet(buildAppStyleSheet());

    /*
     * 采集落盘固定放到独立线程里，避免保存大尺寸原始图像时阻塞主界面。
     * MainWindow 只负责发出保存请求，不直接执行磁盘 I/O。
     */
    m_saveThread = new QThread(this);
    m_saveWorker = new AcquisitionSaveWorker();
    m_saveWorker->moveToThread(m_saveThread);

    connect(m_saveThread, &QThread::finished,
            m_saveWorker, &QObject::deleteLater);
    connect(this, &MainWindow::saveAcquiredFrame,
            m_saveWorker, &AcquisitionSaveWorker::saveFrame,
            Qt::QueuedConnection);
    connect(m_saveWorker, &AcquisitionSaveWorker::saveFailed, this,
            [this](const QString& msg) {
                qWarning() << "[AcquireSaveWorker]" << msg;
                if (linkedAcquisitionActive()) {
                    // 联动保存失败由带 sequenceNo 的 frameSaveFailed 精确处理。
                    return;
                }
                updateAcquireStatusText(QStringLiteral("图像保存失败: %1").arg(msg));
                if (m_acquireState == AcquireState::StartingContinuous ||
                    m_acquireState == AcquireState::Continuous) {
                    stopDetectorAcquisition(false);
                }
            });
    connect(m_saveWorker, &AcquisitionSaveWorker::frameSaved,
            this, &MainWindow::onAcquireFrameSaved);
    connect(m_saveWorker, &AcquisitionSaveWorker::frameSaveFailed,
            this, &MainWindow::onAcquireFrameSaveFailed);
    connect(m_saveWorker, &AcquisitionSaveWorker::frameQueued, this,
            [this](int sequenceNo, int detectorFrameNo, int pending) {
                Q_UNUSED(detectorFrameNo);
                Q_UNUSED(pending);
                if (!m_acquireSessionDir.isEmpty()) {
                    m_acquireQueuedFrames = qMax(m_acquireQueuedFrames, sequenceNo);
                }
            });
    connect(m_saveWorker, &AcquisitionSaveWorker::continuousFrameLimitReached, this,
            [this](int frameCount) {
                if (linkedAcquisitionActive() ||
                    !m_currentSessionContinuous ||
                    (m_acquireState != AcquireState::StartingContinuous &&
                     m_acquireState != AcquireState::Continuous)) {
                    return;
                }

                updateAcquireStatusText(
                    QStringLiteral("已采集 %1/%2 张，正在停止探测器并完成写盘...")
                        .arg(frameCount)
                        .arg(m_acquireSaveTarget));
                setAcquireState(AcquireState::Stopping);
            });

    m_saveThread->start();

    m_linkedAverageThread = new QThread(this);
    m_linkedAverageWorker = new LinkedAverageWorker();
    m_linkedAverageWorker->moveToThread(m_linkedAverageThread);
    connect(m_linkedAverageThread, &QThread::finished,
            m_linkedAverageWorker, &QObject::deleteLater);
    connect(m_linkedAverageWorker, &LinkedAverageWorker::averageReady,
            m_saveWorker,
            [this](quint64,
                   const QString& sessionDir,
                   int sequenceNo,
                   const QByteArray& averagedImage,
                   int width,
                   int height,
                   int bytesPerPixel) {
                m_saveWorker->enqueueFrame(sessionDir,
                                           sequenceNo,
                                           averagedImage,
                                           width,
                                           height,
                                           bytesPerPixel);
            },
            Qt::DirectConnection);
    connect(m_linkedAverageWorker, &LinkedAverageWorker::projectionAveraged,
            this, &MainWindow::onLinkedProjectionAveraged);
    connect(m_linkedAverageWorker, &LinkedAverageWorker::processingFailed,
            this, &MainWindow::onLinkedAverageFailed);
    connect(m_linkedAverageWorker, &LinkedAverageWorker::processingFailed,
            this, [this](quint64 sessionId, const QString& message) {
                if (!m_continuousAverageEnabled ||
                    sessionId != m_continuousAverageSessionId) {
                    return;
                }
                updateAcquireStatusText(
                    QStringLiteral("连续采集平均失败: %1").arg(message));
                stopDetectorAcquisition(false);
            });
    connect(m_linkedAverageWorker, &LinkedAverageWorker::sessionDrained,
            this, &MainWindow::onLinkedAverageDrained);
    connect(m_linkedAverageWorker, &LinkedAverageWorker::sessionDrained,
            this, [this](quint64 sessionId) {
                if (sessionId == m_continuousAverageSessionId) {
                    m_continuousAverageSessionId = 0;
                }
            });
    connect(m_linkedAverageWorker, &LinkedAverageWorker::queueDepthChanged,
            this, [this](int pending) {
                if (linkedAcquisitionBusy()) {
                    m_linkedAverageQueueDepth = pending;
                }
            });
    connect(m_linkedAverageWorker, &LinkedAverageWorker::continuousFrameAccepted,
            this, [this](int accepted, int frameCount) {
                if (!m_continuousAverageEnabled ||
                    frameCount != m_continuousSourceFrameTarget) {
                    return;
                }
                m_continuousAverageFramesAccepted = accepted;
                updateAcquireStatusText(
                    QStringLiteral("连续采集平均：已接收 %1/%2 张，完成后保存 1 张")
                        .arg(accepted)
                        .arg(frameCount));
            });
    connect(m_linkedAverageWorker, &LinkedAverageWorker::continuousFrameLimitReached,
            this, [this](int frameCount) {
                if (!m_continuousAverageEnabled ||
                    frameCount != m_continuousSourceFrameTarget ||
                    (m_acquireState != AcquireState::StartingContinuous &&
                     m_acquireState != AcquireState::Continuous)) {
                    return;
                }
                updateAcquireStatusText(
                    QStringLiteral("已接收 %1/%2 张，正在停止探测器并生成平均图...")
                        .arg(frameCount)
                        .arg(m_continuousSourceFrameTarget));
                setAcquireState(AcquireState::Stopping);
            });
    m_linkedAverageThread->start();

    /*
     * 初始状态下没有重建任务在跑，因此取消按钮保持禁用。
     * 取消逻辑采用协作式停止，只发出停止请求，不直接终止线程。
     */
    ui->btnReconCancel->setEnabled(false);
    auto* advancedRecon = new QPushButton(QStringLiteral("高级重建参数…"), ui->btnReconEx->parentWidget());
    advancedRecon->setObjectName(QStringLiteral("btnReconAdvanced"));
    advancedRecon->setMinimumHeight(40);
    advancedRecon->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    connect(advancedRecon, &QPushButton::clicked, this, [this] {
        if (m_reconThread) return;
        QDialog dialog(this);
        dialog.setWindowTitle(QStringLiteral("重建对照参数（单位 mm / 度）"));
        QFormLayout form(&dialog);
        QDoubleSpinBox i0;
        i0.setRange(0, 1e9); i0.setDecimals(6); i0.setValue(m_reconFixedI0);
        i0.setSpecialValueText(QStringLiteral("自动估计"));
        form.addRow(QStringLiteral("固定空气 I0（0=自动）"), &i0);
        QCheckBox origin(QStringLiteral("指定最终输出原点 X/Y/Z"));
        origin.setChecked(m_reconOverrideOrigin); form.addRow(&origin);
        QDoubleSpinBox coords[3];
        const char* names[] = {"X", "Y", "Z"};
        for (int axis=0; axis<3; ++axis) {
            coords[axis].setRange(-1e6, 1e6); coords[axis].setDecimals(6);
            coords[axis].setValue(m_reconOrigin[axis]);
            form.addRow(QString::fromLatin1(names[axis]), &coords[axis]);
        }
        QCheckBox angle(QStringLiteral("指定面内旋转角（覆盖标定角）"));
        angle.setChecked(m_reconOverrideInPlane); form.addRow(&angle);
        QDoubleSpinBox inPlane;
        inPlane.setRange(-360, 360); inPlane.setDecimals(9); inPlane.setValue(m_reconInPlane);
        form.addRow(QStringLiteral("面内旋转角"), &inPlane);
        QComboBox angleDirection;
        angleDirection.addItem(QStringLiteral("沿用标定或默认"), 0);
        angleDirection.addItem(QStringLiteral("正向 0 → 360°"), 1);
        angleDirection.addItem(QStringLiteral("反向 0 → -360°"), -1);
        angleDirection.setCurrentIndex(angleDirection.findData(m_reconAngleDirection));
        form.addRow(QStringLiteral("重建角度方向"), &angleDirection);
        QDialogButtonBox buttons(QDialogButtonBox::Ok | QDialogButtonBox::Cancel);
        form.addRow(&buttons);
        connect(&buttons, &QDialogButtonBox::accepted, &dialog, &QDialog::accept);
        connect(&buttons, &QDialogButtonBox::rejected, &dialog, &QDialog::reject);
        if (dialog.exec() == QDialog::Accepted) {
            m_reconFixedI0=i0.value(); m_reconOverrideOrigin=origin.isChecked();
            for (int axis=0; axis<3; ++axis) m_reconOrigin[axis]=coords[axis].value();
            m_reconOverrideInPlane=angle.isChecked(); m_reconInPlane=inPlane.value();
            m_reconAngleDirection=angleDirection.currentData().toInt();
            ui->cbReconRawIntensity->setText(m_reconFixedI0 > 0.0
                ? QStringLiteral("原始强度：固定空气 I0=%1 后取负对数").arg(m_reconFixedI0, 0, 'g', 10)
                : QStringLiteral("原始强度：整批统一空气 I0 后取负对数"));
            updateReconstructionSummary();
        }
    });
    connect(ui->leProjFolder, &QLineEdit::textChanged,
            this, [this](const QString&) {
                updateReconstructionSummary();
                if (!m_reconThread) {
                    ui->btnReconEx->setEnabled(true);
                    ui->btnReconCancel->setEnabled(false);
                }
            });
    connect(ui->leReconSavePath, &QLineEdit::textChanged,
            this, [this](const QString&) { updateReconstructionSummary(); });

    // 重建页的摘要面板跟随现有控件刷新，面板本身不保存第二份参数。
    connect(ui->cbReconAlgm, qOverload<int>(&QComboBox::currentIndexChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->rbCUDA, &QRadioButton::toggled,
            this, [this](bool) { updateReconstructionSummary(); });
    connect(ui->rbCPU, &QRadioButton::toggled,
            this, [this](bool) { updateReconstructionSummary(); });
    connect(ui->cbReconRawIntensity, &QCheckBox::toggled,
            this, [this](bool) { updateReconstructionSummary(); });
    connect(ui->cbFDKFoV, &QCheckBox::toggled,
            this, [this](bool) { updateReconstructionSummary(); });
    connect(ui->cbSARTFoV, &QCheckBox::toggled,
            this, [this](bool) { updateReconstructionSummary(); });

    connect(ui->spinAngleNum, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->spinDetU, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->spinDetV, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->spinVolX, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->spinVolY, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->spinVolZ, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->spinSARTIter, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->spinSARTSubset, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });
    connect(ui->spinSARTTVIter, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateReconstructionSummary(); });

    connect(ui->dSpinSID, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinSDD, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinOffsetX, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinOffsetY, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinDetSpacingX, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinDetSpacingY, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinVolSpacingX, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinVolSpacingY, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinVolSpacingZ, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinFDKtrucCorrect, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinFDKhannCut, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinSARTLambda, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    connect(ui->dSpinSARTTVGamma, qOverload<double>(&QDoubleSpinBox::valueChanged),
            this, [this](double) { updateReconstructionSummary(); });
    if (!HnuctCudaCompiledIn()) {
        ui->rbCUDA->setEnabled(false);
        ui->rbCUDA->setToolTip(QStringLiteral("当前构建未启用 RTK CUDA，请重新配置并编译 HNUCT。"));
        ui->rbCPU->setChecked(true);
    }
    ui->cbReconRawIntensity->setText(
        QStringLiteral("原始强度：固定空气 I0=%1 后取负对数")
            .arg(m_reconFixedI0, 0, 'g', 10));
    refreshSerialPorts();
    initializeHomePageLayout();
    initializeMotorUi();
    initializeAcquireUi();
    initializeXRayUi();
    initializeVisualizationPage();
    m_systemCorrectWidget = new SystemCorrectWidget(ui->tabWidget);
    const int reconTabIndex = ui->tabWidget->indexOf(ui->tabRecon);
    if (reconTabIndex >= 0) {
        ui->tabWidget->insertTab(reconTabIndex, m_systemCorrectWidget, QStringLiteral("矫正页面"));
    } else {
        ui->tabWidget->addTab(m_systemCorrectWidget, QStringLiteral("矫正页面"));
    }
    connect(m_systemCorrectWidget, &SystemCorrectWidget::correctionResultReady,
            this, [this](const QJsonObject& result, int acquisitionDirection) {
                auto readDouble = [&result](const char* key, double* value) {
                    const QJsonValue jsonValue = result.value(QString::fromLatin1(key));
                    if (!jsonValue.isDouble()) {
                        return false;
                    }
                    *value = jsonValue.toDouble();
                    return true;
                };

                double dso = 0.0;
                double dsd = 0.0;
                double offsetU = 0.0;
                double offsetV = 0.0;
                QStringList missing;
                if (!readDouble("DSO", &dso)) {
                    missing << QStringLiteral("DSO");
                }
                if (!readDouble("DSD", &dsd)) {
                    missing << QStringLiteral("DSD");
                }
                if (!readDouble("offset_u_mm", &offsetU)) {
                    missing << QStringLiteral("offset_u_mm");
                }
                if (!readDouble("offset_v_mm", &offsetV)) {
                    missing << QStringLiteral("offset_v_mm");
                }

                if (!missing.isEmpty()) {
                    QMessageBox::warning(
                        this,
                        QStringLiteral("矫正结果不完整"),
                        QStringLiteral("结果 JSON 缺少字段: %1").arg(missing.join(QStringLiteral(", "))));
                    return;
                }

                ui->dSpinSID->setValue(dso);
                ui->dSpinSDD->setValue(dsd);
                // 厂商 result 的 U/V 正方向与 RTK ProjectionOffsetU/V 相反。
                ui->dSpinOffsetX->setValue(-offsetU);
                ui->dSpinOffsetY->setValue(-offsetV);

                const QJsonValue rotDegValue = result.value(QStringLiteral("rot_deg"));
                m_correctionInPlaneAngleDeg = rotDegValue.isDouble()
                    ? rotDegValue.toDouble()
                    : 0.0;
                m_correctionAcquisitionDirection = acquisitionDirection < 0 ? -1 : 1;
                m_hasAppliedCorrectionGeometry = true;

                ui->lbReconProgress->setText(
                    QStringLiteral("已按 RTK 约定应用矫正：U/V 取反，角度方向=%1，面内角=%2°")
                        .arg(-m_correctionAcquisitionDirection)
                        .arg(m_correctionInPlaneAngleDeg, 0, 'f', 4));
                updateReconstructionSummary();
            });
    initializeReconstructionPageLayout();
    updateReconstructionSummary();
}

MainWindow::~MainWindow()
{
    if (m_reconThread) {
        if (m_reconWorker) {
            m_reconWorker->requestStop();
        }
        m_reconThread->quit();
        m_reconThread->wait();
        m_reconWorker = nullptr;
        m_reconThread = nullptr;
    }

    on_btnDetectorDisconnect_clicked();
    cleanupXRayThread(true);
    on_btnMotorDisconnect_clicked();

    if (m_linkedAverageThread) {
        if (m_linkedAverageWorker) {
            m_linkedAverageWorker->endContinuousSession(m_continuousAverageSessionId);
            m_linkedAverageWorker->endSession(m_linkedSessionId);
            if (m_linkedAverageThread->isRunning()) {
                QMetaObject::invokeMethod(m_linkedAverageWorker,
                                          "flushPendingFrames",
                                          Qt::BlockingQueuedConnection);
            }
        }
        m_linkedAverageThread->quit();
        m_linkedAverageThread->wait();
        m_linkedAverageThread = nullptr;
        m_linkedAverageWorker = nullptr;
    }

    if (m_saveThread) {
        if (m_saveWorker) {
            m_saveWorker->endContinuousSession();
            if (m_saveThread->isRunning()) {
                QMetaObject::invokeMethod(m_saveWorker,
                                          "flushPendingFrames",
                                          Qt::BlockingQueuedConnection);
            }
        }
        m_saveThread->quit();
        m_saveThread->wait();
        m_saveThread = nullptr;
        m_saveWorker = nullptr;
    }

    if (m_workdirManager) {
        m_workdirManager->deleteLater();
        m_workdirManager = nullptr;
    }

    delete ui;
}

QString MainWindow::buildAppStyleSheet() const
{
    return QStringLiteral(
        "QMainWindow, QWidget#centralwidget {"
        "background-color: #edf2f8;"
        "}"
        "QWidget {"
        "color: #0f172a;"
        "font-family: 'Microsoft YaHei UI';"
        "}"
        "QTabWidget::pane {"
        "border: 1px solid #d6deea;"
        "background: #edf2f8;"
        "border-radius: 12px;"
        "top: -1px;"
        "}"
        "QTabBar::tab {"
        "background: #dfe7f1;"
        "color: #475569;"
        "border: 1px solid #cbd5e1;"
        "border-bottom: none;"
        "border-top-left-radius: 10px;"
        "border-top-right-radius: 10px;"
        "padding: 10px 22px;"
        "margin-right: 4px;"
        "}"
        "QTabBar::tab:selected {"
        "background: #ffffff;"
        "color: #0f172a;"
        "}"
        "QTabBar::tab:hover:!selected {"
        "background: #e8eef7;"
        "color: #1d4ed8;"
        "}"
        "QGroupBox {"
        "background: #ffffff;"
        "border: 1px solid #d6deea;"
        "border-radius: 12px;"
        "margin-top: 16px;"
        "padding-top: 12px;"
        "font-weight: 600;"
        "}"
        "QGroupBox::title {"
        "subcontrol-origin: margin;"
        "left: 14px;"
        "padding: 0 6px;"
        "color: #0f172a;"
        "}"
        "QLabel {"
        "color: #334155;"
        "background: transparent;"
        "}"
        "QLineEdit, QTextEdit, QPlainTextEdit, QComboBox, QSpinBox, QDoubleSpinBox {"
        "background: #f8fafc;"
        "color: #0f172a;"
        "border: 1px solid #cbd5e1;"
        "border-radius: 8px;"
        "padding: 6px 10px;"
        "selection-background-color: #60a5fa;"
        "}"
        "QLineEdit:focus, QTextEdit:focus, QPlainTextEdit:focus, QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus {"
        "border: 1px solid #2563eb;"
        "}"
        "QComboBox::drop-down, QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {"
        "border: none;"
        "background: transparent;"
        "width: 20px;"
        "}"
        "QPushButton {"
        "background: #ffffff;"
        "color: #0f172a;"
        "border: 1px solid #cbd5e1;"
        "border-radius: 8px;"
        "padding: 7px 14px;"
        "}"
        "QPushButton:hover {"
        "background: #eff6ff;"
        "border-color: #93c5fd;"
        "}"
        "QPushButton:pressed {"
        "background: #dbeafe;"
        "}"
        "QPushButton:disabled {"
        "background: #f1f5f9;"
        "color: #94a3b8;"
        "border-color: #d6deea;"
        "}"
        "QCheckBox {"
        "spacing: 8px;"
        "}"
        "QCheckBox::indicator {"
        "width: 16px;"
        "height: 16px;"
        "border-radius: 4px;"
        "border: 1px solid #94a3b8;"
        "background: #ffffff;"
        "}"
        "QCheckBox::indicator:checked {"
        "background: #2563eb;"
        "border-color: #2563eb;"
        "}"
        "QSlider::groove:horizontal {"
        "height: 6px;"
        "background: #dbe4f0;"
        "border-radius: 3px;"
        "}"
        "QSlider::sub-page:horizontal {"
        "background: #2563eb;"
        "border-radius: 3px;"
        "}"
        "QSlider::handle:horizontal {"
        "width: 14px;"
        "margin: -5px 0;"
        "background: #ffffff;"
        "border: 1px solid #2563eb;"
        "border-radius: 7px;"
        "}"
        "QScrollBar:vertical {"
        "background: #f1f5f9;"
        "width: 10px;"
        "margin: 0;"
        "}"
        "QScrollBar::handle:vertical {"
        "background: #cbd5e1;"
        "border-radius: 5px;"
        "min-height: 28px;"
        "}"
        "QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical,"
        "QScrollBar::add-page:vertical, QScrollBar::sub-page:vertical,"
        "QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal,"
        "QScrollBar::add-page:horizontal, QScrollBar::sub-page:horizontal {"
        "background: none;"
        "border: none;"
        "}"
        "QWidget#widgetVisImageViewer, QWidget#widgetVisHistogram {"
        "background: #ffffff;"
        "border: 1px solid #d6deea;"
        "border-radius: 12px;"
        "}"
        "QToolTip {"
        "background: #ffffff;"
        "color: #0f172a;"
        "border: 1px solid #cbd5e1;"
        "padding: 4px 8px;"
        "}");
}

void MainWindow::refreshSerialPorts()
{
    ui->comboMotorPort->clear();

    const auto ports = QSerialPortInfo::availablePorts();

    if (ports.empty())
    {
        ui->comboMotorPort->addItem("No serial port");
        return;
    }

    for (const QSerialPortInfo &info : ports)
    {
        QString displayName = info.portName();
        if (!info.description().isEmpty())
            displayName += " (" + info.description() + ")";

        ui->comboMotorPort->addItem(displayName, info.portName());
    }
}

void MainWindow::initializeHomePageLayout()
{
    /*
     * 主页面在 1600x1200 设计稿中可以完整排下三块设备面板，但现场窗口常只有
     * 约 1100x700。让整个页面纵向滚动，避免布局在高度不足时压缩并覆盖相邻标题。
     */
    ui->gridLayout_2->removeWidget(ui->groupBox_3);
    ui->gridLayout_2->removeWidget(ui->groupBox);
    ui->gridLayout_2->removeWidget(ui->groupBox_2);

    auto* scrollArea = new QScrollArea(ui->tabHome);
    scrollArea->setObjectName(QStringLiteral("homePageScrollArea"));
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    scrollArea->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);

    auto* content = new QWidget(scrollArea);
    content->setObjectName(QStringLiteral("homePageScrollContent"));
    content->setMinimumHeight(720);

    auto* layout = new QVBoxLayout(content);
    layout->setContentsMargins(6, 8, 6, 10);
    layout->setSpacing(16);

    ui->groupBox_3->setParent(content);
    ui->groupBox->setParent(content);
    ui->groupBox_2->setParent(content);

    ui->groupBox_3->setMinimumHeight(165);
    ui->groupBox_3->setMaximumHeight(190);
    ui->groupBox->setMinimumHeight(150);
    ui->groupBox->setMaximumHeight(150);
    ui->groupBox->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    ui->groupBox_2->setMinimumHeight(365);

    layout->addWidget(ui->groupBox_3, 0);
    layout->addWidget(ui->groupBox, 0);
    layout->addWidget(ui->groupBox_2, 1);

    scrollArea->setWidget(content);
    ui->gridLayout_2->setContentsMargins(0, 0, 0, 0);
    ui->gridLayout_2->setSpacing(0);
    ui->gridLayout_2->addWidget(scrollArea, 0, 0, 3, 1);
}

void MainWindow::initializeReconstructionPageLayout()
{
    /*
     * 重建页原来由 Qt Designer 生成的固定坐标控件组成，窗口放大后右侧会留下
     * 大块空白，顶部路径框和按钮也无法按比例伸展。这里在运行时重排同一批控件，
     * 不复制控件、不改变 objectName，保持现有槽函数和重建逻辑不变。
     */
    if (!ui || !ui->tabRecon || !ui->gridLayoutWidget_2) {
        return;
    }

    // Designer 初始布局只负责创建控件；重建页改由下面的响应式布局统一管理。
    if (ui->tabRecon->layout()) {
        delete ui->tabRecon->layout();
    }

    auto* pageLayout = new QVBoxLayout(ui->tabRecon);
    pageLayout->setContentsMargins(14, 12, 14, 14);
    pageLayout->setSpacing(12);

    // QTabWidget 在设计稿中使用了较大的标签字号，不能让这个字号继续继承到
    // 重建参数控件，否则放大窗口后数值和单位会挤在一起。
    QFont reconFont = ui->tabRecon->font();
    reconFont.setPointSize(11);
    ui->tabRecon->setFont(reconFont);

    auto* taskRow = new QHBoxLayout;
    taskRow->setSpacing(10);
    taskRow->addWidget(ui->gridLayoutWidget_2, 1);

    auto* actionColumn = new QVBoxLayout;
    actionColumn->setSpacing(8);
    actionColumn->addWidget(ui->btnReconEx);
    actionColumn->addWidget(ui->btnReconCancel);

    QWidget* advancedWidget = ui->tabRecon->findChild<QWidget*>(QStringLiteral("btnReconAdvanced"));
    if (advancedWidget) {
        actionColumn->addWidget(advancedWidget);
    }
    actionColumn->addStretch(1);
    taskRow->addLayout(actionColumn, 0);
    taskRow->addWidget(ui->lbReconProgress, 0);
    pageLayout->addLayout(taskRow, 0);

    auto* contentRow = new QHBoxLayout;
    contentRow->setSpacing(14);

    auto* leftColumn = new QVBoxLayout;
    leftColumn->setSpacing(12);
    leftColumn->addWidget(ui->groupBox_7);
    leftColumn->addWidget(ui->groupBox_8);
    leftColumn->addWidget(ui->groupBox_9);
    leftColumn->addStretch(1);

    contentRow->addLayout(leftColumn, 1);
    contentRow->addWidget(ui->groupBox_4, 1);
    contentRow->addWidget(ui->groupBoxReconSummary, 1);
    pageLayout->addLayout(contentRow, 1);

    ui->gridLayoutWidget_2->setMinimumWidth(460);
    ui->gridLayoutWidget_2->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    ui->leProjFolder->setMinimumWidth(280);
    ui->leReconSavePath->setMinimumWidth(280);
    ui->btnSelectProjFolder->setMinimumWidth(108);
    ui->btSelectReconSavePath->setMinimumWidth(108);
    ui->btnReconEx->setMinimumSize(190, 58);
    ui->btnReconCancel->setMinimumSize(190, 58);
    ui->btnReconEx->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    ui->btnReconCancel->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    ui->lbReconProgress->setMinimumWidth(240);
    ui->lbReconProgress->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);

    ui->label_8->setMinimumWidth(150);
    ui->label_10->setMinimumWidth(150);
    ui->labelCudaChunkHint->setWordWrap(true);
    ui->labelCudaChunkHint->setMinimumWidth(150);

    const auto tightenSpinBox = [](QAbstractSpinBox* spinBox) {
        spinBox->setMinimumHeight(34);
        spinBox->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    };
    tightenSpinBox(ui->dSpinSID);
    tightenSpinBox(ui->dSpinSDD);
    tightenSpinBox(ui->dSpinOffsetX);
    tightenSpinBox(ui->dSpinOffsetY);
    tightenSpinBox(ui->dSpinDetSpacingX);
    tightenSpinBox(ui->dSpinDetSpacingY);
    tightenSpinBox(ui->dSpinVolSpacingX);
    tightenSpinBox(ui->dSpinVolSpacingY);
    tightenSpinBox(ui->dSpinVolSpacingZ);
    tightenSpinBox(ui->dSpinFDKtrucCorrect);
    tightenSpinBox(ui->dSpinFDKhannCut);
    tightenSpinBox(ui->dSpinSARTLambda);
    tightenSpinBox(ui->dSpinSARTTVGamma);
    tightenSpinBox(ui->spinAngleNum);
    tightenSpinBox(ui->spinDetU);
    tightenSpinBox(ui->spinDetV);
    tightenSpinBox(ui->spinVolX);
    tightenSpinBox(ui->spinVolY);
    tightenSpinBox(ui->spinVolZ);
    tightenSpinBox(ui->spinSARTIter);
    tightenSpinBox(ui->spinSARTSubset);
    tightenSpinBox(ui->spinSARTTVIter);

    // 保留 hetao03 几何基线所需的 4 位小数，避免界面显示时丢失校准精度。
    ui->dSpinSID->setDecimals(4);
    ui->dSpinSDD->setDecimals(4);
    ui->dSpinOffsetX->setDecimals(4);
    ui->dSpinOffsetY->setDecimals(4);
    ui->dSpinDetSpacingX->setDecimals(4);
    ui->dSpinDetSpacingY->setDecimals(4);

    if (advancedWidget) {
        advancedWidget->setMinimumWidth(190);
        advancedWidget->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    }

    const auto stretchGroup = [](QGroupBox* group) {
        group->setMinimumWidth(0);
        group->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    };
    stretchGroup(ui->groupBox_7);
    stretchGroup(ui->groupBox_8);
    stretchGroup(ui->groupBox_9);
    stretchGroup(ui->groupBox_4);
    stretchGroup(ui->groupBoxReconSummary);

    resizeReconstructionHeader();
}

void MainWindow::resizeReconstructionHeader()
{
    if (!ui || !ui->tabRecon || !ui->gridLayoutWidget_2 || !ui->lbReconProgress) {
        return;
    }

    // 状态标签只显示一行短状态，不应占据顶部的大块伸展空间。
    const int pageWidth = ui->tabRecon->contentsRect().width();
    const int reservedStatusWidth = qBound(220, pageWidth / 7, 300);
    ui->lbReconProgress->setMinimumWidth(reservedStatusWidth);
    ui->lbReconProgress->setMaximumWidth(reservedStatusWidth);
    ui->lbReconProgress->setWordWrap(false);
    ui->lbReconProgress->setAlignment(Qt::AlignLeft | Qt::AlignVCenter);

    // 路径区获得剩余宽度，避免目录输入框在放大后仍然短小。
    ui->gridLayoutWidget_2->setMinimumWidth(qMax(680, pageWidth - reservedStatusWidth - 250));
}

void MainWindow::initializeMotorUi()
{
    qRegisterMetaType<QVector<float>>("QVector<float>");
    qRegisterMetaType<QVector<qint32>>("QVector<qint32>");
    qRegisterMetaType<QVector<quint32>>("QVector<quint32>");

    m_motorConnectionStatusValueLabel = ui->lbMotorConnectionStatusValue;
    m_motorOperationStatusValueLabel = ui->lbMotorOperationStatusValue;
    m_motorAxesContainer = ui->motorAxesContainer;

    // 响应式布局接管原先的固定坐标，窗口缩放时状态区和轴表不再互相裁剪。
    auto* motorPanelLayout = new QVBoxLayout(ui->groupBox_2);
    motorPanelLayout->setContentsMargins(10, 32, 10, 10);
    motorPanelLayout->setSpacing(8);
    motorPanelLayout->addWidget(ui->horizontalLayoutWidget_2);
    motorPanelLayout->addWidget(ui->scrollMotorAxes, 1);
    ui->horizontalLayoutWidget_2->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    ui->scrollMotorAxes->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    ui->comboMotorPort->setMinimumWidth(280);
    ui->btnMotorConnect->setMinimumWidth(80);
    ui->btnMotorDisconnect->setMinimumWidth(80);
    ui->labelMotorConnectionStatus->setText(QStringLiteral("连接状态"));
    ui->labelMotorOperationStatus->setText(QStringLiteral("操作状态"));
    ui->lbMotorConnectionStatusValue->setMinimumWidth(90);
    ui->lbMotorOperationStatusValue->setMinimumWidth(420);
    ui->lbMotorOperationStatusValue->setWordWrap(true);

    QFont motorToolbarFont = ui->horizontalLayoutWidget_2->font();
    motorToolbarFont.setPointSize(12);
    const auto motorToolbarChildren = ui->horizontalLayoutWidget_2->findChildren<QWidget*>();
    for (QWidget* child : motorToolbarChildren) {
        child->setFont(motorToolbarFont);
    }

    QFont compactFont = ui->groupBox_2->font();
    compactFont.setPointSize(10);

    QFont headerFont = compactFont;
    headerFont.setBold(true);

    auto* axesLayout = new QGridLayout(m_motorAxesContainer);
    axesLayout->setContentsMargins(4, 4, 4, 4);
    axesLayout->setHorizontalSpacing(8);
    axesLayout->setVerticalSpacing(6);

    const QStringList headers = {
        QStringLiteral("轴"),
        QStringLiteral("指令位置"),
        QStringLiteral("实际位置"),
        QStringLiteral("速度"),
        QStringLiteral("运行"),
        QStringLiteral("归零"),
        QStringLiteral("绝对目标"),
        QStringLiteral("相对距离"),
        QStringLiteral("运动速度"),
        QStringLiteral("加速度"),
        QStringLiteral("操作")
    };

    for (int column = 0; column < headers.size(); ++column) {
        auto* headerLabel = new QLabel(headers.at(column), m_motorAxesContainer);
        headerLabel->setAlignment(Qt::AlignCenter);
        headerLabel->setFont(headerFont);
        axesLayout->addWidget(headerLabel, 0, column);
    }

    auto createStatusLabel = [&](const QString& text) {
        auto* label = new QLabel(text, m_motorAxesContainer);
        label->setAlignment(Qt::AlignCenter);
        label->setMinimumWidth(78);
        label->setFont(compactFont);
        return label;
    };

    auto createSpinBox = [&](double minimum, double maximum, double value) {
        auto* spinBox = new QDoubleSpinBox(m_motorAxesContainer);
        spinBox->setRange(minimum, maximum);
        spinBox->setDecimals(3);
        spinBox->setSingleStep(0.1);
        spinBox->setValue(value);
        spinBox->setAlignment(Qt::AlignRight);
        spinBox->setMinimumWidth(88);
        spinBox->setFont(compactFont);
        return spinBox;
    };

    auto createButton = [&](const QString& text) {
        auto* button = new QPushButton(text, m_motorAxesContainer);
        button->setFont(compactFont);
        button->setMinimumWidth(62);
        return button;
    };

    for (int axisId = 0; axisId < kMotorAxisCount; ++axisId) {
        const int row = axisId + 1;
        auto& axisWidgets = m_motorAxisWidgets[axisId];
        const auto& safetyConfig = motorAxisSafetyConfig(axisId);
        const double relativeRange = safetyConfig.maxPosition - safetyConfig.minPosition;

        auto* axisNameLabel = new QLabel(motorAxisName(axisId), m_motorAxesContainer);
        axisNameLabel->setAlignment(Qt::AlignCenter);
        axisNameLabel->setFont(headerFont);

        axisWidgets.commandPosValue = createStatusLabel(QStringLiteral("--"));
        axisWidgets.actualPosValue = createStatusLabel(QStringLiteral("--"));
        axisWidgets.speedValue = createStatusLabel(QStringLiteral("--"));
        axisWidgets.runningValue = createStatusLabel(QStringLiteral("离线"));
        axisWidgets.homeValue = createStatusLabel(QStringLiteral("--"));
        axisWidgets.absPosSpin = createSpinBox(safetyConfig.minPosition, safetyConfig.maxPosition, 0.0);
        axisWidgets.relDistSpin = createSpinBox(-relativeRange, relativeRange, 0.0);
        axisWidgets.velocitySpin = createSpinBox(kMotorMinVelocity, safetyConfig.maxVelocity, 1.0);
        axisWidgets.accelerationSpin = createSpinBox(kMotorMinAcceleration, safetyConfig.maxAcceleration, 0.0);

        axisWidgets.absPosSpin->setToolTip(
            QStringLiteral("Software range %1").arg(motorRangeText(safetyConfig)));
        axisWidgets.relDistSpin->setToolTip(
            QStringLiteral("Projected target stays inside %1").arg(motorRangeText(safetyConfig)));
        axisWidgets.velocitySpin->setToolTip(
            QStringLiteral("Allowed range: %1 ~ %2")
                .arg(QString::number(kMotorMinVelocity, 'f', 3))
                .arg(QString::number(safetyConfig.maxVelocity, 'f', 3)));
        axisWidgets.accelerationSpin->setToolTip(
            QStringLiteral("Allowed range: %1 ~ %2")
                .arg(QString::number(kMotorMinAcceleration, 'f', 3))
                .arg(QString::number(safetyConfig.maxAcceleration, 'f', 3)));

        auto* actionsWidget = new QWidget(m_motorAxesContainer);
        auto* actionsLayout = new QHBoxLayout(actionsWidget);
        actionsLayout->setContentsMargins(0, 0, 0, 0);
        actionsLayout->setSpacing(4);

        axisWidgets.seekZeroButton = createButton(QStringLiteral("归零"));
        axisWidgets.cancelSeekZeroButton = createButton(QStringLiteral("取消"));
        axisWidgets.absMoveButton = createButton(QStringLiteral("绝对移动"));
        axisWidgets.relMoveButton = createButton(QStringLiteral("相对移动"));
        axisWidgets.stopButton = createButton(QStringLiteral("停止"));
        axisWidgets.emergencyStopButton = createButton(QStringLiteral("急停"));
        axisWidgets.absMoveButton->setMinimumWidth(78);
        axisWidgets.relMoveButton->setMinimumWidth(78);

        actionsLayout->addWidget(axisWidgets.seekZeroButton);
        actionsLayout->addWidget(axisWidgets.cancelSeekZeroButton);
        actionsLayout->addWidget(axisWidgets.absMoveButton);
        actionsLayout->addWidget(axisWidgets.relMoveButton);
        actionsLayout->addWidget(axisWidgets.stopButton);
        actionsLayout->addWidget(axisWidgets.emergencyStopButton);

        axesLayout->addWidget(axisNameLabel, row, 0);
        axesLayout->addWidget(axisWidgets.commandPosValue, row, 1);
        axesLayout->addWidget(axisWidgets.actualPosValue, row, 2);
        axesLayout->addWidget(axisWidgets.speedValue, row, 3);
        axesLayout->addWidget(axisWidgets.runningValue, row, 4);
        axesLayout->addWidget(axisWidgets.homeValue, row, 5);
        axesLayout->addWidget(axisWidgets.absPosSpin, row, 6);
        axesLayout->addWidget(axisWidgets.relDistSpin, row, 7);
        axesLayout->addWidget(axisWidgets.velocitySpin, row, 8);
        axesLayout->addWidget(axisWidgets.accelerationSpin, row, 9);
        axesLayout->addWidget(actionsWidget, row, 10);

        connect(axisWidgets.seekZeroButton, &QPushButton::clicked, this,
                [this, axisId]() { requestMotorSeekZero(axisId); });
        connect(axisWidgets.cancelSeekZeroButton, &QPushButton::clicked, this,
                [this, axisId]() { requestMotorCancelSeekZero(axisId); });
        connect(axisWidgets.absMoveButton, &QPushButton::clicked, this,
                [this, axisId]() { requestMotorAbsMove(axisId); });
        connect(axisWidgets.relMoveButton, &QPushButton::clicked, this,
                [this, axisId]() { requestMotorRelMove(axisId); });
        connect(axisWidgets.stopButton, &QPushButton::clicked, this,
                [this, axisId]() { requestMotorStop(axisId); });
        connect(axisWidgets.emergencyStopButton, &QPushButton::clicked, this,
                [this, axisId]() { requestMotorEmergencyStop(axisId); });
    }

    axesLayout->setColumnStretch(10, 1);
    // 滚动区较高时，把多余高度留在六轴数据下方，避免表头行被纵向拉伸。
    axesLayout->setRowStretch(kMotorAxisCount + 1, 1);
    m_motorAxesContainer->setMinimumWidth(1450);
    m_motorConnectionStatusValueLabel->setText(QStringLiteral("未连接"));
    setMotorOperationStatusText(QStringLiteral("空闲"));
    resetMotorStatusUi();
    updateMotorButtons();
}

void MainWindow::initializeAcquireUi()
{
    auto* detectorPanelLayout = new QVBoxLayout(ui->groupBox_3);
    detectorPanelLayout->setContentsMargins(14, 34, 14, 12);
    detectorPanelLayout->addWidget(ui->layoutWidgetAppConfig);
    ui->layoutWidgetAppConfig->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
    ui->gridLayout_3->setColumnStretch(1, 1);
    ui->leWorkDir->setMinimumWidth(520);
    ui->cbAppMode->setMinimumWidth(520);
    ui->btnSelectWorkDir->setMinimumWidth(110);
    ui->btnChangeAppMode->setMinimumWidth(110);
    ui->btnDetectorConnect->setMinimumWidth(80);
    ui->btnDetectorDisconnect->setMinimumWidth(80);

    auto* detectorConnectionStatusLabel = new QLabel(QStringLiteral("连接状态"), ui->layoutWidgetAppConfig);
    m_detectorConnectionStatusValueLabel = new QLabel(ui->layoutWidgetAppConfig);
    m_detectorConnectionStatusValueLabel->setMinimumWidth(80);
    m_detectorConnectionStatusValueLabel->setAlignment(Qt::AlignCenter);
    ui->gridLayout_3->addWidget(detectorConnectionStatusLabel, 1, 3);
    ui->gridLayout_3->addWidget(m_detectorConnectionStatusValueLabel, 1, 4);
    setDetectorConnectionStatusText(QStringLiteral("未连接"));

    ui->lbAcquirePreview->setAlignment(Qt::AlignCenter);
    // QLabel 的默认尺寸提示会随 setPixmap() 改变；忽略内容尺寸，让预览框由页面布局决定。
    ui->lbAcquirePreview->setMinimumSize(0, 0);
    ui->lbAcquirePreview->setSizePolicy(QSizePolicy::Ignored, QSizePolicy::Ignored);
    ui->lbAcquirePreview->setText(QStringLiteral("暂无图像"));
    ui->lbAcquirePreview->setScaledContents(false);
    ui->lbAcquirePreview->setMouseTracking(true);
    ui->lbAcquirePreview->installEventFilter(this);
    ui->lbAcquirePreview->setToolTip(
        QStringLiteral("单帧或实时预览：按住鼠标右键左右拖动调窗宽、上下拖动调窗位；右键双击恢复自动显示。"));

    ui->leAcquireSaveDir->setReadOnly(true);
    ui->leAcquireSessionDir->setReadOnly(true);

    m_btnGenerateOffsetTemplate = new QPushButton(QStringLiteral("制作 Offset 模板"), ui->groupBoxAcquireCorrection);
    m_btnGenerateOffsetTemplate->setToolTip(QStringLiteral("在暗场条件下调用探测器 SDK 生成当前模式的 Offset 模板"));
    ui->horizontalLayoutAcquireCorrection->addWidget(m_btnGenerateOffsetTemplate);
    connect(m_btnGenerateOffsetTemplate, &QPushButton::clicked,
            this, &MainWindow::startOffsetTemplateGeneration);

    // 普通采集拆成两行：单帧/停止互为一组，连续张数/开始/平均互为一组。
    ui->cbAcquireAverage->setText(QStringLiteral("平均"));
    ui->horizontalLayoutAcquireButtons->removeWidget(ui->labelAcquireSaveCount);
    ui->horizontalLayoutAcquireButtons->removeWidget(ui->spinAcquireSaveCount);
    ui->horizontalLayoutAcquireButtons->removeWidget(ui->btnAcquireStart);
    ui->horizontalLayoutAcquireButtons->removeWidget(ui->cbAcquireAverage);
    ui->horizontalLayoutAcquireButtons->setStretch(0, 1);
    ui->horizontalLayoutAcquireButtons->setStretch(1, 1);

    auto* continuousAcquireLayout = new QHBoxLayout();
    continuousAcquireLayout->setContentsMargins(0, 0, 0, 0);
    continuousAcquireLayout->addWidget(ui->labelAcquireSaveCount);
    continuousAcquireLayout->addWidget(ui->spinAcquireSaveCount);
    continuousAcquireLayout->addWidget(ui->btnAcquireStart, 1);
    continuousAcquireLayout->addWidget(ui->cbAcquireAverage);
    ui->gridLayoutAcquireControl->addLayout(continuousAcquireLayout, 3, 0, 1, 3);

    ui->gridLayoutAcquireControl->removeWidget(ui->groupBoxLinkedAcquire);
    ui->gridLayoutAcquireControl->addWidget(ui->groupBoxLinkedAcquire, 4, 0, 1, 3);
    ui->gridLayoutAcquireControl->removeWidget(ui->lbAcquireStatus);
    ui->gridLayoutAcquireControl->addWidget(ui->lbAcquireStatus, 5, 0, 1, 3);
    ui->gridLayoutAcquireControl->removeWidget(ui->lbAcquireFrameInfo);
    ui->gridLayoutAcquireControl->addWidget(ui->lbAcquireFrameInfo, 6, 0, 1, 3);

    // 联动参数保持两组并排，让左侧面板可以继续收窄，为预览让出宽度。
    auto moveLinkedWidget = [this](QWidget* widget, int row, int column,
                                   int rowSpan = 1, int columnSpan = 1) {
        ui->gridLayoutLinkedAcquire->removeWidget(widget);
        ui->gridLayoutLinkedAcquire->addWidget(widget, row, column, rowSpan, columnSpan);
    };
    moveLinkedWidget(ui->labelLinkedAcquireAxis, 0, 0);
    moveLinkedWidget(ui->comboLinkedAcquireAxis, 0, 1);
    moveLinkedWidget(ui->labelLinkedProjectionCount, 0, 2);
    moveLinkedWidget(ui->spinLinkedProjectionCount, 0, 3);
    moveLinkedWidget(ui->labelLinkedStartPos, 1, 0);
    moveLinkedWidget(ui->dSpinLinkedStartPos, 1, 1);
    moveLinkedWidget(ui->labelLinkedStep, 1, 2);
    moveLinkedWidget(ui->dSpinLinkedStep, 1, 3);
    moveLinkedWidget(ui->labelLinkedVelocity, 2, 0);
    moveLinkedWidget(ui->dSpinLinkedVelocity, 2, 1);
    moveLinkedWidget(ui->labelLinkedAcceleration, 2, 2);
    moveLinkedWidget(ui->dSpinLinkedAcceleration, 2, 3);
    moveLinkedWidget(ui->labelLinkedTolerance, 3, 0);
    moveLinkedWidget(ui->dSpinLinkedTolerance, 3, 1);
    moveLinkedWidget(ui->labelLinkedTimeout, 3, 2);
    moveLinkedWidget(ui->spinLinkedTimeoutMs, 3, 3);
    moveLinkedWidget(ui->labelLinkedAverageCount, 4, 0);
    moveLinkedWidget(ui->spinLinkedAverageCount, 4, 1);
    moveLinkedWidget(ui->btnLinkedAcquireStart, 5, 0, 1, 2);
    moveLinkedWidget(ui->lbLinkedAcquireStatus, 5, 2, 1, 2);
    ui->gridLayoutLinkedAcquire->setColumnStretch(1, 1);
    ui->gridLayoutLinkedAcquire->setColumnStretch(3, 1);

    ui->horizontalLayoutAcquirePage->setStretch(0, 1);
    ui->horizontalLayoutAcquirePage->setStretch(1, 1);

    m_acquirePreviewRangeLabel = new QLabel(ui->groupBoxAcquirePreview);
    m_acquirePreviewRangeLabel->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    m_acquirePreviewRangeLabel->setToolTip(
        QStringLiteral("当前预览抽样用于灰度拉伸的最小值和最大值"));
    QFont rangeFont = m_acquirePreviewRangeLabel->font();
    rangeFont.setPointSize(9);
    m_acquirePreviewRangeLabel->setFont(rangeFont);
    m_acquirePreviewRangeLabel->setContentsMargins(2, 3, 2, 3);
    m_acquirePreviewRangeLabel->setMinimumHeight(QFontMetrics(rangeFont).height() + 12);
    m_acquirePreviewRangeLabel->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    ui->verticalLayoutAcquirePreview->insertWidget(0, m_acquirePreviewRangeLabel);

    ui->comboLinkedAcquireAxis->clear();
    for (int axisId = 0; axisId < kLinkedMotorAxisCount; ++axisId) {
        ui->comboLinkedAcquireAxis->addItem(motorAxisName(axisId), axisId);
    }
    ui->comboLinkedAcquireAxis->setCurrentIndex(qMin(2, ui->comboLinkedAcquireAxis->count() - 1));
    ui->spinLinkedProjectionCount->setRange(1, 36000);
    ui->spinLinkedProjectionCount->setSingleStep(1);
    ui->spinLinkedProjectionCount->setToolTip(
        QStringLiteral("支持 360 的约数或整数倍；例如 120 张对应 3°，720 张对应 0.5°"));
    ui->labelLinkedStep->setText(QStringLiteral("角度步距"));
    ui->dSpinLinkedStep->setReadOnly(true);
    ui->dSpinLinkedStep->setDecimals(6);
    ui->dSpinLinkedStep->setToolTip(QStringLiteral("由 360 / 投影张数 自动计算"));
    connect(ui->spinLinkedProjectionCount, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateLinkedAutoStepDisplay(); });
    updateLinkedAutoStepDisplay();

    clearAcquirePreview();
    clearAcquireSession();

    ui->lbLinkedAcquireStatus->setText(QStringLiteral("联动采集未启动"));
    updateAcquireFrameInfoText(-1, m_currentMode.ImageWidth, m_currentMode.ImageHeight, kExpectedDetectorBytesPerPixel);
    setAcquireState(AcquireState::Disconnected);
    updateAcquireStatusText(QStringLiteral("探测器未连接"));
    updateLinkedAcquireControls();
}

void MainWindow::initializeXRayUi()
{
    auto* xrayPanelLayout = new QGridLayout(ui->groupBox);
    xrayPanelLayout->setContentsMargins(10, 28, 10, 8);
    xrayPanelLayout->setSpacing(6);
    xrayPanelLayout->addWidget(ui->horizontalLayoutWidget_3, 0, 0, Qt::AlignVCenter);
    xrayPanelLayout->setColumnStretch(0, 1);
    ui->horizontalLayoutWidget_3->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    QFont xrayContentFont = ui->groupBox->font();
    xrayContentFont.setPointSize(12);
    const auto xrayChildren = ui->groupBox->findChildren<QWidget*>();
    for (QWidget* child : xrayChildren) {
        child->setFont(xrayContentFont);
    }

    ui->leXRayExePath->setMinimumWidth(260);
    ui->leXRayExePath->setFont(QFont(ui->leXRayExePath->font().family(), 11));
    ui->leXRayExePath->setToolTip(ui->leXRayExePath->text());
    connect(ui->leXRayExePath, &QLineEdit::textChanged,
            ui->leXRayExePath, &QWidget::setToolTip);
    ui->gridLayout_6->setColumnStretch(0, 1);
    ui->btnSelectXRayExePath->setMinimumWidth(90);
    ui->btnXRayConnect->setMinimumWidth(90);
    ui->btnXRayDisconnect->setMinimumWidth(90);

    updateXRayButtons();
}

bool MainWindow::ensureMotorWorkerThread()
{
    /*
     * 电机线程按需创建。
     * 只有用户真正连接电机时才拉起 worker，避免程序启动时就占住串口/DLL 资源。
     */
    if (m_motorThread && m_motorWorker) {
        return true;
    }

    cleanupMotorThread(false);

    m_motorThread = new QThread(this);
    m_motorWorker = new MotorWorker();
    m_motorWorker->moveToThread(m_motorThread);

    connect(m_motorThread, &QThread::finished,
            m_motorWorker, &QObject::deleteLater);
    connect(m_motorWorker, &MotorWorker::connectedChanged,
            this, &MainWindow::onMotorConnectedChanged);
    connect(m_motorWorker, &MotorWorker::statusUpdated,
            this, &MainWindow::onMotorStatusUpdated);
    connect(m_motorWorker, &MotorWorker::operationFinished,
            this, &MainWindow::onMotorOperationFinished);
    connect(m_motorWorker, &MotorWorker::axisSettled,
            this, &MainWindow::onLinkedAxisSettled);
    connect(m_motorWorker, &MotorWorker::axisHomed,
            this, &MainWindow::onLinkedHomeFinished);
    connect(m_motorWorker, &MotorWorker::errorOccurred, this,
            [this](const QString& title, const QString& message) {
                QMessageBox::critical(this,
                                      title.isEmpty() ? QStringLiteral("Motor Error")
                                                      : title,
                                      message);
            });

    m_motorThread->start();
    return true;
}

void MainWindow::cleanupMotorThread(bool invokeShutdown)
{
    /*
     * 线程清理分两层：
     * 1. 可选地先让 worker 自己 shutdown，主动断开控制器；
     * 2. 再退出 QThread，回收 QObject。
     */
    if (!m_motorThread) {
        m_motorWorker = nullptr;
        return;
    }

    if (invokeShutdown && m_motorWorker && m_motorThread->isRunning()) {
        QMetaObject::invokeMethod(m_motorWorker, "shutdown",
                                  Qt::BlockingQueuedConnection);
    }

    if (m_motorThread->isRunning()) {
        m_motorThread->quit();
        m_motorThread->wait();
    }

    m_motorThread->deleteLater();
    m_motorThread = nullptr;
    m_motorWorker = nullptr;
}

void MainWindow::setAcquireState(AcquireState state)
{
    // 采集状态一律通过这里切换，保证按钮启停逻辑只依赖单一状态源。
    m_acquireState = state;
    updateAcquireButtons();
}

void MainWindow::updateMotorButtons()
{
    /*
     * 电机页按钮可用性完全由“线程是否存在 + 是否已连接 + 是否正在连接”决定。
     * 统一集中在这里更新，避免多个槽函数各自改按钮导致状态不一致。
     */
    const bool hasWorkerThread = (m_motorThread != nullptr && m_motorWorker != nullptr);
    const bool canConnect = !m_motorConnecting && !m_motorConnected;
    const bool canDisconnect = hasWorkerThread && !m_motorConnecting;

    ui->comboMotorPort->setEnabled(canConnect);
    ui->btnMotorConnect->setEnabled(canConnect);
    ui->btnMotorDisconnect->setEnabled(canDisconnect);

    for (auto& axisWidgets : m_motorAxisWidgets) {
        const bool linkedBusy = linkedAcquisitionActive();
        const bool canControl = m_motorConnected && !m_motorConnecting && !linkedBusy;
        const bool canStop = m_motorConnected && !m_motorConnecting;
        if (axisWidgets.absPosSpin) {
            axisWidgets.absPosSpin->setEnabled(canControl);
        }
        if (axisWidgets.relDistSpin) {
            axisWidgets.relDistSpin->setEnabled(canControl);
        }
        if (axisWidgets.velocitySpin) {
            axisWidgets.velocitySpin->setEnabled(canControl);
        }
        if (axisWidgets.accelerationSpin) {
            axisWidgets.accelerationSpin->setEnabled(canControl);
        }
        if (axisWidgets.seekZeroButton) {
            axisWidgets.seekZeroButton->setEnabled(canControl);
        }
        if (axisWidgets.cancelSeekZeroButton) {
            axisWidgets.cancelSeekZeroButton->setEnabled(canControl);
        }
        if (axisWidgets.absMoveButton) {
            axisWidgets.absMoveButton->setEnabled(canControl);
        }
        if (axisWidgets.relMoveButton) {
            axisWidgets.relMoveButton->setEnabled(canControl);
        }
        if (axisWidgets.stopButton) {
            axisWidgets.stopButton->setEnabled(canStop);
        }
        if (axisWidgets.emergencyStopButton) {
            axisWidgets.emergencyStopButton->setEnabled(canStop);
        }
    }
}

bool MainWindow::validateMotorSeekZero(int axisId,
                                       double velocity,
                                       double acceleration,
                                       QString* error) const
{
    /*
     * 回零前的 UI 侧安全检查。
     * 这里只拦截明显不合理的参数和状态，真实回零成功与否仍以控制器反馈为准。
     */
    if (axisId < 0 || axisId >= kMotorAxisCount) {
        if (error) {
            *error = QStringLiteral("Invalid axis index.");
        }
        return false;
    }

    const auto& config = motorAxisSafetyConfig(axisId);
    if (!m_hasMotorStatusSnapshot) {
        if (error) {
            *error = QStringLiteral("Motor status is not available yet. Wait for the first status refresh.");
        }
        return false;
    }

    const double speedMagnitude = std::abs(velocity);
    if (speedMagnitude < kMotorMinVelocity || speedMagnitude > config.maxVelocity) {
        if (error) {
            *error = QStringLiteral("Axis %1 home speed must stay within [%2, %3].")
                         .arg(config.label)
                         .arg(QString::number(kMotorMinVelocity, 'f', 3))
                         .arg(QString::number(config.maxVelocity, 'f', 3));
        }
        return false;
    }

    if (acceleration < kMotorMinAcceleration || acceleration > config.maxAcceleration) {
        if (error) {
            *error = QStringLiteral("Axis %1 acceleration must stay within [%2, %3].")
                         .arg(config.label)
                         .arg(QString::number(kMotorMinAcceleration, 'f', 3))
                         .arg(QString::number(config.maxAcceleration, 'f', 3));
        }
        return false;
    }

    if (m_hasMotorStatusSnapshot && m_lastMotorRunningStates[axisId] != 0) {
        if (error) {
            *error = QStringLiteral("Axis %1 is still moving. Stop it before homing.")
                         .arg(config.label);
        }
        return false;
    }

    return true;
}

bool MainWindow::validateMotorMove(int axisId,
                                   bool relativeMove,
                                   double targetOrDistance,
                                   double velocity,
                                   double acceleration,
                                   QString* error) const
{
    /*
     * 所有绝对/相对运动命令先经过统一校验。
     * 目的不是替代硬限位，而是在命令发出去之前就阻止越界和重复运动。
     */
    if (axisId < 0 || axisId >= kMotorAxisCount) {
        if (error) {
            *error = QStringLiteral("Invalid axis index.");
        }
        return false;
    }

    const auto& config = motorAxisSafetyConfig(axisId);
    if (!m_hasMotorStatusSnapshot) {
        if (error) {
            *error = QStringLiteral("Motor status is not available yet. Wait for the first status refresh.");
        }
        return false;
    }

    if (velocity < kMotorMinVelocity || velocity > config.maxVelocity) {
        if (error) {
            *error = QStringLiteral("Axis %1 velocity must stay within [%2, %3].")
                         .arg(config.label)
                         .arg(QString::number(kMotorMinVelocity, 'f', 3))
                         .arg(QString::number(config.maxVelocity, 'f', 3));
        }
        return false;
    }

    if (acceleration < kMotorMinAcceleration || acceleration > config.maxAcceleration) {
        if (error) {
            *error = QStringLiteral("Axis %1 acceleration must stay within [%2, %3].")
                         .arg(config.label)
                         .arg(QString::number(kMotorMinAcceleration, 'f', 3))
                         .arg(QString::number(config.maxAcceleration, 'f', 3));
        }
        return false;
    }

    if (m_hasMotorStatusSnapshot && m_lastMotorRunningStates[axisId] != 0) {
        if (error) {
            *error = QStringLiteral("Axis %1 is still moving. Wait for it to stop before sending another move.")
                         .arg(config.label);
        }
        return false;
    }

    if (relativeMove) {
        if (std::abs(targetOrDistance) < 1e-6) {
            if (error) {
                *error = QStringLiteral("Relative distance cannot be zero.");
            }
            return false;
        }

        const double projectedTarget = static_cast<double>(m_lastMotorActualPos[axisId]) + targetOrDistance;
        if (projectedTarget < config.minPosition || projectedTarget > config.maxPosition) {
            if (error) {
                *error = QStringLiteral("Axis %1 projected target %2 is outside the software range %3.")
                             .arg(config.label)
                             .arg(QString::number(projectedTarget, 'f', 3))
                             .arg(motorRangeText(config));
            }
            return false;
        }

        return true;
    }

    if (targetOrDistance < config.minPosition || targetOrDistance > config.maxPosition) {
        if (error) {
            *error = QStringLiteral("Axis %1 target %2 is outside the software range %3.")
                         .arg(config.label)
                         .arg(QString::number(targetOrDistance, 'f', 3))
                         .arg(motorRangeText(config));
        }
        return false;
    }

    return true;
}

void MainWindow::syncReconstructionParametersFromProjectionDir()
{
    const QString projectionDirPath = ui->leProjFolder->text().trimmed();
    if (projectionDirPath.isEmpty())
        return;

    QDir projectionDir(projectionDirPath);
    if (!projectionDir.exists())
        return;

    const QStringList projectionFiles =
        projectionDir.entryList(QStringList() << QStringLiteral("*.mha") << QStringLiteral("*.MHA"),
                              QDir::Files,
                              QDir::Name);
    if (projectionFiles.isEmpty())
        return;

    ui->spinAngleNum->setValue(projectionFiles.size());

    int detU = 0;
    int detV = 0;
    if (readMhaDimSize(projectionDir.filePath(projectionFiles.first()), detU, detV)) {
        ui->spinDetU->setValue(detU);
        ui->spinDetV->setValue(detV);
    }

    updateReconstructionSummary();
}

void MainWindow::updateReconstructionSummary()
{
    if (!ui || !ui->lblReconSummary || !ui->lblReconBudget || !ui->lblReconWorkflow) {
        return;
    }

    /*
     * 右侧面板只做“执行前核对”和“运行中提示”，不复制一套新的参数控件。
     * 这样可以避免用户在两个地方修改同一参数，也让大体积重建的资源开销有一个
     * 直观的数量级参考。这里的内存值是输出体积/输入投影的静态估算，不冒充运行峰值。
     */
    ui->lblReconSummary->setTextFormat(Qt::PlainText);
    ui->lblReconBudget->setTextFormat(Qt::PlainText);
    ui->lblReconWorkflow->setTextFormat(Qt::PlainText);

    const auto formatNumber = [](double value, int decimals = 3) {
        return QString::number(value, 'f', decimals);
    };
    const auto formatBytes = [](quint64 bytes) {
        constexpr double kKiB = 1024.0;
        constexpr double kMiB = kKiB * 1024.0;
        constexpr double kGiB = kMiB * 1024.0;
        if (bytes >= static_cast<quint64>(kGiB)) {
            return QStringLiteral("%1 GiB").arg(static_cast<double>(bytes) / kGiB, 0, 'f', 2);
        }
        if (bytes >= static_cast<quint64>(kMiB)) {
            return QStringLiteral("%1 MiB").arg(static_cast<double>(bytes) / kMiB, 0, 'f', 1);
        }
        if (bytes >= static_cast<quint64>(kKiB)) {
            return QStringLiteral("%1 KiB").arg(static_cast<double>(bytes) / kKiB, 0, 'f', 1);
        }
        return QStringLiteral("%1 B").arg(bytes);
    };

    const QString projectionDir = ui->leProjFolder->text().trimmed();
    const QString outputPath = ui->leReconSavePath->text().trimmed();
    const QString algorithm = ui->cbReconAlgm->currentIndex() == 1
        ? QStringLiteral("SART")
        : QStringLiteral("FDK");
    const QString backend = ui->rbCUDA->isChecked()
        ? QStringLiteral("CUDA（显存分块可用）")
        : QStringLiteral("CPU");
    const QString rawIntensity = ui->cbReconRawIntensity->isChecked()
        ? (m_reconFixedI0 > 0.0
               ? QStringLiteral("原始强度 → 负对数，固定 I0=%1")
                     .arg(m_reconFixedI0, 0, 'g', 8)
               : QStringLiteral("原始强度 → 负对数，自动估计 I0"))
        : QStringLiteral("已是线积分，跳过负对数");

    QString summary;
    summary += QStringLiteral("投影目录：%1\n")
                   .arg(projectionDir.isEmpty()
                            ? QStringLiteral("未选择")
                            : QDir::toNativeSeparators(projectionDir));
    summary += QStringLiteral("数量 / 尺寸：%1 张 · %2 × %3\n")
                   .arg(ui->spinAngleNum->value())
                   .arg(ui->spinDetU->value())
                   .arg(ui->spinDetV->value());
    summary += QStringLiteral("像素间距：%1 × %2 mm\n")
                   .arg(formatNumber(ui->dSpinDetSpacingX->value(), 4))
                   .arg(formatNumber(ui->dSpinDetSpacingY->value(), 4));
    summary += QStringLiteral("几何：SID %1 mm · SDD %2 mm\n")
                   .arg(formatNumber(ui->dSpinSID->value(), 4))
                   .arg(formatNumber(ui->dSpinSDD->value(), 4));
    summary += QStringLiteral("偏置：X %1 · Y %2 mm\n")
                   .arg(formatNumber(ui->dSpinOffsetX->value(), 4))
                   .arg(formatNumber(ui->dSpinOffsetY->value(), 4));
    summary += QStringLiteral("算法：%1 · %2\n").arg(algorithm, backend);
    summary += QStringLiteral("数据处理：%1\n").arg(rawIntensity);
    summary += QStringLiteral("几何矫正：%1")
                   .arg(m_hasAppliedCorrectionGeometry
                            ? QStringLiteral("已应用标定结果")
                            : QStringLiteral("沿用当前输入参数"));
    ui->lblReconSummary->setText(summary);

    const quint64 volumeX = static_cast<quint64>(qMax(0, ui->spinVolX->value()));
    const quint64 volumeY = static_cast<quint64>(qMax(0, ui->spinVolY->value()));
    const quint64 volumeZ = static_cast<quint64>(qMax(0, ui->spinVolZ->value()));
    const quint64 voxelCount = volumeX * volumeY * volumeZ;
    const quint64 outputBytes = voxelCount * sizeof(float);
    const quint64 projectionBytes =
        static_cast<quint64>(qMax(0, ui->spinAngleNum->value())) *
        static_cast<quint64>(qMax(0, ui->spinDetU->value())) *
        static_cast<quint64>(qMax(0, ui->spinDetV->value())) *
        sizeof(quint16);

    QString budget;
    budget += QStringLiteral("输出体积：%1 × %2 × %3\n")
                  .arg(ui->spinVolX->value())
                  .arg(ui->spinVolY->value())
                  .arg(ui->spinVolZ->value());
    budget += QStringLiteral("体素间距：%1 × %2 × %3 mm\n")
                  .arg(formatNumber(ui->dSpinVolSpacingX->value(), 4))
                  .arg(formatNumber(ui->dSpinVolSpacingY->value(), 4))
                  .arg(formatNumber(ui->dSpinVolSpacingZ->value(), 4));
    budget += QStringLiteral("体素总数：%1\n")
                  .arg(QString::number(static_cast<qulonglong>(voxelCount)));
    budget += QStringLiteral("最终 float32 体积约：%1\n")
                  .arg(formatBytes(outputBytes));
    budget += QStringLiteral("投影数据约：%1\n")
                  .arg(formatBytes(projectionBytes));
    budget += QStringLiteral("提示：CUDA 显存不足时会走分块路径，峰值会随分块降低。");
    ui->lblReconBudget->setText(budget);

    QStringList workflow;
    workflow << (m_reconThread ? QStringLiteral("状态：运行中") : QStringLiteral("状态：待执行"));
    if (algorithm == QStringLiteral("FDK")) {
        workflow << QStringLiteral("FoV 掩膜：%1")
                        .arg(ui->cbFDKFoV->isChecked() ? QStringLiteral("开启") : QStringLiteral("关闭"));
        workflow << QStringLiteral("截断校正：%1 · Hann 截止：%2")
                        .arg(formatNumber(ui->dSpinFDKtrucCorrect->value(), 4))
                        .arg(formatNumber(ui->dSpinFDKhannCut->value(), 4));
    } else {
        workflow << QStringLiteral("迭代：%1 次 · 子集：%2")
                        .arg(ui->spinSARTIter->value())
                        .arg(ui->spinSARTSubset->value());
        workflow << QStringLiteral("TV：%1 次 · 步长：%2")
                        .arg(ui->spinSARTTVIter->value())
                        .arg(formatNumber(ui->dSpinSARTTVGamma->value(), 5));
    }
    if (m_reconOverrideOrigin || m_reconOverrideInPlane || m_reconAngleDirection != 0) {
        workflow << QStringLiteral("高级参数：已覆盖部分几何/方向设置");
    } else {
        workflow << QStringLiteral("高级参数：默认设置");
    }
    if (!outputPath.isEmpty()) {
        workflow << QStringLiteral("输出：%1").arg(QDir::toNativeSeparators(outputPath));
    } else {
        workflow << QStringLiteral("输出：尚未选择保存路径");
    }
    ui->lblReconWorkflow->setText(workflow.join(QLatin1Char('\n')));
}

bool MainWindow::validateReconstructionInputs(QString* error) const
{
    /*
     * 重建任务启动前的快速参数检查。
     * 这些检查尽量覆盖路径、几何、尺寸和算法参数，避免任务线程启动后才立即报错。
     */
    const QString projectionDirPath = ui->leProjFolder->text().trimmed();
    if (projectionDirPath.isEmpty()) {
        if (error) {
            *error = QStringLiteral("Projection directory is empty.");
        }
        return false;
    }

    QDir projectionDir(projectionDirPath);
    if (!projectionDir.exists()) {
        if (error) {
            *error = QStringLiteral("Projection directory does not exist: %1").arg(projectionDirPath);
        }
        return false;
    }

    const QStringList projectionFiles =
        projectionDir.entryList(QStringList() << "*.mha" << "*.MHA", QDir::Files);
    if (projectionFiles.isEmpty()) {
        if (error) {
            *error = QStringLiteral("Projection directory does not contain any .mha files.");
        }
        return false;
    }

    const int nProj = ui->spinAngleNum->value();
    const int fileCount = projectionFiles.size();
    if (nProj != fileCount) {
        if (error) {
            *error = QStringLiteral("角度数(%1)与目录中投影文件数(%2)不一致，请重新选择投影目录或修改角度数。")
                         .arg(nProj)
                         .arg(fileCount);
        }
        return false;
    }

    if (fileCount < ReconLimits::MinFdkProjections) {
        if (error) {
            *error = QStringLiteral("FDK 重建至少需要 %1 张投影，当前目录仅有 %2 张。")
                         .arg(ReconLimits::MinFdkProjections)
                         .arg(fileCount);
        }
        return false;
    }

    if (ui->rbCUDA->isChecked() && fileCount < ReconLimits::MinCudaProjections) {
        if (error) {
            *error = QStringLiteral("CUDA 重建至少需要 %1 张投影，当前目录仅有 %2 张，请改用 CPU 重建或补全采集。")
                         .arg(ReconLimits::MinCudaProjections)
                         .arg(fileCount);
        }
        return false;
    }

    const QString outputPath = ui->leReconSavePath->text().trimmed();
    if (outputPath.isEmpty()) {
        if (error) {
            *error = QStringLiteral("Output file path is empty.");
        }
        return false;
    }

    QFileInfo outputInfo(outputPath);
    QDir outputDir = outputInfo.dir();
    if (!outputDir.exists() && !outputDir.mkpath(QStringLiteral("."))) {
        if (error) {
            *error = QStringLiteral("Failed to create output directory: %1")
                         .arg(outputDir.absolutePath());
        }
        return false;
    }

    if (nProj <= 0) {
        if (error) {
            *error = QStringLiteral("Projection count must be greater than zero.");
        }
        return false;
    }

    const double sid = ui->dSpinSID->value();
    const double sdd = ui->dSpinSDD->value();
    if (sid <= 0.0 || sdd <= 0.0) {
        if (error) {
            *error = QStringLiteral("SID and SDD must both be positive.");
        }
        return false;
    }

    if (sdd <= sid) {
        if (error) {
            *error = QStringLiteral("SDD must be greater than SID.");
        }
        return false;
    }

    if (ui->dSpinDetSpacingX->value() <= 0.0 ||
        ui->dSpinDetSpacingY->value() <= 0.0 ||
        ui->dSpinVolSpacingX->value() <= 0.0 ||
        ui->dSpinVolSpacingY->value() <= 0.0 ||
        ui->dSpinVolSpacingZ->value() <= 0.0) {
        if (error) {
            *error = QStringLiteral("Detector and volume spacing values must be positive.");
        }
        return false;
    }

    if (ui->spinDetU->value() <= 0 || ui->spinDetV->value() <= 0 ||
        ui->spinVolX->value() <= 0 || ui->spinVolY->value() <= 0 || ui->spinVolZ->value() <= 0) {
        if (error) {
            *error = QStringLiteral("Detector and volume dimensions must be greater than zero.");
        }
        return false;
    }

    if (ui->dSpinFDKhannCut->value() < 0.0 || ui->dSpinFDKhannCut->value() > 1.0) {
        if (error) {
            *error = QStringLiteral("FDK Hann cut frequency must stay within [0, 1].");
        }
        return false;
    }

    if (ui->dSpinFDKtrucCorrect->value() < 0.0) {
        if (error) {
            *error = QStringLiteral("FDK truncation correction cannot be negative.");
        }
        return false;
    }

    if (ui->cbReconAlgm->currentIndex() == 1) {
        if (ui->spinSARTSubset->value() <= 0 || ui->spinSARTSubset->value() > nProj) {
            if (error) {
                *error = QStringLiteral("SART subset size must stay within [1, projection count].");
            }
            return false;
        }

        if (ui->spinSARTIter->value() <= 0) {
            if (error) {
                *error = QStringLiteral("SART iteration count must be greater than zero.");
            }
            return false;
        }

        if (ui->dSpinSARTLambda->value() <= 0.0) {
            if (error) {
                *error = QStringLiteral("SART lambda must be positive.");
            }
            return false;
        }

        if (ui->spinSARTTVIter->value() > 0 && ui->dSpinSARTTVGamma->value() <= 0.0) {
            if (error) {
                *error = QStringLiteral("TV gamma must be positive when TV iterations are enabled.");
            }
            return false;
        }
    }

    return true;
}

void MainWindow::updateAcquireButtons()
{
    /*
     * 采集按钮由 UI 状态机驱动：
     * - 只有 Idle 能开始采集；
     * - Starting/Running/Stopping 阶段只允许停止；
     * - 校正选项只在空闲状态开放，避免采集中切换校正链。
     */
    const bool canStart = detectorCanAcquire() &&
                          (m_acquireState == AcquireState::Idle) &&
                          !linkedAcquisitionBusy() &&
                          !m_offsetTemplateGenerating;
    const bool canStartPreview = detectorCanPreview() &&
                                 (m_acquireState == AcquireState::Idle) &&
                                 !linkedAcquisitionBusy() &&
                                 !m_offsetTemplateGenerating;
    const bool canStop = m_detectorReady &&
                         (m_acquireState == AcquireState::StartingSingle ||
                          m_acquireState == AcquireState::Single ||
                          m_acquireState == AcquireState::StartingContinuous ||
                          m_acquireState == AcquireState::Continuous ||
                          m_acquireState == AcquireState::StartingPreview ||
                          m_acquireState == AcquireState::Previewing ||
                          m_acquireState == AcquireState::Stopping ||
                          linkedAcquisitionBusy());

    ui->btnAcquireSingle->setEnabled(canStart);
    ui->btnAcquirePreview->setEnabled(canStartPreview);
    ui->btnAcquireStart->setEnabled(canStart);
    ui->btnAcquireStop->setEnabled(canStop);
    ui->spinAcquireSaveCount->setEnabled(canStart);
    ui->cbAcquireAverage->setEnabled(canStart);
    if (m_btnGenerateOffsetTemplate) {
        m_btnGenerateOffsetTemplate->setEnabled(m_detectorReady &&
                                                m_detectorModeVerified &&
                                                !m_correctionUpdatePending &&
                                                !m_offsetTemplateGenerating &&
                                                m_acquireState == AcquireState::Idle &&
                                                !linkedAcquisitionBusy());
    }

    const bool correctionEnabled = correctionControlsEnabled();
    ui->cbCorrectionOffset->setEnabled(correctionEnabled);
    ui->cbCorrectionGain->setEnabled(correctionEnabled);
    ui->cbCorrectionDefect->setEnabled(correctionEnabled);

    updateLinkedAcquireControls();
}

void MainWindow::setMotorOperationStatusText(const QString& text)
{
    if (m_motorOperationStatusValueLabel) {
        m_motorOperationStatusValueLabel->setText(text);
        m_motorOperationStatusValueLabel->setToolTip(text);
    }
}

void MainWindow::resetMotorStatusUi()
{
    // 清空上一轮轮询快照，避免重新连接前继续拿旧位置/旧运行状态做安全判断。
    m_hasMotorStatusSnapshot = false;
    m_lastMotorCommandPos.fill(0.0f);
    m_lastMotorActualPos.fill(0.0f);
    m_lastMotorSpeed.fill(0.0f);
    m_lastMotorRunningStates.fill(0);
    m_lastMotorHomeStates.fill(0U);

    for (auto& axisWidgets : m_motorAxisWidgets) {
        if (axisWidgets.commandPosValue) {
            axisWidgets.commandPosValue->setText(QStringLiteral("--"));
        }
        if (axisWidgets.actualPosValue) {
            axisWidgets.actualPosValue->setText(QStringLiteral("--"));
        }
        if (axisWidgets.speedValue) {
            axisWidgets.speedValue->setText(QStringLiteral("--"));
        }
        if (axisWidgets.runningValue) {
            axisWidgets.runningValue->setText(QStringLiteral("离线"));
        }
        if (axisWidgets.homeValue) {
            axisWidgets.homeValue->setText(QStringLiteral("--"));
        }
    }
}

void MainWindow::updateXRayButtons()
{
    const bool hasThread = m_xrayThread != nullptr;

    ui->btnXRayConnect->setEnabled(!hasThread && !m_xrayConnecting);
    ui->btnXRayDisconnect->setEnabled(m_xrayConnected && !m_xrayConnecting);

    const bool editableConnection = !hasThread && !m_xrayConnecting;
    ui->leXRayExePath->setEnabled(editableConnection);
    ui->btnSelectXRayExePath->setEnabled(editableConnection);
    ui->leXRayNetPort->setEnabled(editableConnection);
}

void MainWindow::updateAcquireStatusText(const QString& text)
{
    ui->lbAcquireStatus->setText(text);
}

void MainWindow::updateAcquireFrameInfoText(int frameNo, int width, int height, int bytesPerPixel)
{
    QStringList parts;
    if (frameNo >= 0)
        parts << QStringLiteral("帧号: %1").arg(frameNo);

    if (width > 0 && height > 0)
        parts << QStringLiteral("分辨率: %1 x %2").arg(width).arg(height);
    else if (m_currentMode.ImageWidth > 0 && m_currentMode.ImageHeight > 0)
        parts << QStringLiteral("模式分辨率: %1 x %2").arg(m_currentMode.ImageWidth).arg(m_currentMode.ImageHeight);

    if (bytesPerPixel > 0)
        parts << QStringLiteral("像素字节: %1").arg(bytesPerPixel);

    if (m_acquireDisplayedFrames > 0)
        parts << QStringLiteral("UI 已显示: %1").arg(m_acquireDisplayedFrames);

    if (m_acquireSaveTarget > 0 &&
        (m_acquireState == AcquireState::StartingContinuous ||
         m_acquireState == AcquireState::Continuous ||
         m_acquireState == AcquireState::Stopping)) {
        if (m_continuousAverageEnabled) {
            parts << QStringLiteral("平均输入: %1/%2")
                         .arg(m_continuousAverageFramesAccepted)
                         .arg(m_continuousSourceFrameTarget);
        }
        parts << QStringLiteral("已保存: %1/%2")
                     .arg(m_acquireSavedFrames)
                     .arg(m_acquireSaveTarget);
        if (m_saveWorker)
            parts << QStringLiteral("待写: %1").arg(m_saveWorker->pendingFrameCount());
    }

    if (parts.isEmpty())
        parts << QStringLiteral("暂无帧信息");

    ui->lbAcquireFrameInfo->setText(parts.join(" | "));
}

void MainWindow::initializeVisualizationWidgets()
{
    /*
     * 可视化页只在主线程持有 QWidget。
     * ImageViewer 负责图像显示与切片，HistogramWidget 负责灰度分布和窗宽窗位联动。
     */
    m_imageViewer = new ImageViewer(ui->widgetVisImageViewer);
    m_imageViewer->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

    auto* viewerLayout = new QVBoxLayout(ui->widgetVisImageViewer);
    viewerLayout->setContentsMargins(0, 0, 0, 0);
    viewerLayout->addWidget(m_imageViewer);

    m_histogramWidget = new HistogramWidget(ui->widgetVisHistogram);
    m_histogramWidget->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);

    auto* histogramLayout = new QVBoxLayout(ui->widgetVisHistogram);
    histogramLayout->setContentsMargins(0, 0, 0, 0);
    histogramLayout->addWidget(m_histogramWidget);

    ui->sliderVisLevel->setRange(0, kVisualizationSliderSteps);
    ui->sliderVisLevel->setValue(kVisualizationSliderSteps / 2);
    ui->sliderVisWidth->setRange(1, kVisualizationSliderSteps);
    ui->sliderVisWidth->setValue(kVisualizationSliderSteps);
    ui->dSpinVisLevel->setRange(-2048.0, 4096.0);
    ui->dSpinVisWidth->setRange(1.0, 4096.0);
    ui->dSpinVisLevel->setSingleStep(1.0);
    ui->dSpinVisWidth->setSingleStep(1.0);
    ui->spinVisSlice->setRange(0, 0);
    ui->sliderVisSlice->setRange(0, 0);
    ui->cbVisBackgroundColor->setCurrentIndex(0);
}

void MainWindow::connectVisualizationSignals()
{
    connect(m_imageViewer, &ImageViewer::windowLevelChanged, this, [this](double level, double width) {
        if (!m_histogramWidget) {
            return;
        }

        syncVisualizationWindowLevelControls(level, width);
        m_histogramWidget->setWindowLevel(level, width);
    });

    connect(m_imageViewer, &ImageViewer::imageLoaded,
            this, &MainWindow::syncVisualizationControlsFromViewer);
    connect(m_imageViewer, &ImageViewer::viewStateChanged,
            this, &MainWindow::syncVisualizationControlsFromViewer);

    connect(m_histogramWidget, &HistogramWidget::windowLevelChanged, this, [this](double level, double width) {
        if (!m_imageViewer) {
            return;
        }

        applyVisualizationWindowLevel(level, width);
    });
}

void MainWindow::initializeVisualizationPage()
{
    initializeVisualizationWidgets();
    connectVisualizationSignals();
    syncVisualizationControlsFromViewer();
}

void MainWindow::syncVisualizationWindowLevelControls(double level, double width)
{
    m_visWindowLevel = level;
    m_visWindowWidth = width;

    const QSignalBlocker levelSpinBlocker(ui->dSpinVisLevel);
    const QSignalBlocker levelSliderBlocker(ui->sliderVisLevel);
    const QSignalBlocker widthSpinBlocker(ui->dSpinVisWidth);
    const QSignalBlocker widthSliderBlocker(ui->sliderVisWidth);

    const bool hasImage = m_imageViewer && m_imageViewer->getImageData();
    const double minimum = hasImage ? m_imageViewer->getScalarMinimum() : -2048.0;
    const double maximum = hasImage ? m_imageViewer->getScalarMaximum() : 4096.0;

    ui->dSpinVisLevel->setValue(level);
    ui->sliderVisLevel->setValue(visualizationLevelToSlider(level, minimum, maximum));
    ui->dSpinVisWidth->setValue(width);
    ui->sliderVisWidth->setValue(visualizationWidthToSlider(width, minimum, maximum));
}

void MainWindow::syncVisualizationControlsFromViewer()
{
    /*
     * 图像载入后，以 ImageViewer 当前真实状态回写所有可视化控件，
     * 让滑块、SpinBox、直方图和切片页始终与当前激活位面一致。
     */
    if (!m_imageViewer || !m_histogramWidget) {
        return;
    }

    const bool hasImage = m_imageViewer->getImageData() != nullptr;
    const double levelMinimum = hasImage ? m_imageViewer->getScalarMinimum() : -2048.0;
    const double levelMaximum = hasImage ? m_imageViewer->getScalarMaximum() : 4096.0;
    const double widthMinimum = visualizationMinimumWidth(levelMinimum, levelMaximum);
    const double widthMaximum = visualizationRange(levelMinimum, levelMaximum);
    const int decimals = visualizationDecimals(levelMinimum, levelMaximum);
    const int totalSlices = qMax(1, m_imageViewer->getTotalSlices());
    const int currentSlice = qBound(0, m_imageViewer->getCurrentSlice(), totalSlices - 1);
    const int currentZoom = qBound(10, m_imageViewer->getZoomLevel(), 500);

    const QSignalBlocker levelSpinBlocker(ui->dSpinVisLevel);
    const QSignalBlocker levelSliderBlocker(ui->sliderVisLevel);
    const QSignalBlocker widthSpinBlocker(ui->dSpinVisWidth);
    const QSignalBlocker widthSliderBlocker(ui->sliderVisWidth);
    const QSignalBlocker sliceSpinBlocker(ui->spinVisSlice);
    const QSignalBlocker sliceSliderBlocker(ui->sliderVisSlice);
    const QSignalBlocker zoomSpinBlocker(ui->spinVisZoom);
    const QSignalBlocker zoomSliderBlocker(ui->sliderVisZoom);

    ui->dSpinVisLevel->setDecimals(decimals);
    ui->dSpinVisWidth->setDecimals(decimals);
    ui->dSpinVisLevel->setRange(levelMinimum, levelMaximum);
    ui->dSpinVisWidth->setRange(widthMinimum, widthMaximum);
    ui->dSpinVisLevel->setSingleStep(widthMaximum / kVisualizationSliderSteps);
    ui->dSpinVisWidth->setSingleStep(widthMaximum / kVisualizationSliderSteps);
    ui->sliderVisLevel->setRange(0, kVisualizationSliderSteps);
    ui->sliderVisWidth->setRange(1, kVisualizationSliderSteps);
    ui->spinVisSlice->setRange(0, totalSlices - 1);
    ui->sliderVisSlice->setRange(0, totalSlices - 1);
    ui->groupBoxVisSlice->setEnabled(hasImage && totalSlices > 1);

    m_visWindowLevel = m_imageViewer->getWindowLevel();
    m_visWindowWidth = m_imageViewer->getWindowWidth();

    ui->dSpinVisLevel->setValue(m_visWindowLevel);
    ui->sliderVisLevel->setValue(
        visualizationLevelToSlider(m_visWindowLevel, levelMinimum, levelMaximum));
    ui->dSpinVisWidth->setValue(m_visWindowWidth);
    ui->sliderVisWidth->setValue(
        visualizationWidthToSlider(m_visWindowWidth, levelMinimum, levelMaximum));
    ui->spinVisSlice->setValue(currentSlice);
    ui->sliderVisSlice->setValue(currentSlice);
    ui->spinVisZoom->setValue(currentZoom);
    ui->sliderVisZoom->setValue(currentZoom);

    m_histogramWidget->setImageData(m_imageViewer->getImageData());
    m_histogramWidget->setSliceOrientation(m_imageViewer->getCurrentOrientation());
    m_histogramWidget->setCurrentSlice(currentSlice);
    m_histogramWidget->setWindowLevel(m_visWindowLevel, m_visWindowWidth);
}

void MainWindow::applyVisualizationWindowLevel(double level, double width)
{
    if (!m_imageViewer || !m_histogramWidget) {
        return;
    }

    m_imageViewer->setWindowLevelWidth(level, width);
    const double appliedLevel = m_imageViewer->getWindowLevel();
    const double appliedWidth = m_imageViewer->getWindowWidth();
    syncVisualizationWindowLevelControls(appliedLevel, appliedWidth);
    m_histogramWidget->setWindowLevel(appliedLevel, appliedWidth);
}

void MainWindow::applyVisualizationSlice(int slice)
{
    if (!m_imageViewer || !m_histogramWidget) {
        return;
    }

    const int totalSlices = qMax(1, m_imageViewer->getTotalSlices());
    const int clampedSlice = qBound(0, slice, totalSlices - 1);

    const QSignalBlocker spinBlocker(ui->spinVisSlice);
    const QSignalBlocker sliderBlocker(ui->sliderVisSlice);
    ui->spinVisSlice->setValue(clampedSlice);
    ui->sliderVisSlice->setValue(clampedSlice);

    m_imageViewer->setCurrentSlice(clampedSlice);
    m_histogramWidget->setSliceOrientation(m_imageViewer->getCurrentOrientation());
    m_histogramWidget->setCurrentSlice(clampedSlice);
}

void MainWindow::applyVisualizationZoom(int zoom)
{
    if (!m_imageViewer) {
        return;
    }

    const QSignalBlocker spinBlocker(ui->spinVisZoom);
    const QSignalBlocker sliderBlocker(ui->sliderVisZoom);
    ui->spinVisZoom->setValue(zoom);
    ui->sliderVisZoom->setValue(zoom);
    m_imageViewer->setZoomLevel(zoom);
}

void MainWindow::on_btnVisLoadImage_clicked()
{
    loadVisualizationImage();
}

void MainWindow::on_btnVisSaveImage_clicked()
{
    const QString fileName = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("保存图像"),
        QString(),
        QStringLiteral("PNG文件 (*.png);;JPEG文件 (*.jpg *.jpeg);;BMP文件 (*.bmp);;MHD文件 (*.mhd);;NII文件 (*.nii)"));

    if (!fileName.isEmpty() && m_imageViewer) {
        m_imageViewer->saveImage(fileName);
    }
}

void MainWindow::on_dSpinVisLevel_valueChanged(double value)
{
    applyVisualizationWindowLevel(value, m_visWindowWidth);
}

void MainWindow::on_dSpinVisWidth_valueChanged(double value)
{
    applyVisualizationWindowLevel(m_visWindowLevel, value);
}

void MainWindow::on_sliderVisLevel_valueChanged(int value)
{
    if (!m_imageViewer || !m_imageViewer->getImageData()) {
        return;
    }

    applyVisualizationWindowLevel(
        visualizationLevelFromSlider(value,
                                     m_imageViewer->getScalarMinimum(),
                                     m_imageViewer->getScalarMaximum()),
        m_visWindowWidth);
}

void MainWindow::on_sliderVisWidth_valueChanged(int value)
{
    if (!m_imageViewer || !m_imageViewer->getImageData()) {
        return;
    }

    applyVisualizationWindowLevel(
        m_visWindowLevel,
        visualizationWidthFromSlider(value,
                                     m_imageViewer->getScalarMinimum(),
                                     m_imageViewer->getScalarMaximum()));
}

void MainWindow::on_sliderVisZoom_valueChanged(int value)
{
    applyVisualizationZoom(value);
}

void MainWindow::on_spinVisZoom_valueChanged(int value)
{
    applyVisualizationZoom(value);
}

void MainWindow::on_sliderVisSlice_valueChanged(int value)
{
    applyVisualizationSlice(value);
}

void MainWindow::on_spinVisSlice_valueChanged(int value)
{
    applyVisualizationSlice(value);
}

void MainWindow::on_cbVisHistogramMode_currentIndexChanged(int index)
{
    if (!m_histogramWidget) {
        return;
    }

    m_histogramWidget->setScaleMode(index == 0
        ? HistogramWidget::ScaleMode::Linear
        : HistogramWidget::ScaleMode::Logarithmic);
}

void MainWindow::on_btnVisLoadTestImage_clicked()
{
    if (m_imageViewer) {
        m_imageViewer->loadTestImage();
    }
}

void MainWindow::on_cbVisBackgroundColor_currentIndexChanged(int index)
{
    if (!m_imageViewer) {
        return;
    }

    QString color = QStringLiteral("black");
    switch (index) {
    case 1:
        color = QStringLiteral("white");
        break;
    case 2:
        color = QStringLiteral("gray");
        break;
    case 3:
        color = QStringLiteral("blue");
        break;
    default:
        break;
    }

    m_imageViewer->setBackgroundColor(color);
}

void MainWindow::loadVisualizationImage()
{
    /*
     * ImageViewer 继承 QWidget，线程亲和性属于主界面线程，
     * 因此文件解析和控件更新都保持在当前线程里完成。
     */
    const QString fileName = QFileDialog::getOpenFileName(
        this,
        tr("Select Medical Image"),
        QString(),
        tr("Medical images (*.nii *.nii.gz *.mha *.mhd);;All files (*.*)"));

    if (fileName.isEmpty()) {
        return;
    }

    ui->leVisImagePath->setText(fileName);

    QApplication::setOverrideCursor(Qt::WaitCursor);
    const bool success = m_imageViewer && m_imageViewer->loadImage(fileName);
    QApplication::restoreOverrideCursor();

    if (!success) {
        QMessageBox::warning(this,
                             tr("Load Image"),
                             tr("Failed to load the selected image.\nSupported formats: NII, NII.GZ, MHA, MHD."));
    }
}

void MainWindow::updateCorrectionUi(int option)
{
    m_currentCorrectOption = option;
    m_updatingCorrectionUi = true;

    {
        const QSignalBlocker blockOffset(ui->cbCorrectionOffset);
        const QSignalBlocker blockGain(ui->cbCorrectionGain);
        const QSignalBlocker blockDefect(ui->cbCorrectionDefect);

        ui->cbCorrectionOffset->setChecked((option & CDetector::OFFSETMASK) != 0);
        ui->cbCorrectionGain->setChecked((option & CDetector::GAINMASK) != 0);
        ui->cbCorrectionDefect->setChecked((option & CDetector::DEFECTMASK) != 0);
    }

    m_updatingCorrectionUi = false;
    m_correctionUpdatePending = false;

    updateAcquireButtons();
}

void MainWindow::requestCurrentCorrectOption()
{
    if (!m_detectorWorker || !m_detectorReady)
        return;

    m_correctionUpdatePending = true;
    updateAcquireButtons();

    QMetaObject::invokeMethod(m_detectorWorker, "readCurrentCorrectOption",
                              Qt::QueuedConnection);
}

void MainWindow::applyCorrectionSelection()
{
    if (m_updatingCorrectionUi || !m_detectorWorker || !m_detectorReady)
        return;

    m_correctionUpdatePending = true;
    updateAcquireButtons();

    QMetaObject::invokeMethod(m_detectorWorker, "applyCorrectionSelection",
                              Qt::QueuedConnection,
                              Q_ARG(bool, ui->cbCorrectionOffset->isChecked()),
                              Q_ARG(bool, ui->cbCorrectionGain->isChecked()),
                              Q_ARG(bool, ui->cbCorrectionDefect->isChecked()));
}

void MainWindow::startOffsetTemplateGeneration()
{
    if (!m_detectorWorker || !m_detectorReady || !m_detectorModeVerified) {
        QMessageBox::warning(this, QStringLiteral("Offset 模板"),
                             QStringLiteral("请先连接探测器并确认工作模式。"));
        return;
    }
    if (m_acquireState != AcquireState::Idle || linkedAcquisitionBusy()) {
        QMessageBox::warning(this, QStringLiteral("Offset 模板"),
                             QStringLiteral("采集运行中不能制作 Offset 模板。"));
        return;
    }

    const auto reply = QMessageBox::question(
        this,
        QStringLiteral("制作 Offset 模板"),
        QStringLiteral("制作 Offset 模板需要暗场条件，请确认 X 光已关闭、探测器无遮挡条件符合厂家要求。\n\n是否开始制作当前工作模式的 Offset 模板？"),
        QMessageBox::Yes | QMessageBox::No,
        QMessageBox::No);
    if (reply != QMessageBox::Yes) {
        return;
    }

    m_offsetTemplateGenerating = true;
    updateAcquireStatusText(QStringLiteral("正在准备制作 Offset 模板..."));
    updateAcquireButtons();

    QMetaObject::invokeMethod(m_detectorWorker,
                              "generateOffsetTemplate",
                              Qt::QueuedConnection,
                              Q_ARG(QString, m_currentMode.subset));
}

void MainWindow::onOffsetTemplateProgress(int validFrames, int totalFrames, const QString& status)
{
    if (totalFrames > 0) {
        updateAcquireStatusText(QStringLiteral("%1 (%2/%3)")
                                    .arg(status)
                                    .arg(validFrames)
                                    .arg(totalFrames));
    } else {
        updateAcquireStatusText(status);
    }
}

void MainWindow::onOffsetTemplateFinished(bool ok, const QString& message)
{
    m_offsetTemplateGenerating = false;
    updateAcquireStatusText(ok
        ? QStringLiteral("Offset 模板制作完成")
        : QStringLiteral("Offset 模板制作失败"));
    updateAcquireButtons();

    if (ok) {
        QMessageBox::information(this, QStringLiteral("Offset 模板"), message);
        requestCurrentCorrectOption();
        return;
    }

    QMessageBox::warning(this, QStringLiteral("Offset 模板"), message);
}

QString MainWindow::createAcquireSessionDir()
{
    /*
     * 每次采集都创建一个独立时间戳目录。
     * 这样单帧和连续采集的原始投影不会互相覆盖，也便于后续按批次重建。
     */
    const QString parentDirPath = ui->leAcquireSaveDir->text().trimmed();
    if (parentDirPath.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("提示"),
                             QStringLiteral("请先选择采集保存目录。"));
        return {};
    }

    QDir parentDir(parentDirPath);
    if (!parentDir.exists() && !parentDir.mkpath(".")) {
        QMessageBox::critical(this, QStringLiteral("错误"),
                              QStringLiteral("无法创建采集保存目录: %1").arg(parentDirPath));
        return {};
    }

    QString sessionName = QDateTime::currentDateTime().toString("yyyyMMdd_HHmmss");
    QString sessionDirPath = parentDir.filePath(sessionName);

    int suffix = 1;
    while (QDir(sessionDirPath).exists()) {
        sessionDirPath = parentDir.filePath(QString("%1_%2").arg(sessionName).arg(suffix++));
    }

    if (!parentDir.mkpath(QFileInfo(sessionDirPath).fileName())) {
        QMessageBox::critical(this, QStringLiteral("错误"),
                              QStringLiteral("无法创建采集会话目录: %1").arg(sessionDirPath));
        return {};
    }

    m_acquireSessionDir = sessionDirPath;
    m_nextAcquireSequenceNo = 1;
    m_acquireDisplayedFrames = 0;
    m_acquireQueuedFrames = 0;
    m_acquireSavedFrames = 0;
    m_continuousFrameGapDetected = false;
    m_currentSessionContinuous = false;
    m_continuousAverageEnabled = false;
    m_continuousAverageFramesAccepted = 0;
    m_continuousSourceFrameTarget = 1;
    m_continuousAverageSessionId = 0;
    ui->leAcquireSessionDir->setText(sessionDirPath);
    return sessionDirPath;
}

void MainWindow::clearAcquireSession()
{
    m_acquireSessionDir.clear();
    m_nextAcquireSequenceNo = 1;
    m_acquireDisplayedFrames = 0;
    m_acquireQueuedFrames = 0;
    m_acquireSavedFrames = 0;
    m_continuousFrameGapDetected = false;
    m_continuousPreviewActive = false;
    m_currentSessionContinuous = false;
    m_continuousAverageEnabled = false;
    m_continuousAverageFramesAccepted = 0;
    m_continuousSourceFrameTarget = 1;
    m_continuousAverageSessionId = 0;
    m_previewOnlyActive = false;
    ui->leAcquireSessionDir->clear();
}

void MainWindow::clearAcquirePreview()
{
    m_lastPreviewImage = QImage();
    m_previewOnlyActive = false;
    setSingleFramePreviewAdjustable(false);
    ui->lbAcquirePreview->clear();
    ui->lbAcquirePreview->setText(QStringLiteral("暂无图像"));
    if (m_acquirePreviewRangeLabel) {
        m_acquirePreviewRangeLabel->clear();
        m_acquirePreviewRangeLabel->hide();
    }
}

QImage MainWindow::buildPreviewImage(const QByteArray& image,
                                     int width,
                                     int height,
                                     int bytesPerPixel,
                                     const QSize& targetSize,
                                     double windowLevel,
                                     double windowWidth,
                                     quint16* displayMin,
                                     quint16* displayMax) const
{
    /*
     * 高帧率预览不能先对 2340x2813 整幅图做两遍扫描再缩小。
     * 这里直接按 QLabel 的实际显示尺寸抽样，同时完成转置和 16->8 bit 拉伸；
     * 每一帧仍会刷新 UI，但计算量只与屏幕上的像素数有关。
     */
    if (width <= 0 || height <= 0 ||
        (bytesPerPixel != 1 && bytesPerPixel != 2))
        return {};

    const qint64 pixelCount = static_cast<qint64>(width) * height;
    const qint64 expectedSize = pixelCount * bytesPerPixel;
    if (image.size() < expectedSize)
        return {};

    QSize previewBounds = targetSize;
    if (previewBounds.width() <= 0 || previewBounds.height() <= 0)
        previewBounds = QSize(640, 480);
    previewBounds = previewBounds.boundedTo(QSize(1024, 1024));

    const QSize orientedSourceSize(height, width);
    const QSize previewSize = orientedSourceSize.scaled(previewBounds, Qt::KeepAspectRatio);
    if (previewSize.isEmpty())
        return {};

    const uchar* src = reinterpret_cast<const uchar*>(image.constData());
    const auto sampleValue = [&](int previewX, int previewY) -> quint16 {
        // 转置后坐标 (previewX, previewY) 对应原图 (sourceX, sourceY)。
        const int sourceX = qMin(width - 1,
                                 static_cast<int>((static_cast<qint64>(previewY) * width) /
                                                  qMax(1, previewSize.height())));
        const int sourceY = qMin(height - 1,
                                 static_cast<int>((static_cast<qint64>(previewX) * height) /
                                                  qMax(1, previewSize.width())));
        const qint64 index = static_cast<qint64>(sourceY) * width + sourceX;
        if (bytesPerPixel == 1)
            return src[index];
        const qint64 offset = index * 2;
        return static_cast<quint16>(src[offset]) |
               (static_cast<quint16>(src[offset + 1]) << 8);
    };

    quint16 minValue = std::numeric_limits<quint16>::max();
    quint16 maxValue = 0;
    for (int y = 0; y < previewSize.height(); ++y) {
        for (int x = 0; x < previewSize.width(); ++x) {
            const quint16 value = sampleValue(x, y);
            minValue = qMin(minValue, value);
            maxValue = qMax(maxValue, value);
        }
    }

    if (displayMin)
        *displayMin = minValue;
    if (displayMax)
        *displayMax = maxValue;

    QImage preview(previewSize, QImage::Format_Grayscale8);
    if (preview.isNull())
        return {};

    const bool useManualWindow = std::isfinite(windowLevel) &&
                                 std::isfinite(windowWidth) &&
                                 windowWidth > 0.0;
    const double windowMinimum = useManualWindow
        ? windowLevel - windowWidth / 2.0
        : static_cast<double>(minValue);
    const double displayRange = useManualWindow
        ? windowWidth
        : static_cast<double>(qMax<int>(1, static_cast<int>(maxValue) - static_cast<int>(minValue)));
    for (int y = 0; y < preview.height(); ++y) {
        uchar* dstLine = preview.scanLine(y);
        for (int x = 0; x < preview.width(); ++x) {
            const quint16 value = sampleValue(x, y);
            if (useManualWindow) {
                const double normalized = (static_cast<double>(value) - windowMinimum) /
                                          displayRange;
                dstLine[x] = static_cast<uchar>(qBound(0,
                    qRound(normalized * 255.0), 255));
            } else {
                dstLine[x] = static_cast<uchar>(
                    (static_cast<int>(value) - static_cast<int>(minValue)) * 255 /
                    static_cast<int>(displayRange));
            }
        }
    }

    return preview;
}

void MainWindow::updatePreviewPixmap()
{
    // QLabel 只保存缩放后的 QPixmap，窗口尺寸变化时再根据原图重新缩放一次。
    if (m_lastPreviewImage.isNull()) {
        ui->lbAcquirePreview->clear();
        ui->lbAcquirePreview->setText(QStringLiteral("暂无图像"));
        if (m_acquirePreviewRangeLabel) {
            m_acquirePreviewRangeLabel->clear();
            m_acquirePreviewRangeLabel->hide();
        }
        return;
    }

    const QPixmap pixmap = QPixmap::fromImage(m_lastPreviewImage);
    ui->lbAcquirePreview->setPixmap(
        pixmap.scaled(ui->lbAcquirePreview->size(),
                      Qt::KeepAspectRatio,
                      Qt::SmoothTransformation));
}

void MainWindow::setSingleFramePreviewAdjustable(bool enabled)
{
    m_singleFramePreviewAdjustable = enabled;
    m_previewWindowLevelDragging = false;
    if (ui && ui->lbAcquirePreview) {
        ui->lbAcquirePreview->unsetCursor();
        ui->lbAcquirePreview->setToolTip(enabled
            ? QStringLiteral("单帧或实时预览：按住鼠标右键左右拖动调窗宽、上下拖动调窗位；右键双击恢复自动显示。")
            : QStringLiteral("单帧或实时预览过程中可调窗；正式连续采集和联动采集预览仅用于观察。"));
    }
    if (!enabled) {
        m_lastSingleFramePreviewSource.clear();
        m_previewSourceWidth = 0;
        m_previewSourceHeight = 0;
        m_previewSourceBytesPerPixel = 0;
        m_previewWindowLevelManual = false;
    }
}

void MainWindow::updateSingleFramePreviewWindowLevel()
{
    if (!m_singleFramePreviewAdjustable || m_lastSingleFramePreviewSource.isEmpty()) {
        return;
    }

    const bool keepPreviewAutoWindow =
        m_previewOnlyActive &&
        (m_acquireState == AcquireState::StartingPreview ||
         m_acquireState == AcquireState::Previewing ||
         m_acquireState == AcquireState::Stopping);
    QImage preview = buildPreviewImage(
        m_lastSingleFramePreviewSource,
        m_previewSourceWidth,
        m_previewSourceHeight,
        m_previewSourceBytesPerPixel,
        ui->lbAcquirePreview->size(),
        (m_previewWindowLevelManual || keepPreviewAutoWindow)
            ? m_previewWindowLevel
            : 0.0,
        (m_previewWindowLevelManual || keepPreviewAutoWindow)
            ? m_previewWindowWidth
            : 0.0,
        nullptr,
        nullptr);
    if (preview.isNull()) {
        qWarning() << "[AcquirePreview] failed to redraw single-frame preview with window/level";
        return;
    }

    m_lastPreviewImage = std::move(preview);
    updatePreviewPixmap();
}

bool MainWindow::eventFilter(QObject* watched, QEvent* event)
{
    if (ui && watched == ui->lbAcquirePreview &&
        m_singleFramePreviewAdjustable && event) {
        if (event->type() == QEvent::MouseButtonDblClick) {
            auto* mouseEvent = static_cast<QMouseEvent*>(event);
            if (mouseEvent->button() == Qt::RightButton) {
                m_previewWindowLevelManual = false;
                m_previewWindowLevel = m_previewAutoWindowLevel;
                m_previewWindowWidth = m_previewAutoWindowWidth;
                updateSingleFramePreviewWindowLevel();
                return true;
            }
        }

        if (event->type() == QEvent::MouseButtonPress) {
            auto* mouseEvent = static_cast<QMouseEvent*>(event);
            if (mouseEvent->button() == Qt::RightButton) {
                m_previewWindowLevelDragging = true;
                m_previewDragStartX = qRound(mouseEvent->position().x());
                m_previewDragStartY = qRound(mouseEvent->position().y());
                m_previewDragStartWindowLevel = m_previewWindowLevelManual
                    ? m_previewWindowLevel
                    : m_previewAutoWindowLevel;
                m_previewDragStartWindowWidth = m_previewWindowLevelManual
                    ? m_previewWindowWidth
                    : m_previewAutoWindowWidth;
                ui->lbAcquirePreview->setCursor(Qt::ClosedHandCursor);
                return true;
            }
        }

        if (event->type() == QEvent::MouseMove && m_previewWindowLevelDragging) {
            auto* mouseEvent = static_cast<QMouseEvent*>(event);
            const int deltaX = qRound(mouseEvent->position().x()) - m_previewDragStartX;
            const int deltaY = qRound(mouseEvent->position().y()) - m_previewDragStartY;
            const double sourceRange = qMax(1.0,
                                            m_previewAutoMaximum - m_previewAutoMinimum);
            const double widthDragScale = static_cast<double>(
                qMax(1, ui->lbAcquirePreview->width())) * 1.5;
            const double widthExponent = std::clamp(
                static_cast<double>(deltaX) / widthDragScale, -10.0, 10.0);
            const double levelSensitivity = sourceRange /
                (static_cast<double>(qMax(1, ui->lbAcquirePreview->height())) * 2.0);

            // 横向拖动调窗宽；向上拖动提高窗位，向下拖动降低窗位。
            m_previewWindowWidth = std::clamp(
                m_previewDragStartWindowWidth * std::exp2(widthExponent),
                qMax(1.0, sourceRange / 1024.0),
                sourceRange * 1024.0);
            m_previewWindowLevel = std::clamp(
                m_previewDragStartWindowLevel - deltaY * levelSensitivity,
                m_previewAutoMinimum - sourceRange * 64.0,
                m_previewAutoMaximum + sourceRange * 64.0);
            m_previewWindowLevelManual = true;
            updateSingleFramePreviewWindowLevel();
            return true;
        }

        if (event->type() == QEvent::MouseButtonRelease &&
            m_previewWindowLevelDragging) {
            auto* mouseEvent = static_cast<QMouseEvent*>(event);
            if (mouseEvent->button() == Qt::RightButton) {
                m_previewWindowLevelDragging = false;
                ui->lbAcquirePreview->unsetCursor();
                return true;
            }
        }
    }

    return QMainWindow::eventFilter(watched, event);
}

bool MainWindow::startDetectorAcquisition(bool continuous)
{
    /*
     * 启动采集的主入口：
     * 1. 先验证探测器状态和保存目录；
     * 2. 创建本次采集会话目录；
     * 3. 更新 UI 状态机；
     * 4. 通过 queued invoke 把采集命令交给探测器线程。
     */
    if (continuous && linkedAcquisitionActive()) {
        qWarning() << "[Acquire] manual continuous acquisition ignored during linked acquisition";
        updateAcquireStatusText(QStringLiteral("联动采集中，普通连续采集已禁用"));
        updateAcquireButtons();
        return false;
    }

    if (linkedAcquisitionBusy()) {
        QMessageBox::warning(this, QStringLiteral("提示"),
                             QStringLiteral("联动采集正在运行，请先停止当前联动流程。"));
        return false;
    }

    if (!detectorCanAcquire()) {
        QMessageBox::warning(this, QStringLiteral("提示"),
                             QStringLiteral("请先连接探测器、选择模式并配置保存目录。"));
        return false;
    }

    const QString sessionDir = createAcquireSessionDir();
    if (sessionDir.isEmpty()) {
        return false;
    }

    // 已确认可以开始本次采集，再关闭旧的单帧预览调窗交互。
    setSingleFramePreviewAdjustable(false);

    const int requestedFrames = continuous ? ui->spinAcquireSaveCount->value() : 1;
    m_continuousAverageEnabled = continuous && ui->cbAcquireAverage->isChecked();
    m_continuousSourceFrameTarget = requestedFrames;
    m_acquireSaveTarget = m_continuousAverageEnabled ? 1 : requestedFrames;

    bool backgroundSessionStarted = true;
    if (continuous && m_continuousAverageEnabled) {
        m_continuousAverageSessionId = m_nextContinuousAverageSessionId++;
        if (m_continuousAverageSessionId == 0) {
            m_continuousAverageSessionId = m_nextContinuousAverageSessionId++;
        }
        backgroundSessionStarted = m_linkedAverageWorker &&
            m_linkedAverageWorker->beginContinuousSession(
                m_continuousAverageSessionId,
                sessionDir,
                requestedFrames);
    } else if (continuous) {
        backgroundSessionStarted = m_saveWorker &&
            m_saveWorker->beginContinuousSession(sessionDir, requestedFrames, 1);
    }

    if (!backgroundSessionStarted) {
        QMessageBox::critical(this,
                              QStringLiteral("采集保存"),
                              QStringLiteral("上一批图像仍在后台平均或写盘，暂时不能开始新的连续采集。"));
        clearAcquireSession();
        return false;
    }
    m_continuousPreviewActive = continuous;
    m_currentSessionContinuous = continuous;

    updateAcquireStatusText(
        m_continuousAverageEnabled
            ? QStringLiteral("正在启动连续采集，计划平均 %1 张后保存 1 张...")
                  .arg(requestedFrames)
            : (continuous
                   ? QStringLiteral("正在启动连续采集...")
                   : QStringLiteral("正在启动单帧采集...")));
    setAcquireState(continuous
        ? AcquireState::StartingContinuous
        : AcquireState::StartingSingle);

    // 防止上次模式切换后 SDK 参数残留，每次采集前把当前模式的
    // Binning / ExposureMode 重新下发一次。
    QMetaObject::invokeMethod(m_detectorWorker,
                              "applyAcqModeParams",
                              Qt::QueuedConnection,
                              Q_ARG(int, m_currentMode.Binning),
                              Q_ARG(int, m_currentMode.ExposureMode));

    QMetaObject::invokeMethod(m_detectorWorker,
                              continuous ? "startContinuousAcquisition" : "startSingleAcquisition",
                              Qt::QueuedConnection,
                              Q_ARG(int, m_currentMode.ImageWidth),
                              Q_ARG(int, m_currentMode.ImageHeight),
                              Q_ARG(int, kExpectedDetectorBytesPerPixel));
    return true;
}

bool MainWindow::startDetectorPreview()
{
    if (linkedAcquisitionBusy()) {
        QMessageBox::warning(this,
                             QStringLiteral("提示"),
                             QStringLiteral("联动采集正在运行，请先停止当前联动流程。"));
        return false;
    }

    if (!detectorCanPreview() || m_acquireState != AcquireState::Idle) {
        QMessageBox::warning(this,
                             QStringLiteral("实时预览"),
                             QStringLiteral("请先连接探测器并完成有效采集模式配置。"));
        return false;
    }

    // 预览不创建会话目录，也不启动保存/平均 worker。
    clearAcquireSession();
    setSingleFramePreviewAdjustable(false);
    m_previewOnlyActive = true;
    m_continuousFrameGapDetected = false;
    updateAcquireStatusText(QStringLiteral("正在启动实时预览（不保存）..."));
    setAcquireState(AcquireState::StartingPreview);

    QMetaObject::invokeMethod(m_detectorWorker,
                              "applyAcqModeParams",
                              Qt::QueuedConnection,
                              Q_ARG(int, m_currentMode.Binning),
                              Q_ARG(int, m_currentMode.ExposureMode));
    QMetaObject::invokeMethod(m_detectorWorker,
                              "startPreviewAcquisition",
                              Qt::QueuedConnection,
                              Q_ARG(int, m_currentMode.ImageWidth),
                              Q_ARG(int, m_currentMode.ImageHeight),
                              Q_ARG(int, kExpectedDetectorBytesPerPixel));
    return true;
}

void MainWindow::stopDetectorAcquisition(bool waitForStop)
{
    /*
     * 停止采集既支持异步停止，也支持在断开探测器前同步等待停止完成。
     * 这样既能保证界面响应，也能在资源回收时避免采集线程仍在跑。
     */
    if (!m_detectorWorker || !m_detectorThread)
        return;

    if (m_acquireState == AcquireState::Disconnected ||
        m_acquireState == AcquireState::Idle)
        return;

    setAcquireState(AcquireState::Stopping);
    updateAcquireStatusText(QStringLiteral("正在停止采集..."));

    const Qt::ConnectionType type = waitForStop
        ? Qt::BlockingQueuedConnection
        : Qt::QueuedConnection;

    QMetaObject::invokeMethod(m_detectorWorker, "stopAcquisition", type);
}

bool MainWindow::startLinkedAcquisition()
{
    QString error;
    if (!linkedCanStart(&error)) {
        QMessageBox::warning(this, QStringLiteral("联动采集"), error);
        return false;
    }

    // 联动使用持续帧流；在归零/启动阶段就关闭旧单帧预览的调窗交互。
    setSingleFramePreviewAdjustable(false);

    m_linkedAcquireParams.axisId = ui->comboLinkedAcquireAxis->currentData().toInt();
    m_linkedAcquireParams.projectionCount = ui->spinLinkedProjectionCount->value();
    m_linkedAcquireParams.startPos = ui->dSpinLinkedStartPos->value();
    m_linkedAcquireParams.step = linkedAngleStepDeg(m_linkedAcquireParams.projectionCount);
    m_linkedAcquireParams.velocity = ui->dSpinLinkedVelocity->value();
    m_linkedAcquireParams.acceleration = ui->dSpinLinkedAcceleration->value();
    m_linkedAcquireParams.tolerance = ui->dSpinLinkedTolerance->value();
    m_linkedAcquireParams.timeoutMs = ui->spinLinkedTimeoutMs->value();
    m_linkedAcquireParams.framesPerProjection = ui->spinLinkedAverageCount->value();
    m_linkedAcquireParams.sessionDir.clear();
    updateLinkedAutoStepDisplay();

    m_linkedCurrentIndex = 0;
    m_linkedCurrentSampleCount = 0;
    m_linkedAveragedCount = 0;
    m_linkedAverageQueueDepth = 0;
    m_linkedCurrentTarget = m_linkedAcquireParams.startPos;
    m_linkedSessionId = m_nextLinkedSessionId++;
    if (m_linkedSessionId == 0) {
        m_linkedSessionId = m_nextLinkedSessionId++;
    }
    m_linkedAverageDrained = false;
    m_linkedAverageSessionStarted = false;
    m_linkedCompletionRequested = false;
    m_linkedFailureStage.clear();
    m_linkedFailureMessage.clear();
    resetLinkedShotDiagnostics();
    m_linkedPendingFrames.clear();
    m_linkedFrameRecords.clear();
    m_linkedAcquireState = LinkedAcquireState::Homing;
    m_nextAcquireSequenceNo = 1;

    updateAcquireStatusText(QStringLiteral("正在确认 Z 轴归零状态..."));
    ui->lbLinkedAcquireStatus->setText(QStringLiteral("正在确认 Z 轴归零，未归零将自动索零"));
    updateAcquireButtons();
    updateMotorButtons();
    updateXRayButtons();

    const auto& zWidgets = m_motorAxisWidgets[kLinkedHomeAxisId];
    QMetaObject::invokeMethod(
        m_motorWorker,
        "ensureAxisHomed",
        Qt::QueuedConnection,
        Q_ARG(quint8, static_cast<quint8>(kLinkedHomeAxisId)),
        Q_ARG(float, static_cast<float>(zWidgets.velocitySpin->value())),
        Q_ARG(float, static_cast<float>(zWidgets.accelerationSpin->value())),
        Q_ARG(int, qMax(kLinkedHomeTimeoutMs, m_linkedAcquireParams.timeoutMs)));
    return true;
}

void MainWindow::beginLinkedAcquisitionAfterHome()
{
    if (m_linkedAcquireState != LinkedAcquireState::Homing) {
        return;
    }

    const QString sessionDir = createAcquireSessionDir();
    if (sessionDir.isEmpty()) {
        finishLinkedAcquisition(false,
                                QStringLiteral("session_dir"),
                                QStringLiteral("Z 轴已归零，但无法创建采集会话目录。"));
        return;
    }
    m_linkedAcquireParams.sessionDir = sessionDir;
    if (!m_linkedAverageWorker ||
        !m_linkedAverageWorker->beginSession(m_linkedSessionId,
                                             m_linkedAcquireParams.framesPerProjection)) {
        finishLinkedAcquisition(false,
                                QStringLiteral("average_start"),
                                QStringLiteral("联动平均线程仍在处理上一批任务，无法开始新采集。"));
        return;
    }
    m_linkedAverageSessionStarted = true;
    m_linkedAcquireState = LinkedAcquireState::StartingDetector;
    setAcquireState(AcquireState::StartingContinuous);

    updateAcquireStatusText(QStringLiteral("Z 轴已归零，正在启动探测器连续出图..."));
    ui->lbLinkedAcquireStatus->setText(
        QStringLiteral("Z 轴已归零，正在启动探测器；整批采集期间保持连续出图"));
    writeLinkedManifest(false, m_linkedFailureStage, m_linkedFailureMessage);
    updateAcquireButtons();
    updateMotorButtons();

    // 联动采集只在整批开始时启动一次连续流。后续旋转、丢帧和保存期间
    // 探测器始终工作，整批结束或异常时才停止。
    QMetaObject::invokeMethod(m_detectorWorker,
                              "applyAcqModeParams",
                              Qt::QueuedConnection,
                              Q_ARG(int, m_currentMode.Binning),
                              Q_ARG(int, m_currentMode.ExposureMode));
    QMetaObject::invokeMethod(m_detectorWorker,
                              "startContinuousAcquisition",
                              Qt::QueuedConnection,
                              Q_ARG(int, m_currentMode.ImageWidth),
                              Q_ARG(int, m_currentMode.ImageHeight),
                              Q_ARG(int, kExpectedDetectorBytesPerPixel));
}

bool MainWindow::linkedAcquisitionActive() const
{
    return m_linkedAcquireState != LinkedAcquireState::Idle &&
           m_linkedAcquireState != LinkedAcquireState::Finished &&
           m_linkedAcquireState != LinkedAcquireState::Error;
}

bool MainWindow::linkedAcquisitionBusy() const
{
    return linkedAcquisitionActive() ||
           m_linkedAcquireState == LinkedAcquireState::Finished ||
           m_linkedAcquireState == LinkedAcquireState::Error;
}

bool MainWindow::linkedCanStart(QString* error) const
{
    if (!detectorCanAcquire()) {
        if (error) {
            *error = QStringLiteral("请先连接探测器、选择模式并配置保存目录。");
        }
        return false;
    }

    if (!m_motorWorker || !m_motorConnected) {
        if (error) {
            *error = QStringLiteral("请先连接电机。");
        }
        return false;
    }

    if (m_acquireState != AcquireState::Idle || linkedAcquisitionBusy()) {
        if (error) {
            *error = QStringLiteral("当前已有采集流程正在运行。");
        }
        return false;
    }

    if (!m_hasMotorStatusSnapshot) {
        if (error) {
            *error = QStringLiteral("尚未获取电机状态，请等待一次状态刷新。");
        }
        return false;
    }

    const int axisId = ui->comboLinkedAcquireAxis->currentData().toInt();
    if (axisId < 0 || axisId >= kLinkedMotorAxisCount) {
        if (error) {
            *error = QStringLiteral("联动轴号无效。");
        }
        return false;
    }

    if (m_lastMotorRunningStates[axisId] != 0) {
        if (error) {
            *error = QStringLiteral("联动轴正在运动，请等待电机停止后再开始。");
        }
        return false;
    }

    const auto& config = motorAxisSafetyConfig(axisId);
    const int projectionCount = ui->spinLinkedProjectionCount->value();
    const double startPos = ui->dSpinLinkedStartPos->value();
    const double step = linkedAngleStepDeg(projectionCount);
    const double finalTarget = startPos + step * qMax(0, projectionCount - 1);
    const double velocity = ui->dSpinLinkedVelocity->value();
    const double acceleration = ui->dSpinLinkedAcceleration->value();

    if (projectionCount <= 0) {
        if (error) {
            *error = QStringLiteral("投影张数必须大于 0。");
        }
        return false;
    }

    if (!m_linkedAverageWorker || !m_saveWorker ||
        m_linkedAverageWorker->pendingFrameCount() != 0 ||
        m_saveWorker->pendingFrameCount() != 0) {
        if (error) {
            *error = QStringLiteral("后台平均或保存线程仍有未完成任务，请稍后再开始联动采集。");
        }
        return false;
    }

    if (m_lastMotorRunningStates[kLinkedHomeAxisId] != 0) {
        if (error) {
            *error = QStringLiteral("Z 轴正在运动，无法进行联动采集前的归零确认。");
        }
        return false;
    }

    if (!isSupportedLinkedProjectionCount(projectionCount)) {
        if (error) {
            *error = QStringLiteral("投影张数必须是 360 的约数或整数倍，例如 120、180、360、720。");
        }
        return false;
    }

    if (qFuzzyIsNull(step)) {
        if (error) {
            *error = QStringLiteral("联动步距不能为 0。");
        }
        return false;
    }

    if (startPos < config.minPosition || startPos > config.maxPosition ||
        finalTarget < config.minPosition || finalTarget > config.maxPosition) {
        if (error) {
            *error = QStringLiteral("联动目标范围 [%1, %2] 超出 %3 轴软限位 [%4, %5]。")
                         .arg(QString::number(startPos, 'f', 3))
                         .arg(QString::number(finalTarget, 'f', 3))
                         .arg(config.label)
                         .arg(QString::number(config.minPosition, 'f', 3))
                         .arg(QString::number(config.maxPosition, 'f', 3));
        }
        return false;
    }

    if (velocity < kMotorMinVelocity || velocity > config.maxVelocity) {
        if (error) {
            *error = QStringLiteral("联动速度必须位于 [%1, %2]。")
                         .arg(QString::number(kMotorMinVelocity, 'f', 3))
                         .arg(QString::number(config.maxVelocity, 'f', 3));
        }
        return false;
    }

    if (acceleration < kMotorMinAcceleration || acceleration > config.maxAcceleration) {
        if (error) {
            *error = QStringLiteral("联动加速度必须位于 [%1, %2]。")
                         .arg(QString::number(kMotorMinAcceleration, 'f', 3))
                         .arg(QString::number(config.maxAcceleration, 'f', 3));
        }
        return false;
    }

    return true;
}

void MainWindow::updateLinkedAutoStepDisplay()
{
    if (!ui || !ui->spinLinkedProjectionCount || !ui->dSpinLinkedStep) {
        return;
    }

    const double step = linkedAngleStepDeg(ui->spinLinkedProjectionCount->value());
    const QSignalBlocker blocker(ui->dSpinLinkedStep);
    ui->dSpinLinkedStep->setValue(step);
}

void MainWindow::resetLinkedAcquisition()
{
    m_linkedAcquireState = LinkedAcquireState::Idle;
    m_linkedAcquireParams = LinkedAcquireParams{};
    m_linkedCurrentIndex = 0;
    m_linkedCurrentSampleCount = 0;
    m_linkedAveragedCount = 0;
    m_linkedAverageQueueDepth = 0;
    m_linkedCurrentTarget = 0.0;
    m_linkedSessionId = 0;
    m_linkedAverageDrained = false;
    m_linkedAverageSessionStarted = false;
    m_linkedCompletionRequested = false;
    m_linkedFailureStage.clear();
    m_linkedFailureMessage.clear();
    resetLinkedShotDiagnostics();
    m_linkedPendingFrames.clear();
    m_linkedFrameRecords.clear();
    updateAcquireButtons();
    updateMotorButtons();
    updateXRayButtons();
}

void MainWindow::updateLinkedAcquireControls()
{
    const bool busy = linkedAcquisitionActive();
    const bool canEdit = !busy && m_acquireState == AcquireState::Idle;

    ui->comboLinkedAcquireAxis->setEnabled(canEdit);
    ui->spinLinkedProjectionCount->setEnabled(canEdit);
    ui->spinLinkedAverageCount->setEnabled(canEdit);
    ui->dSpinLinkedStartPos->setEnabled(canEdit);
    ui->dSpinLinkedStep->setEnabled(canEdit);
    ui->dSpinLinkedVelocity->setEnabled(canEdit);
    ui->dSpinLinkedAcceleration->setEnabled(canEdit);
    ui->dSpinLinkedTolerance->setEnabled(canEdit);
    ui->spinLinkedTimeoutMs->setEnabled(canEdit);
    ui->btnLinkedAcquireStart->setEnabled(canEdit && detectorCanAcquire() && m_motorConnected);
}

void MainWindow::handleLinkedFrame(const QByteArray& image,
                                   int frameNo,
                                   int width,
                                   int height,
                                   int bytesPerPixel,
                                   qint64 arrivalTimestampMs)
{
    if (m_linkedAcquireState != LinkedAcquireState::WaitingFrame) {
        // 旋转和后台排空期间的帧仍用于 UI 预览，但不属于任何角度的平均窗口。
        return;
    }

    // 跨线程 queued signal 的到达顺序不保证与电机信号完全一致。
    // 时间戳早于停止确认的旧帧只能预览，不能计入稳定丢帧数量。
    if (arrivalTimestampMs < m_linkedMotorSettledTimestampMs) {
        return;
    }

    if (m_linkedDiscardFramesRemaining > 0) {
        --m_linkedDiscardFramesRemaining;
        const int discarded = m_linkedDiscardFramesTarget - m_linkedDiscardFramesRemaining;
        ui->lbLinkedAcquireStatus->setText(
            QStringLiteral("电机已停止，正在丢弃过渡帧 %1/%2（%3 fps）")
                .arg(discarded)
                .arg(m_linkedDiscardFramesTarget)
                .arg(m_currentMode.Frequency));
        return;
    }

    const int sequenceNo = m_linkedCurrentIndex + 1;
    const int sampleIndex = m_linkedCurrentSampleCount + 1;
    const bool completesProjection =
        sampleIndex == m_linkedAcquireParams.framesPerProjection;
    if (completesProjection) {
        LinkedPendingFrame pending;
        pending.sequenceNo = sequenceNo;
        pending.shotId = m_linkedCurrentShotId;
        pending.detectorFrameNo = frameNo;
        pending.targetPosition = m_linkedCurrentTarget;
        pending.commandPosition = m_linkedSettledCommandPosition;
        pending.actualPosition = m_linkedSettledActualPosition;
        pending.runningState = m_linkedSettledRunningState;
        pending.speed = m_linkedSettledSpeed;
        pending.discardedFrames = m_linkedDiscardFramesTarget;
        pending.motorSettledTimestampMs = m_linkedMotorSettledTimestampMs;
        pending.frameArrivalTimestampMs = arrivalTimestampMs;
        pending.timestamp = QDateTime::fromMSecsSinceEpoch(arrivalTimestampMs)
                                .toString(Qt::ISODateWithMs);
        m_linkedPendingFrames.insert(sequenceNo, pending);
    }

    QString enqueueError;
    if (!m_linkedAverageWorker ||
        !m_linkedAverageWorker->enqueueFrame(m_linkedSessionId,
                                             m_linkedAcquireParams.sessionDir,
                                             sequenceNo,
                                             sampleIndex,
                                             m_linkedAcquireParams.framesPerProjection,
                                             image,
                                             width,
                                             height,
                                             bytesPerPixel,
                                             frameNo,
                                             arrivalTimestampMs,
                                             &enqueueError)) {
        if (completesProjection) {
            m_linkedPendingFrames.remove(sequenceNo);
        }
        finishLinkedAcquisition(false,
                                QStringLiteral("average_queue"),
                                buildLinkedFailureMessage(enqueueError));
        return;
    }

    m_linkedCurrentSampleCount = sampleIndex;
    m_linkedShotFrameReceived = true;

    qInfo() << "[LinkedAcquire] accepted detector frame:"
            << linkedShotSummary()
            << ", sequenceNo =" << sequenceNo
            << ", sample =" << sampleIndex << "/"
            << m_linkedAcquireParams.framesPerProjection
            << ", frameNo =" << frameNo
            << ", image =" << QStringLiteral("%1x%2, %3 Bpp")
                                  .arg(width)
                                  .arg(height)
                                  .arg(bytesPerPixel);

    ui->lbLinkedAcquireStatus->setText(
        QStringLiteral("第 %1/%2 个角度正在采集平均帧 %3/%4，已保存 %5 张")
            .arg(sequenceNo)
            .arg(m_linkedAcquireParams.projectionCount)
            .arg(sampleIndex)
            .arg(m_linkedAcquireParams.framesPerProjection)
            .arg(m_linkedFrameRecords.size()));

    if (sampleIndex < m_linkedAcquireParams.framesPerProjection) {
        return;
    }

    ++m_linkedCurrentIndex;
    m_linkedCurrentSampleCount = 0;
    if (m_linkedCurrentIndex >= m_linkedAcquireParams.projectionCount) {
        finishLinkedAcquisition(true);
        return;
    }

    const double nextTarget = m_linkedAcquireParams.startPos +
                              m_linkedAcquireParams.step * m_linkedCurrentIndex;
    startLinkedMotorMove(nextTarget);
}

void MainWindow::startLinkedMotorMove(double targetPosition)
{
    if (!m_motorWorker || !m_motorConnected) {
        finishLinkedAcquisition(false,
                                QStringLiteral("motor_move"),
                                QStringLiteral("电机未连接。"));
        return;
    }

    m_linkedCurrentTarget = targetPosition;
    m_linkedAcquireState = LinkedAcquireState::Moving;
    qInfo() << "[LinkedAcquire] move to target:"
            << linkedShotSummary()
            << ", axis =" << m_linkedAcquireParams.axisId
            << ", target =" << targetPosition
            << ", velocity =" << m_linkedAcquireParams.velocity
            << ", acceleration =" << m_linkedAcquireParams.acceleration
            << ", tolerance =" << m_linkedAcquireParams.tolerance;
    ui->lbLinkedAcquireStatus->setText(
        QStringLiteral("正在移动 %1 轴到 %2")
            .arg(motorAxisName(m_linkedAcquireParams.axisId))
            .arg(QString::number(targetPosition, 'f', 3)));
    updateLinkedAcquireControls();

    const bool relativeMove = false;
    const double targetOrDistance = targetPosition;

    QMetaObject::invokeMethod(m_motorWorker,
                              "moveAndWait",
                              Qt::QueuedConnection,
                              Q_ARG(quint8, static_cast<quint8>(m_linkedAcquireParams.axisId)),
                              Q_ARG(bool, relativeMove),
                              Q_ARG(float, static_cast<float>(targetOrDistance)),
                              Q_ARG(float, static_cast<float>(targetPosition)),
                              Q_ARG(float, static_cast<float>(m_linkedAcquireParams.velocity)),
                              Q_ARG(float, static_cast<float>(m_linkedAcquireParams.acceleration)),
                              Q_ARG(float, static_cast<float>(m_linkedAcquireParams.tolerance)),
                              Q_ARG(int, m_linkedAcquireParams.timeoutMs));

    m_linkedAcquireState = LinkedAcquireState::Settling;
    updateAcquireButtons();
    updateLinkedAcquireControls();
}

void MainWindow::finishLinkedAcquisition(bool completed,
                                         const QString& failureStage,
                                         const QString& failureMessage)
{
    if (m_linkedAcquireState == LinkedAcquireState::Idle) {
        return;
    }

    const LinkedAcquireState previousState = m_linkedAcquireState;
    if (completed && m_linkedFailureStage.isEmpty()) {
        m_linkedCompletionRequested = true;
        m_linkedAcquireState = LinkedAcquireState::Draining;
    } else {
        m_linkedCompletionRequested = false;
        if (!failureStage.isEmpty()) {
            m_linkedFailureStage = failureStage;
        }
        if (!failureMessage.isEmpty()) {
            m_linkedFailureMessage = failureMessage;
        }
        m_linkedAcquireState = LinkedAcquireState::Stopping;
    }

    qInfo() << "[LinkedAcquire] begin drain:"
            << "completed =" << completed
            << ", stage =" << failureStage
            << ", summary =" << linkedShotSummary()
            << ", message =" << failureMessage;
    writeLinkedManifest(false, m_linkedFailureStage, m_linkedFailureMessage);

    if (!completed && previousState == LinkedAcquireState::Homing &&
        m_motorWorker && m_motorConnected) {
        QMetaObject::invokeMethod(m_motorWorker,
                                  "cancelSeekZero",
                                  Qt::QueuedConnection,
                                  Q_ARG(quint8, static_cast<quint8>(kLinkedHomeAxisId)));
    }

    if (!completed && m_motorWorker && m_motorConnected &&
        m_linkedAcquireParams.axisId >= 0 &&
        m_linkedAcquireParams.axisId < kMotorAxisCount) {
        QMetaObject::invokeMethod(m_motorWorker,
                                  "stopAxis",
                                  Qt::QueuedConnection,
                                  Q_ARG(quint8, static_cast<quint8>(m_linkedAcquireParams.axisId)),
                                  Q_ARG(float, static_cast<float>(m_linkedAcquireParams.acceleration)));
    }

    // 动态探测器在整批联动期间持续出图，只在完成、用户停止或异常时关闭一次。
    stopDetectorAcquisition(false);

    if (m_linkedAverageWorker && m_linkedAverageSessionStarted &&
        m_linkedSessionId != 0) {
        m_linkedAverageWorker->endSession(m_linkedSessionId);
    } else {
        m_linkedAverageDrained = true;
    }

    ui->lbLinkedAcquireStatus->setText(
        QStringLiteral("正在完成后台平均和写盘：已采满 %1/%2 个角度，已保存 %3 个，平均队列 %4 张")
            .arg(m_linkedCurrentIndex)
            .arg(m_linkedAcquireParams.projectionCount)
            .arg(m_linkedFrameRecords.size())
            .arg(m_linkedAverageQueueDepth));
    updateAcquireStatusText(QStringLiteral("联动采集已停止出图，正在完成后台任务..."));
    updateAcquireButtons();
    updateLinkedAcquireControls();
    tryFinalizeLinkedAcquisition();
}

void MainWindow::tryFinalizeLinkedAcquisition()
{
    if (m_linkedAcquireState != LinkedAcquireState::Draining &&
        m_linkedAcquireState != LinkedAcquireState::Stopping) {
        return;
    }
    if (!m_linkedAverageDrained || !m_linkedPendingFrames.isEmpty()) {
        return;
    }

    const bool completed = m_linkedCompletionRequested &&
                           m_linkedFailureStage.isEmpty() &&
                           m_linkedCurrentIndex == m_linkedAcquireParams.projectionCount &&
                           m_linkedFrameRecords.size() == m_linkedAcquireParams.projectionCount;
    const bool userStopped = m_linkedFailureStage == QStringLiteral("user_stop");
    const QString failureMessage = m_linkedFailureMessage;

    m_linkedAcquireState = completed ? LinkedAcquireState::Finished
                                     : LinkedAcquireState::Error;
    writeLinkedManifest(completed, m_linkedFailureStage, failureMessage);

    if (completed) {
        ui->lbLinkedAcquireStatus->setText(
            QStringLiteral("联动采集完成: %1 张平均投影")
                .arg(m_linkedFrameRecords.size()));
        updateAcquireStatusText(QStringLiteral("联动采集完成"));
    } else if (userStopped) {
        ui->lbLinkedAcquireStatus->setText(
            QStringLiteral("联动采集已停止: %1").arg(failureMessage));
        updateAcquireStatusText(QStringLiteral("联动采集已停止"));
    } else {
        ui->lbLinkedAcquireStatus->setText(
            QStringLiteral("联动采集失败: %1").arg(failureMessage));
        updateAcquireStatusText(QStringLiteral("联动采集已停止"));
        if (!failureMessage.isEmpty()) {
            QMessageBox::critical(this, QStringLiteral("联动采集错误"), failureMessage);
        }
    }

    resetLinkedAcquisition();
}

QString MainWindow::linkedShotSummary() const
{
    return QStringLiteral("seq=%1/%2, sample=%3/%4, shotId=%5, target=%6, saved=%7, state=%8, runningSeen=%9, frameReceived=%10")
        .arg(qMin(m_linkedCurrentIndex + 1, m_linkedAcquireParams.projectionCount))
        .arg(m_linkedAcquireParams.projectionCount)
        .arg(m_linkedCurrentSampleCount)
        .arg(m_linkedAcquireParams.framesPerProjection)
        .arg(m_linkedCurrentShotId)
        .arg(QString::number(m_linkedCurrentTarget, 'f', 3))
        .arg(m_linkedFrameRecords.size())
        .arg(static_cast<int>(m_linkedAcquireState))
        .arg(m_linkedShotRunningSeen ? QStringLiteral("true") : QStringLiteral("false"))
        .arg(m_linkedShotFrameReceived ? QStringLiteral("true") : QStringLiteral("false"));
}

QString MainWindow::buildLinkedFailureMessage(const QString& reason) const
{
    QStringList lines;
    lines << reason;
    lines << QStringLiteral("联动上下文: 第 %1/%2 张，shotId=%3，目标位置=%4，已保存=%5 张。")
                 .arg(m_linkedCurrentIndex + 1)
                 .arg(m_linkedAcquireParams.projectionCount)
                 .arg(m_linkedCurrentShotId)
                 .arg(QString::number(m_linkedCurrentTarget, 'f', 3))
                 .arg(m_linkedFrameRecords.size());
    lines << QStringLiteral("当前状态: state=%1，已见到本次 running=%2，已收到本次有效图像=%3，pendingSave=%4。")
                 .arg(static_cast<int>(m_linkedAcquireState))
                 .arg(m_linkedShotRunningSeen ? QStringLiteral("是") : QStringLiteral("否"))
                 .arg(m_linkedShotFrameReceived ? QStringLiteral("是") : QStringLiteral("否"))
                 .arg(m_linkedPendingFrames.size());

    if (!m_lastDetectorErrorDetail.isEmpty())
        lines << QStringLiteral("最近探测器错误: %1").arg(m_lastDetectorErrorDetail);
    if (!m_lastDetectorWarningDetail.isEmpty())
        lines << QStringLiteral("最近探测器告警: %1").arg(m_lastDetectorWarningDetail);
    if (!m_lastDetectorEventDetail.isEmpty())
        lines << QStringLiteral("最近探测器事件: %1").arg(m_lastDetectorEventDetail);

    return lines.join(QStringLiteral("\n"));
}

void MainWindow::resetLinkedShotDiagnostics()
{
    m_linkedCurrentShotId = 0;
    m_linkedShotRunningSeen = false;
    m_linkedShotFrameReceived = false;
    m_linkedDiscardFramesTarget = 0;
    m_linkedDiscardFramesRemaining = 0;
    m_linkedMotorSettledTimestampMs = 0;
    m_lastDetectorEventDetail.clear();
    m_lastDetectorWarningDetail.clear();
    m_lastDetectorErrorDetail.clear();
}

void MainWindow::writeLinkedManifest(bool completed,
                                     const QString& failureStage,
                                     const QString& failureMessage) const
{
    if (m_linkedAcquireParams.sessionDir.isEmpty()) {
        return;
    }

    QJsonObject root;
    root.insert(QStringLiteral("completed"), completed);
    root.insert(QStringLiteral("axis_id"), m_linkedAcquireParams.axisId);
    root.insert(QStringLiteral("axis_name"), motorAxisName(m_linkedAcquireParams.axisId));
    root.insert(QStringLiteral("projection_count"), m_linkedAcquireParams.projectionCount);
    root.insert(QStringLiteral("frames_per_projection"),
                m_linkedAcquireParams.framesPerProjection);
    root.insert(QStringLiteral("scan_angle_deg"), kLinkedScanAngleDeg);
    root.insert(QStringLiteral("angle_step_deg"), linkedAngleStepDeg(m_linkedAcquireParams.projectionCount));
    root.insert(QStringLiteral("start_pos"), m_linkedAcquireParams.startPos);
    root.insert(QStringLiteral("step"), m_linkedAcquireParams.step);
    root.insert(QStringLiteral("velocity"), m_linkedAcquireParams.velocity);
    root.insert(QStringLiteral("acceleration"), m_linkedAcquireParams.acceleration);
    root.insert(QStringLiteral("tolerance"), m_linkedAcquireParams.tolerance);
    root.insert(QStringLiteral("timeout_ms"), m_linkedAcquireParams.timeoutMs);
    root.insert(QStringLiteral("detector_frequency_fps"), m_currentMode.Frequency);
    root.insert(QStringLiteral("post_settle_guard_ms"), kLinkedPostSettleGuardMs);
    root.insert(QStringLiteral("adaptive_discard_frames"),
                linkedDiscardFrameCount(m_currentMode.Frequency));
    root.insert(QStringLiteral("saved_count"), m_linkedFrameRecords.size());
    root.insert(QStringLiteral("updated_at"), QDateTime::currentDateTime().toString(Qt::ISODate));
    root.insert(QStringLiteral("current_shot_id"), m_linkedCurrentShotId);
    root.insert(QStringLiteral("current_shot_running_seen"), m_linkedShotRunningSeen);
    root.insert(QStringLiteral("current_shot_frame_received"), m_linkedShotFrameReceived);
    root.insert(QStringLiteral("current_shot_summary"), linkedShotSummary());
    root.insert(QStringLiteral("last_detector_event"), m_lastDetectorEventDetail);
    root.insert(QStringLiteral("last_detector_warning"), m_lastDetectorWarningDetail);
    root.insert(QStringLiteral("last_detector_error"), m_lastDetectorErrorDetail);

    if (!completed && (!failureStage.isEmpty() || !failureMessage.isEmpty())) {
        root.insert(QStringLiteral("failure_stage"), failureStage);
        root.insert(QStringLiteral("failure_message"), failureMessage);
        root.insert(QStringLiteral("failed_sequence"), m_linkedCurrentIndex + 1);
        root.insert(QStringLiteral("failed_target_position"), m_linkedCurrentTarget);
        if (m_linkedAcquireParams.axisId >= 0 &&
            m_linkedAcquireParams.axisId < kMotorAxisCount) {
            const int axisId = m_linkedAcquireParams.axisId;
            root.insert(QStringLiteral("failed_motor_command"), m_lastMotorCommandPos[axisId]);
            root.insert(QStringLiteral("failed_motor_actual"), m_lastMotorActualPos[axisId]);
            root.insert(QStringLiteral("failed_motor_running"), m_lastMotorRunningStates[axisId]);
            root.insert(QStringLiteral("failed_motor_speed"), m_lastMotorSpeed[axisId]);
        }
    }

    QJsonArray frames;
    for (const auto& record : m_linkedFrameRecords) {
        QJsonObject frame;
        frame.insert(QStringLiteral("sequence"), record.sequenceNo);
        frame.insert(QStringLiteral("shot_id"), record.shotId);
        frame.insert(QStringLiteral("file"), record.fileName);
        frame.insert(QStringLiteral("detector_frame_no"), record.detectorFrameNo);
        frame.insert(QStringLiteral("target_position"), record.targetPosition);
        frame.insert(QStringLiteral("motor_command"), record.commandPosition);
        frame.insert(QStringLiteral("motor_actual"), record.actualPosition);
        frame.insert(QStringLiteral("motor_running"), record.runningState);
        frame.insert(QStringLiteral("motor_speed"), record.speed);
        frame.insert(QStringLiteral("discarded_frames"), record.discardedFrames);
        frame.insert(QStringLiteral("motor_settled_timestamp_ms"),
                     record.motorSettledTimestampMs);
        frame.insert(QStringLiteral("frame_arrival_timestamp_ms"),
                     record.frameArrivalTimestampMs);
        frame.insert(QStringLiteral("angle_deg"),
                     (record.sequenceNo - 1) *
                         linkedAngleStepDeg(m_linkedAcquireParams.projectionCount));
        frame.insert(QStringLiteral("timestamp"), record.timestamp);
        frames.append(frame);
    }
    root.insert(QStringLiteral("frames"), frames);

    QFile manifestFile(QDir(m_linkedAcquireParams.sessionDir)
                           .filePath(QStringLiteral("linked_acquisition_manifest.json")));
    if (!manifestFile.open(QIODevice::WriteOnly | QIODevice::Truncate)) {
        qWarning() << "[LinkedAcquire] Failed to write manifest:" << manifestFile.errorString();
        return;
    }

    manifestFile.write(QJsonDocument(root).toJson(QJsonDocument::Indented));
}

bool MainWindow::detectorCanAcquire() const
{
    // 采集前提：探测器线程已就绪、当前模式有效、保存目录有效、没有校正切换在途。
    return m_detectorWorker &&
           m_detectorReady &&
           m_detectorModeVerified &&
           m_currentMode.ImageWidth > 0 &&
           m_currentMode.ImageHeight > 0 &&
           !m_offsetTemplateGenerating &&
           !ui->leAcquireSaveDir->text().trimmed().isEmpty() &&
           !m_correctionUpdatePending;
}

bool MainWindow::detectorCanPreview() const
{
    // 实时预览只需要设备和模式条件，不要求填写正式采集保存目录。
    return m_detectorWorker &&
           m_detectorReady &&
           m_detectorModeVerified &&
           m_currentMode.ImageWidth > 0 &&
           m_currentMode.ImageHeight > 0 &&
           !m_offsetTemplateGenerating &&
           !m_correctionUpdatePending;
}

bool MainWindow::correctionControlsEnabled() const
{
    // 校正位切换只允许在空闲态进行，避免采集过程中修改底层校正链。
    return m_detectorReady &&
           m_detectorModeVerified &&
           !m_offsetTemplateGenerating &&
           !m_updatingCorrectionUi &&
           !m_correctionUpdatePending &&
           m_acquireState == AcquireState::Idle &&
           !linkedAcquisitionBusy();
}

void MainWindow::setDetectorConnectionStatusText(const QString& text)
{
    if (!m_detectorConnectionStatusValueLabel) {
        return;
    }

    m_detectorConnectionStatusValueLabel->setText(text);
    m_detectorConnectionStatusValueLabel->setToolTip(text);
}

void MainWindow::on_btnSelectWorkDir_clicked()
{
    // 工作目录是探测器配置、校正模板、日志和默认采集输出的根入口。
    // 一旦切换目录，相关 UI 状态和 WorkdirManager 都要重新初始化。
    QString initialDir = ui->leWorkDir->text().trimmed();
    if (initialDir.isEmpty() || !QDir(initialDir).exists()) {
        initialDir = QDir(kDefaultDetectorWorkDir).exists()
            ? kDefaultDetectorWorkDir
            : QDir::homePath();
    }
    const QString selectedDir = QFileDialog::getExistingDirectory(
        this, QStringLiteral("选择工作目录"), initialDir);
    if (selectedDir.isEmpty())
        return;

    if (m_detectorWorker)
        on_btnDetectorDisconnect_clicked();

    workdir = selectedDir;
    ui->leWorkDir->setText(workdir);

    if (m_workdirManager) {
        m_workdirManager->deleteLater();
        m_workdirManager = nullptr;
    }

    m_workdirManager = new WorkdirManager(workdir);
    m_workdirManager->setParent(this);

    if (m_workdirManager->CheckWorkdir()) {
        QMessageBox::warning(this, QStringLiteral("提示"),
                             QStringLiteral("探测器工作目录不包含配置文件。"));
        m_workdirManager->deleteLater();
        m_workdirManager = nullptr;
        return;
    }

    connect(m_workdirManager, &WorkdirManager::applicationModesChanged, this, [this]() {
        qInfo() << "Application mode ini changed externally.";

        const int oldComboIndex = ui->cbAppMode->currentIndex();
        const int selectedModeNumber = oldComboIndex >= 0
            ? ui->cbAppMode->itemData(oldComboIndex).toInt()
            : -1;

        m_workdirManager->initComboBox(ui->cbAppMode);

        int refreshedComboIndex = -1;
        for (int comboIndex = 0; comboIndex < ui->cbAppMode->count(); ++comboIndex) {
            if (ui->cbAppMode->itemData(comboIndex).toInt() == selectedModeNumber) {
                refreshedComboIndex = comboIndex;
                break;
            }
        }
        if (refreshedComboIndex < 0 && ui->cbAppMode->count() > 0)
            refreshedComboIndex = 0;
        ui->cbAppMode->setCurrentIndex(refreshedComboIndex);

        if (ui->cbAppMode->currentIndex() >= 0)
            on_cbAppMode_activated(ui->cbAppMode->currentIndex());
    });

    m_workdirManager->initComboBox(ui->cbAppMode);
    if (ui->cbAppMode->count() > 0)
        ui->cbAppMode->setCurrentIndex(0);

    ui->leAcquireSaveDir->setText(QDir(workdir).filePath("Others"));
    clearAcquireSession();

    const QString logPath = QDir(workdir).filePath("log.txt");
    Logger::Options logOptions;
    logOptions.minimumFileLevel = QtInfoMsg;
    logOptions.maxFileBytes = 50LL * 1024LL * 1024LL;
    logOptions.maxBackupFiles = 5;
    if (!Logger::init(logPath, true, logOptions)) {
        fprintf(stderr, "Failed to open log file: %s\n", logPath.toLocal8Bit().constData());
    }

    qInfo() << "App started. log =" << logPath;
}

void MainWindow::connectDetectorWorkerSignals()
{
    /*
     * 探测器线程初始化完成后，MainWindow 只监听结果信号：
     * 状态、校正选项、采集过程和图像回调都统一回到 UI 线程更新界面。
     */
    connect(m_detectorThread, &QThread::finished,
            m_detectorWorker, &QObject::deleteLater);

    connect(m_detectorWorker, &DetectorWorker::initialized,
            this, &MainWindow::onDetectorInitialized);
    connect(m_detectorWorker, &DetectorWorker::currentCorrectOptionRead,
            this, &MainWindow::onDetectorCurrentCorrectOptionRead);
    connect(m_detectorWorker, &DetectorWorker::currentCorrectOptionApplied,
            this, &MainWindow::onDetectorCurrentCorrectOptionApplied);
    connect(m_detectorWorker, &DetectorWorker::applicationModeVerified,
            this, &MainWindow::onDetectorApplicationModeVerified);
    connect(m_detectorWorker, &DetectorWorker::detectorEvent,
            this, &MainWindow::onDetectorEvent);
    connect(m_detectorWorker, &DetectorWorker::offsetTemplateProgress,
            this, &MainWindow::onOffsetTemplateProgress);
    connect(m_detectorWorker, &DetectorWorker::offsetTemplateFinished,
            this, &MainWindow::onOffsetTemplateFinished);
    connect(m_detectorWorker, &DetectorWorker::acquisitionStateChanged,
            this, &MainWindow::onDetectorAcquisitionStateChanged);
    connect(m_detectorWorker, &DetectorWorker::imageReady,
            this, &MainWindow::onDetectorImageReady);
    connect(m_detectorWorker, &DetectorWorker::continuousFrameReady,
            m_saveWorker, &AcquisitionSaveWorker::enqueueContinuousFrame,
            Qt::DirectConnection);
    connect(m_detectorWorker, &DetectorWorker::continuousFrameReady,
            m_linkedAverageWorker, &LinkedAverageWorker::enqueueContinuousFrame,
            Qt::DirectConnection);
    // enqueueContinuousFrame 由探测器线程直接调用；达到张数上限时在同一线程
    // 立即停止 SDK，避免 UI 消息积压导致高帧率采集迟迟不停。
    connect(m_saveWorker, &AcquisitionSaveWorker::continuousFrameLimitReached,
            m_detectorWorker, &DetectorWorker::stopAcquisition,
            Qt::DirectConnection);
    connect(m_linkedAverageWorker, &LinkedAverageWorker::continuousFrameLimitReached,
            m_detectorWorker, &DetectorWorker::stopAcquisition,
            Qt::DirectConnection);
    connect(m_linkedAverageWorker, &LinkedAverageWorker::continuousFrameRejected,
            m_detectorWorker, &DetectorWorker::stopAcquisition,
            Qt::DirectConnection);
    connect(m_detectorWorker, &DetectorWorker::continuousFrameGapDetected,
            this, [this](int previousFrameNo, int currentFrameNo) {
                if (m_continuousFrameGapDetected)
                    return;
                m_continuousFrameGapDetected = true;
                const QString detail = QStringLiteral(
                    "连续采集检测到探测器帧号跳变: %1 -> %2。SDK/网络链路可能漏帧，采集已停止。")
                                           .arg(previousFrameNo)
                                           .arg(currentFrameNo);
                qWarning() << "[Acquire]" << detail;
                updateAcquireStatusText(detail);
                if (linkedAcquisitionActive()) {
                    finishLinkedAcquisition(false,
                                            QStringLiteral("detector_frame_gap"),
                                            buildLinkedFailureMessage(detail));
                    return;
                }
                stopDetectorAcquisition(false);
            });
    connect(m_detectorWorker, &DetectorWorker::errorOccurred, this,
            [this](const QString& msg) {
                m_lastDetectorErrorDetail = msg;
                if (linkedAcquisitionActive()) {
                    qWarning() << "[LinkedAcquire] detector worker error:"
                               << linkedShotSummary()
                               << ", error =" << msg;
                    finishLinkedAcquisition(
                        false,
                        QStringLiteral("detector_error"),
                        buildLinkedFailureMessage(QStringLiteral("探测器工作线程上报错误: %1").arg(msg)));
                    return;
                }
                if (m_correctionUpdatePending) {
                    m_correctionUpdatePending = false;
                    m_detectorModeVerified = false;
                    updateAcquireButtons();
                }
                if (m_offsetTemplateGenerating) {
                    m_offsetTemplateGenerating = false;
                    updateAcquireButtons();
                }
                QMessageBox::critical(this, QStringLiteral("探测器错误"), msg);
            });
}

void MainWindow::on_btnDetectorConnect_clicked()
{
    /*
     * 探测器连接流程：
     * UI 线程只负责创建线程和 worker，然后把 initialize(workdir) 投递过去。
     * 真正的 SDK 加载、探测器创建和回调绑定都在 DetectorWorker 内完成。
     */
    if (m_detectorWorker)
        return;

    if (workdir.isEmpty() || !m_workdirManager) {
        QMessageBox::warning(this, QStringLiteral("提示"),
                             QStringLiteral("请先选择有效的探测器工作目录。"));
        return;
    }

    m_detectorThread = new QThread(this);
    m_detectorWorker = new DetectorWorker();
    m_detectorWorker->moveToThread(m_detectorThread);
    connectDetectorWorkerSignals();

    m_detectorThread->start();

    updateAcquireStatusText(QStringLiteral("正在连接探测器..."));
    setDetectorConnectionStatusText(QStringLiteral("连接中..."));
    setAcquireState(AcquireState::Disconnected);

    QMetaObject::invokeMethod(m_detectorWorker, "initialize",
                              Qt::QueuedConnection,
                              Q_ARG(QString, workdir));
}

void MainWindow::on_btnDetectorDisconnect_clicked()
{
    /*
     * 断开探测器前先同步停止采集，再 shutdown worker。
     * 这样可以避免图像轮询、缓冲区读取和线程销毁交叉发生。
     */
    if (!m_detectorWorker || !m_detectorThread) {
        m_detectorReady = false;
        m_detectorModeVerified = false;
        m_offsetTemplateGenerating = false;
        m_correctionUpdatePending = false;
        if (!linkedAcquisitionBusy()) {
            resetLinkedAcquisition();
        }
        setAcquireState(AcquireState::Disconnected);
        updateAcquireStatusText(QStringLiteral("探测器未连接"));
        setDetectorConnectionStatusText(QStringLiteral("未连接"));
        return;
    }

    if (linkedAcquisitionActive()) {
        finishLinkedAcquisition(false,
                                QStringLiteral("detector_disconnect"),
                                QStringLiteral("探测器断开，联动采集已停止。"));
    }

    stopDetectorAcquisition(true);

    QMetaObject::invokeMethod(m_detectorWorker, "shutdown",
                              Qt::BlockingQueuedConnection);

    m_detectorThread->quit();
    m_detectorThread->wait();

    m_detectorThread->deleteLater();
    m_detectorThread = nullptr;
    m_detectorWorker = nullptr;

    m_detectorReady = false;
    m_detectorModeVerified = false;
    m_offsetTemplateGenerating = false;
    m_correctionUpdatePending = false;
    if (!linkedAcquisitionBusy()) {
        resetLinkedAcquisition();
    }
    updateCorrectionUi(Enm_CorrectOp_Null);
    clearAcquirePreview();
    clearAcquireSession();
    setAcquireState(AcquireState::Disconnected);
    updateAcquireStatusText(QStringLiteral("探测器未连接"));
    setDetectorConnectionStatusText(QStringLiteral("未连接"));
}

void MainWindow::requestMotorSeekZero(int axisId)
{
    if (!m_motorWorker || !m_motorConnected || axisId < 0 || axisId >= kMotorAxisCount) {
        return;
    }

    const auto& axisWidgets = m_motorAxisWidgets[axisId];
    QString error;
    if (!validateMotorSeekZero(axisId,
                               axisWidgets.velocitySpin->value(),
                               axisWidgets.accelerationSpin->value(),
                               &error)) {
        QMessageBox::warning(this, QStringLiteral("Motor Safety"), error);
        return;
    }

    QMetaObject::invokeMethod(m_motorWorker, "seekZero",
                              Qt::QueuedConnection,
                              Q_ARG(quint8, static_cast<quint8>(axisId)),
                              Q_ARG(float, static_cast<float>(axisWidgets.velocitySpin->value())),
                              Q_ARG(float, static_cast<float>(axisWidgets.accelerationSpin->value())));
    setMotorOperationStatusText(QStringLiteral("Axis %1 home command sent.").arg(motorAxisName(axisId)));
}

void MainWindow::requestMotorCancelSeekZero(int axisId)
{
    if (!m_motorWorker || !m_motorConnected || axisId < 0 || axisId >= kMotorAxisCount) {
        return;
    }

    QMetaObject::invokeMethod(m_motorWorker, "cancelSeekZero",
                              Qt::QueuedConnection,
                              Q_ARG(quint8, static_cast<quint8>(axisId)));
    setMotorOperationStatusText(QStringLiteral("Axis %1 cancel-home command sent.").arg(motorAxisName(axisId)));
}

void MainWindow::requestMotorAbsMove(int axisId)
{
    if (!m_motorWorker || !m_motorConnected || axisId < 0 || axisId >= kMotorAxisCount) {
        return;
    }

    const auto& axisWidgets = m_motorAxisWidgets[axisId];
    QString error;
    if (!validateMotorMove(axisId,
                           false,
                           axisWidgets.absPosSpin->value(),
                           axisWidgets.velocitySpin->value(),
                           axisWidgets.accelerationSpin->value(),
                           &error)) {
        QMessageBox::warning(this, QStringLiteral("Motor Safety"), error);
        return;
    }

    QMetaObject::invokeMethod(m_motorWorker, "absMove",
                              Qt::QueuedConnection,
                              Q_ARG(quint8, static_cast<quint8>(axisId)),
                              Q_ARG(float, static_cast<float>(axisWidgets.absPosSpin->value())),
                              Q_ARG(float, static_cast<float>(axisWidgets.velocitySpin->value())),
                              Q_ARG(float, static_cast<float>(axisWidgets.accelerationSpin->value())));
    setMotorOperationStatusText(QStringLiteral("Axis %1 absolute move command sent.").arg(motorAxisName(axisId)));
}

void MainWindow::requestMotorRelMove(int axisId)
{
    if (!m_motorWorker || !m_motorConnected || axisId < 0 || axisId >= kMotorAxisCount) {
        return;
    }

    const auto& axisWidgets = m_motorAxisWidgets[axisId];
    QString error;
    if (!validateMotorMove(axisId,
                           true,
                           axisWidgets.relDistSpin->value(),
                           axisWidgets.velocitySpin->value(),
                           axisWidgets.accelerationSpin->value(),
                           &error)) {
        QMessageBox::warning(this, QStringLiteral("Motor Safety"), error);
        return;
    }

    QMetaObject::invokeMethod(m_motorWorker, "relMove",
                              Qt::QueuedConnection,
                              Q_ARG(quint8, static_cast<quint8>(axisId)),
                              Q_ARG(float, static_cast<float>(axisWidgets.relDistSpin->value())),
                              Q_ARG(float, static_cast<float>(axisWidgets.velocitySpin->value())),
                              Q_ARG(float, static_cast<float>(axisWidgets.accelerationSpin->value())));
    setMotorOperationStatusText(QStringLiteral("Axis %1 relative move command sent.").arg(motorAxisName(axisId)));
}

void MainWindow::requestMotorStop(int axisId)
{
    if (!m_motorWorker || !m_motorConnected || axisId < 0 || axisId >= kMotorAxisCount) {
        return;
    }

    const auto& axisWidgets = m_motorAxisWidgets[axisId];
    const auto& config = motorAxisSafetyConfig(axisId);
    if (axisWidgets.accelerationSpin->value() < kMotorMinAcceleration ||
        axisWidgets.accelerationSpin->value() > config.maxAcceleration) {
        QMessageBox::warning(
            this,
            QStringLiteral("Motor Safety"),
            QStringLiteral("Axis %1 stop deceleration must stay within [%2, %3].")
                .arg(config.label)
                .arg(QString::number(kMotorMinAcceleration, 'f', 3))
                .arg(QString::number(config.maxAcceleration, 'f', 3)));
        return;
    }

    QMetaObject::invokeMethod(m_motorWorker, "stopAxis",
                              Qt::QueuedConnection,
                              Q_ARG(quint8, static_cast<quint8>(axisId)),
                              Q_ARG(float, static_cast<float>(axisWidgets.accelerationSpin->value())));
    setMotorOperationStatusText(QStringLiteral("Axis %1 stop command sent.").arg(motorAxisName(axisId)));
}

void MainWindow::requestMotorEmergencyStop(int axisId)
{
    if (!m_motorWorker || !m_motorConnected || axisId < 0 || axisId >= kMotorAxisCount) {
        return;
    }

    QMetaObject::invokeMethod(m_motorWorker, "emergencyStopAxis",
                              Qt::QueuedConnection,
                              Q_ARG(quint8, static_cast<quint8>(axisId)));
    setMotorOperationStatusText(QStringLiteral("Axis %1 emergency stop command sent.").arg(motorAxisName(axisId)));
}

void MainWindow::on_btnMotorConnect_clicked()
{
    if (m_motorConnecting || m_motorConnected) {
        return;
    }

    const QString portName = ui->comboMotorPort->currentData().toString().trimmed().toUpper();
    bool numberOk = false;
    const int portNumber = portName.startsWith(QStringLiteral("COM"))
                               ? portName.mid(3).toInt(&numberOk)
                               : -1;
    if (!numberOk || portNumber <= 0 || portNumber > std::numeric_limits<quint8>::max()) {
        QMessageBox::warning(this, QStringLiteral("Notice"),
                             QStringLiteral("Please select a valid COM port before connecting."));
        return;
    }

    if (!ensureMotorWorkerThread()) {
        QMessageBox::critical(this, QStringLiteral("Motor Error"),
                              QStringLiteral("Failed to create the motor worker thread."));
        return;
    }

    m_motorConnecting = true;
    m_motorConnected = false;
    resetMotorStatusUi();
    ui->lbMotorConnectionStatusValue->setText(QStringLiteral("Connecting..."));
    setMotorOperationStatusText(QStringLiteral("Connecting to %1...").arg(portName));
    updateMotorButtons();

    QMetaObject::invokeMethod(m_motorWorker, "connectSerial",
                              Qt::QueuedConnection,
                              Q_ARG(quint8, static_cast<quint8>(portNumber)));
}

void MainWindow::on_btnMotorDisconnect_clicked()
{
    if (linkedAcquisitionActive()) {
        finishLinkedAcquisition(false,
                                QStringLiteral("motor_disconnect"),
                                QStringLiteral("电机断开，联动采集已停止。"));
    }

    cleanupMotorThread(true);

    m_motorConnecting = false;
    m_motorConnected = false;
    resetMotorStatusUi();
    ui->lbMotorConnectionStatusValue->setText(QStringLiteral("Not connected"));
    setMotorOperationStatusText(QStringLiteral("Disconnected"));
    refreshSerialPorts();
    updateMotorButtons();
}

void MainWindow::onMotorConnectedChanged(bool connected)
{
    m_motorConnected = connected;

    if (connected) {
        ui->lbMotorConnectionStatusValue->setText(QStringLiteral("Connected"));
    } else if (!m_motorConnecting) {
        ui->lbMotorConnectionStatusValue->setText(QStringLiteral("Not connected"));
        resetMotorStatusUi();
    }

    updateMotorButtons();
}

void MainWindow::onMotorStatusUpdated(const QVector<float>& pos,
                                      const QVector<float>& actualPos,
                                      const QVector<float>& spd,
                                      const QVector<qint32>& runningStates,
                                      const QVector<quint32>& homeState)
{
    const auto floatValueAt = [](const QVector<float>& values, int index) {
        return index >= 0 && index < values.size() ? values.at(index) : 0.0f;
    };
    const auto intValueAt = [](const QVector<qint32>& values, int index) {
        return index >= 0 && index < values.size() ? values.at(index) : 0;
    };
    const auto uintValueAt = [](const QVector<quint32>& values, int index) {
        return index >= 0 && index < values.size() ? values.at(index) : 0U;
    };

    /*
     * 一次状态刷新同时落到 UI 和缓存快照里。
     * 后续所有主窗口侧的软限位/运动前校验，都依赖这份最近一次六轴快照。
     */
    m_hasMotorStatusSnapshot = true;
    for (int axisId = 0; axisId < kMotorAxisCount; ++axisId) {
        auto& axisWidgets = m_motorAxisWidgets[axisId];
        const float commandPos = floatValueAt(pos, axisId);
        const float actualPosValue = floatValueAt(actualPos, axisId);
        const float speed = floatValueAt(spd, axisId);
        const qint32 running = intValueAt(runningStates, axisId);
        const quint32 axisHomeState = uintValueAt(homeState, axisId);

        m_lastMotorCommandPos[axisId] = commandPos;
        m_lastMotorActualPos[axisId] = actualPosValue;
        m_lastMotorSpeed[axisId] = speed;
        m_lastMotorRunningStates[axisId] = running;
        m_lastMotorHomeStates[axisId] = axisHomeState;

        axisWidgets.commandPosValue->setText(formatMotorFloat(commandPos));
        axisWidgets.actualPosValue->setText(formatMotorFloat(actualPosValue));
        axisWidgets.speedValue->setText(formatMotorFloat(speed));
        axisWidgets.runningValue->setText(motorRunningText(running));
        axisWidgets.homeValue->setText(
            formatMotorHomeState(commandPos, actualPosValue, running));
        axisWidgets.homeValue->setToolTip(
            QStringLiteral("控制器原始归零状态: 0x%1")
                .arg(axisHomeState, 8, 16, QLatin1Char('0'))
                .toUpper());
    }
}

void MainWindow::onMotorOperationFinished(const QString& opName, bool ok, const QString& message)
{
    setMotorOperationStatusText(message);

    if (opName == QStringLiteral("connectSerial") ||
        opName == QStringLiteral("connectNetwork")) {
        m_motorConnecting = false;
        if (!ok && !m_motorConnected) {
            ui->lbMotorConnectionStatusValue->setText(QStringLiteral("Connect failed"));
            resetMotorStatusUi();
        }
    }

    updateMotorButtons();
}

void MainWindow::on_cbReconAlgm_activated(int index)
{
    ui->swReconParam->setCurrentIndex(index);
}

void MainWindow::on_cbAppMode_activated(int index)
{
    if (index < 0 || m_workdirManager == nullptr)
        return;

    const int modeNumber = ui->cbAppMode->itemData(index).toInt();
    const QVector<ApplicationMode>& modes = m_workdirManager->getAppModes();

    const auto modeIt = std::find_if(modes.cbegin(), modes.cend(), [modeNumber](const ApplicationMode& mode) {
        return mode.Index == modeNumber;
    });
    if (modeIt == modes.cend())
        return;

    m_currentMode = *modeIt;
    updateAcquireFrameInfoText(-1,
                               m_currentMode.ImageWidth,
                               m_currentMode.ImageHeight,
                               kExpectedDetectorBytesPerPixel);

    if (m_detectorWorker) {
        if (m_acquireState != AcquireState::Idle &&
            m_acquireState != AcquireState::Disconnected) {
            stopDetectorAcquisition(false);
        }

        m_correctionUpdatePending = true;
        m_detectorModeVerified = false;
        updateAcquireStatusText(QStringLiteral("正在切换并校验探测器工作模式..."));
        updateAcquireButtons();

        QMetaObject::invokeMethod(m_detectorWorker, "setCaliSubsetAndVerify",
                                  Qt::QueuedConnection,
                                  Q_ARG(QString, m_currentMode.subset),
                                  Q_ARG(int, m_currentMode.Binning),
                                  Q_ARG(int, m_currentMode.Frequency),
                                  Q_ARG(int, m_currentMode.ExposureMode));

        QMetaObject::invokeMethod(m_detectorWorker, "applyAcqModeParams",
                                  Qt::QueuedConnection,
                                  Q_ARG(int, m_currentMode.Binning),
                                  Q_ARG(int, m_currentMode.ExposureMode));
    }

    qInfo() << "Switch detector subset to" << m_currentMode.subset
            << "| size:" << m_currentMode.ImageWidth << "x" << m_currentMode.ImageHeight
            << "| binning:" << m_currentMode.Binning
            << "| fps:" << m_currentMode.Frequency
            << "| exposure mode:" << m_currentMode.ExposureMode;
}

void MainWindow::on_btnChangeAppMode_clicked()
{
    if (workdir.isEmpty()) {
        QMessageBox::critical(this, QStringLiteral("提示"),
                              QStringLiteral("请先选择工作目录。"));
        return;
    }

    const QString iniPath = QDir(workdir).filePath("DynamicApplicationMode.ini");
    QFileInfo fileInfo(iniPath);

    if (fileInfo.exists()) {
        const bool success = QDesktopServices::openUrl(QUrl::fromLocalFile(iniPath));
        if (!success) {
            QMessageBox::critical(this, QStringLiteral("错误"),
                                  QStringLiteral("无法打开模式配置文件。"));
        }
    } else {
        QMessageBox::critical(this, QStringLiteral("错误"),
                              QStringLiteral("找不到文件:\n%1").arg(iniPath));
    }
}

bool MainWindow::parseXRayEndpoint(QString* host, quint16* port) const
{
    // 文本框使用最简单的 host:port 形式，解析失败直接阻止连接。
    const QString text = ui->leXRayNetPort->text().trimmed();
    const int separator = text.lastIndexOf(':');
    if (separator <= 0 || separator >= text.size() - 1) {
        return false;
    }

    const QString hostText = text.left(separator).trimmed();
    bool ok = false;
    const uint portValue = text.mid(separator + 1).trimmed().toUInt(&ok);
    if (hostText.isEmpty() || !ok || portValue == 0 || portValue > 65535) {
        return false;
    }

    if (host) {
        *host = hostText;
    }
    if (port) {
        *port = static_cast<quint16>(portValue);
    }
    return true;
}

void MainWindow::cleanupXRayThread(bool invokeShutdown)
{
    /*
     * X 光线程清理与电机线程类似：
     * 可选地先调用 worker shutdown，再退出线程并释放对象。
     */
    if (!m_xrayThread) {
        m_xrayWorker = nullptr;
        return;
    }

    QThread* thread = m_xrayThread;
    XRayWorker* worker = m_xrayWorker;

    m_xrayThread = nullptr;
    m_xrayWorker = nullptr;

    if (invokeShutdown && worker) {
        QMetaObject::invokeMethod(worker, "shutdown", Qt::BlockingQueuedConnection);
    }

    thread->quit();
    thread->wait();
    thread->deleteLater();
}

void MainWindow::connectXRayWorkerSignals()
{
    // HNUCT 只负责启动厂商软件并维护连接，不发送任何光源控制指令。
    connect(m_xrayThread, &QThread::finished,
            m_xrayWorker, &QObject::deleteLater);

    connect(m_xrayWorker, &XRayWorker::initialized,
            this, &MainWindow::onXRayInitialized);
    connect(m_xrayWorker, &XRayWorker::connectionChanged,
            this, &MainWindow::onXRayConnectionChanged);
    connect(m_xrayWorker, &XRayWorker::errorOccurred, this,
            [this](const QString& msg) {
                if (!msg.isEmpty()) {
                    QMessageBox::critical(this, QStringLiteral("XRay 错误"), msg);
                }
            });
}

void MainWindow::on_btnSelectXRayExePath_clicked()
{
    QString initialPath = ui->leXRayExePath->text().trimmed();
    if (initialPath.isEmpty() || !QFileInfo::exists(initialPath)) {
        initialPath = QFileInfo::exists(kDefaultXRayExePath)
            ? kDefaultXRayExePath
            : QDir::homePath();
    }
    const QString filePath = QFileDialog::getOpenFileName(
        this,
        QStringLiteral("请选择 XRay 光源控制程序"),
        initialPath,
        QStringLiteral("XRay 控制程序 (*.exe *.com);;Executable (*.exe);;COM application (*.com);;All files (*.*)"));

    if (filePath.isEmpty())
        return;

    ui->leXRayExePath->setText(filePath);
}

void MainWindow::on_btnXRayConnect_clicked()
{
    // X 光机连接同样采用“UI 线程负责建线程，worker 线程负责实际连接”的模式。
    // 这样即使厂商软件启动或 TCP 握手较慢，也不会阻塞界面。
    if (m_xrayThread || m_xrayWorker) {
        return;
    }

    QString host;
    quint16 port = 0;
    if (!parseXRayEndpoint(&host, &port)) {
        QMessageBox::warning(this, QStringLiteral("提示"),
                             QStringLiteral("光源地址格式无效，请输入 host:port，例如 127.0.0.1:3600"));
        return;
    }

    m_xrayThread = new QThread(this);
    m_xrayWorker = new XRayWorker();
    m_xrayWorker->moveToThread(m_xrayThread);
    connectXRayWorkerSignals();

    m_xrayConnecting = true;
    m_xrayConnected = false;
    updateXRayButtons();

    m_xrayThread->start();

    const QString exePath = ui->leXRayExePath->text().trimmed();
    const QString exeDir = QFileInfo(exePath).path();
    /*
     * exePath 允许为空。
     * 这种情况下 worker 会先尝试直连 TCP；只有提供了 EXE 路径时才会自动拉起厂商软件。
     */
    QMetaObject::invokeMethod(m_xrayWorker, "initialize",
                              Qt::QueuedConnection,
                              Q_ARG(QString, exePath),
                              Q_ARG(QStringList, QStringList{}),
                              Q_ARG(QString, exeDir),
                              Q_ARG(QString, host),
                              Q_ARG(quint16, port));
}

void MainWindow::on_btnXRayDisconnect_clicked()
{
    cleanupXRayThread(true);

    m_xrayConnecting = false;
    m_xrayConnected = false;
    updateXRayButtons();
}

void MainWindow::onXRayInitialized(bool ok)
{
    m_xrayConnecting = false;

    if (!ok) {
        m_xrayConnected = false;
        cleanupXRayThread(false);
    }

    updateXRayButtons();
}

void MainWindow::onXRayConnectionChanged(bool connected)
{
    m_xrayConnected = connected;

    if (!connected) {
        if (m_xrayThread && !m_xrayConnecting) {
            cleanupXRayThread(false);
        }
    }

    updateXRayButtons();
}

void MainWindow::on_btnSelectAcquireSaveDir_clicked()
{
    const QString dir = QFileDialog::getExistingDirectory(
        this,
        QStringLiteral("选择采集保存目录"),
        ui->leAcquireSaveDir->text());
    if (dir.isEmpty())
        return;

    ui->leAcquireSaveDir->setText(dir);
}

void MainWindow::on_btnAcquireSingle_clicked()
{
    startDetectorAcquisition(false);
}

void MainWindow::on_btnAcquirePreview_clicked()
{
    startDetectorPreview();
}

void MainWindow::on_btnAcquireStart_clicked()
{
    startDetectorAcquisition(true);
}

void MainWindow::on_btnAcquireStop_clicked()
{
    if (linkedAcquisitionActive()) {
        finishLinkedAcquisition(false,
                                QStringLiteral("user_stop"),
                                QStringLiteral("用户停止联动采集。"));
        return;
    }

    stopDetectorAcquisition(false);
}

void MainWindow::on_btnLinkedAcquireStart_clicked()
{
    startLinkedAcquisition();
}

void MainWindow::on_cbCorrectionOffset_toggled(bool checked)
{
    Q_UNUSED(checked);
    applyCorrectionSelection();
}

void MainWindow::on_cbCorrectionGain_toggled(bool checked)
{
    Q_UNUSED(checked);
    applyCorrectionSelection();
}

void MainWindow::on_cbCorrectionDefect_toggled(bool checked)
{
    Q_UNUSED(checked);
    applyCorrectionSelection();
}

void MainWindow::onDetectorInitialized(bool ok)
{
    m_detectorReady = ok;
    m_detectorModeVerified = false;
    if (!ok) {
        setAcquireState(AcquireState::Disconnected);
        updateAcquireStatusText(QStringLiteral("探测器连接失败"));
        setDetectorConnectionStatusText(QStringLiteral("连接失败"));
        return;
    }

    setAcquireState(AcquireState::Idle);
    updateAcquireStatusText(QStringLiteral("探测器已连接"));
    setDetectorConnectionStatusText(QStringLiteral("已连接"));

    if (ui->cbAppMode->count() > 0 && ui->cbAppMode->currentIndex() >= 0)
        on_cbAppMode_activated(ui->cbAppMode->currentIndex());
    else
        requestCurrentCorrectOption();
}

void MainWindow::onDetectorCurrentCorrectOptionRead(int option)
{
    updateCorrectionUi(option);
}

void MainWindow::onDetectorCurrentCorrectOptionApplied(int option)
{
    updateCorrectionUi(option);
}

void MainWindow::onDetectorApplicationModeVerified(bool ok,
                                                   const QString& summary,
                                                   int currentCorrectOption)
{
    m_correctionUpdatePending = false;
    m_detectorModeVerified = ok;
    updateCorrectionUi(currentCorrectOption);

    if (ok) {
        updateAcquireStatusText(QStringLiteral("探测器工作模式已确认: %1").arg(summary));
        qInfo() << "[Acquire] detector application mode verified:" << summary;
        return;
    }

    updateAcquireStatusText(QStringLiteral("探测器工作模式校验失败"));
    QMessageBox::warning(this,
                         QStringLiteral("探测器工作模式"),
                         QStringLiteral("%1\n\n请确认 DynamicApplicationMode.ini 已保存，并在必要时断开重连探测器。")
                             .arg(summary));
}

void MainWindow::onDetectorEvent(int detectorId,
                                 int eventId,
                                 int eventLevel,
                                 const QString& msg,
                                 int param1,
                                 int param2)
{
    Q_UNUSED(detectorId);

    const QString rawDetail = QStringLiteral("event=%1, level=%2, param1=%3, param2=%4, msg=%5")
                                  .arg(eventId)
                                  .arg(eventLevel)
                                  .arg(param1)
                                  .arg(param2)
                                  .arg(msg);
    m_lastDetectorEventDetail = rawDetail;
    if (linkedAcquisitionActive()) {
        qInfo() << "[LinkedAcquire] detector event:"
                << linkedShotSummary()
                << ", " << rawDetail;
    }

    QString eventText;
    switch (eventId) {
    case Evt_TaskResult_Failed:
        eventText = QStringLiteral("探测器任务失败: cmd=%1, error=%2。")
                        .arg(param1)
                        .arg(param2);
        break;
    case Evt_WaitImage_Timeout:
        eventText = QStringLiteral("探测器等待图像超时，可能未曝光或图像丢失。");
        break;
    case Evt_Exp_Prohibit:
        eventText = QStringLiteral("探测器禁止曝光，请检查光源/触发/联锁状态。");
        break;
    case Evt_Exp_Timeout:
        eventText = QStringLiteral("探测器曝光超时，请检查曝光允许、触发和联锁时序。");
        break;
    case Evt_TemplateOverDue:
        eventText = QStringLiteral("探测器校正模板过期，请重新制作 Offset/Gain/Defect 模板。");
        break;
    case Evt_Image_Trans_Slow:
        eventText = QStringLiteral("探测器图像传输较慢，请检查网络链路。");
        break;
    case Evt_Image_Abandon:
        eventText = QStringLiteral("探测器因网络状况丢弃图像。");
        break;
    default:
        if (eventLevel < 0) {
            eventText = QStringLiteral("探测器事件错误: event=%1, level=%2, msg=%3")
                            .arg(eventId)
                            .arg(eventLevel)
                            .arg(msg);
        }
        break;
    }

    if (eventText.isEmpty()) {
        return;
    }

    const QString detail = QStringLiteral("%1 (event=%2, param1=%3, param2=%4, msg=%5)")
                               .arg(eventText)
                               .arg(eventId)
                               .arg(param1)
                               .arg(param2)
                               .arg(msg);
    m_lastDetectorWarningDetail = detail;
    qWarning() << "[DetectorEvent]" << detail;
    updateAcquireStatusText(detail);
}

void MainWindow::onDetectorAcquisitionStateChanged(bool running, bool continuous)
{
    /*
     * 用 worker 回传的真实采集状态反向驱动 UI 状态机。
     * 这样无论是用户手动停止还是底层自动结束单帧采集，界面都能回到一致状态。
     */
    const AcquireState previousState = m_acquireState;
    const bool wasContinuousPreview = m_continuousPreviewActive;
    const bool wasPreviewOnly = m_previewOnlyActive;

    if (running) {
        if (wasPreviewOnly && continuous) {
            setAcquireState(AcquireState::Previewing);
        } else {
            setAcquireState(continuous ? AcquireState::Continuous : AcquireState::Single);
        }
        if (linkedAcquisitionActive()) {
            if (!continuous) {
                finishLinkedAcquisition(
                    false,
                    QStringLiteral("detector_mode"),
                    buildLinkedFailureMessage(
                        QStringLiteral("联动采集要求探测器保持连续出图，但底层回报为单帧模式。")));
                return;
            }

            m_linkedShotRunningSeen = true;
            if (m_linkedAcquireState == LinkedAcquireState::StartingDetector) {
                qInfo() << "[LinkedAcquire] continuous detector stream started:"
                        << "frequency =" << m_currentMode.Frequency
                        << ", size =" << m_currentMode.ImageWidth << "x"
                        << m_currentMode.ImageHeight;
                updateAcquireStatusText(QStringLiteral("探测器已连续出图，正在移动到联动起始位置..."));
                ui->lbLinkedAcquireStatus->setText(
                    QStringLiteral("探测器已启动，正在移动到起始位置 %1")
                        .arg(QString::number(m_linkedAcquireParams.startPos, 'f', 3)));
                startLinkedMotorMove(m_linkedAcquireParams.startPos);
            } else {
                updateAcquireStatusText(QStringLiteral("联动采集中，探测器持续预览..."));
            }
        } else if (wasPreviewOnly && continuous) {
            updateAcquireStatusText(QStringLiteral("实时预览中（不保存）"));
        } else {
            updateAcquireStatusText(
                m_continuousAverageEnabled
                    ? QStringLiteral("连续采集中，计划平均 %1 张后保存 1 张...")
                          .arg(m_continuousSourceFrameTarget)
                    : (continuous
                           ? QStringLiteral("连续预览中，计划保存 %1 张...")
                                 .arg(m_acquireSaveTarget)
                           : QStringLiteral("单帧采集中...")));
        }
        return;
    }

    if (wasContinuousPreview) {
        if (m_continuousAverageEnabled && m_linkedAverageWorker) {
            m_linkedAverageWorker->endContinuousSession(m_continuousAverageSessionId);
        } else if (m_saveWorker) {
            m_saveWorker->endContinuousSession();
        }
    }
    m_continuousPreviewActive = false;
    m_previewOnlyActive = false;

    if (linkedAcquisitionActive()) {
        setAcquireState(m_detectorReady ? AcquireState::Idle : AcquireState::Disconnected);
        if (m_linkedAcquireState == LinkedAcquireState::Draining ||
            m_linkedAcquireState == LinkedAcquireState::Stopping) {
            tryFinalizeLinkedAcquisition();
            return;
        }
        const QString msg = buildLinkedFailureMessage(
            QStringLiteral("联动采集尚未结束，但探测器连续流已经停止。"));
        qWarning() << "[LinkedAcquire] unexpected detector stop:"
                   << ", previousAcquireState =" << static_cast<int>(previousState)
                   << ", message =" << msg;
        finishLinkedAcquisition(false,
                                QStringLiteral("detector_stopped"),
                                msg);
        return;
    }

    setAcquireState(m_detectorReady ? AcquireState::Idle : AcquireState::Disconnected);

    if (wasPreviewOnly ||
        previousState == AcquireState::StartingPreview ||
        previousState == AcquireState::Previewing) {
        setSingleFramePreviewAdjustable(false);
        updateAcquireStatusText(m_acquireDisplayedFrames > 0
            ? QStringLiteral("实时预览已停止，当前画面仅保留在内存显示，未写入文件")
            : QStringLiteral("实时预览未收到图像，启动已结束"));
    } else if (previousState == AcquireState::Single ||
        previousState == AcquireState::StartingSingle) {
        updateAcquireStatusText(QStringLiteral("单帧采集完成"));
    } else if (wasContinuousPreview) {
        if (m_continuousAverageEnabled) {
            updateAcquireStatusText(
                QStringLiteral("连续采集已停止：平均已接收 %1/%2 张，已保存 %3/1 张")
                    .arg(m_continuousAverageFramesAccepted)
                    .arg(m_continuousSourceFrameTarget)
                    .arg(m_acquireSavedFrames));
        } else {
            updateAcquireStatusText(
                QStringLiteral("连续预览已停止：UI 已显示 %1 帧，已保存 %2/%3 张")
                    .arg(m_acquireDisplayedFrames)
                    .arg(m_acquireSavedFrames)
                    .arg(m_acquireSaveTarget));
        }
    } else if (previousState == AcquireState::Stopping) {
        updateAcquireStatusText(QStringLiteral("采集已停止"));
    } else if (m_detectorReady) {
        updateAcquireStatusText(QStringLiteral("探测器已连接"));
    } else {
        updateAcquireStatusText(QStringLiteral("探测器未连接"));
    }
}

void MainWindow::onDetectorImageReady(const QByteArray& image,
                                      int imageSize,
                                      int frameNo,
                                      int width,
                                      int height,
                                      int bytesPerPixel,
                                      qint64 arrivalTimestampMs)
{
    /*
     * 探测器帧到达后同时做两件事：
     * 1. 立即更新界面预览；
     * 2. 把原始帧异步投递给保存线程落盘。
     */
    const bool linkedPreview = linkedAcquisitionBusy();
    const bool singleFramePreview =
        !linkedPreview &&
        (m_acquireState == AcquireState::StartingSingle ||
         m_acquireState == AcquireState::Single);
    const bool previewOnly =
        !linkedPreview &&
        m_previewOnlyActive &&
        (m_acquireState == AcquireState::StartingPreview ||
         m_acquireState == AcquireState::Previewing ||
         m_acquireState == AcquireState::Stopping);
    const bool adjustablePreview = singleFramePreview || previewOnly;
    const bool hasFixedPreviewWindow =
        adjustablePreview &&
        (m_previewWindowLevelManual ||
         (previewOnly && !m_lastSingleFramePreviewSource.isEmpty()));
    if (!adjustablePreview) {
        setSingleFramePreviewAdjustable(false);
    }

    quint16 displayMin = 0;
    quint16 displayMax = 0;
    QImage preview = buildPreviewImage(image,
                                       width,
                                       height,
                                       bytesPerPixel,
                                       ui->lbAcquirePreview->size(),
                                       hasFixedPreviewWindow
                                           ? m_previewWindowLevel
                                           : 0.0,
                                       hasFixedPreviewWindow
                                           ? m_previewWindowWidth
                                           : 0.0,
                                       &displayMin,
                                       &displayMax);
    if (preview.isNull()) {
        const QString detail = QStringLiteral(
            "无法显示探测器帧 %1：尺寸=%2x%3，像素字节=%4，payload=%5。")
                                   .arg(frameNo)
                                   .arg(width)
                                   .arg(height)
                                   .arg(bytesPerPixel)
                                   .arg(imageSize);
        qWarning() << "[Acquire]" << detail;
        updateAcquireStatusText(detail);
        if (m_acquireState == AcquireState::Continuous ||
            m_acquireState == AcquireState::StartingContinuous) {
            stopDetectorAcquisition(false);
        }
        return;
    }

    if (singleFramePreview || previewOnly) {
        const bool firstPreviewFrame = m_lastSingleFramePreviewSource.isEmpty();
        m_lastSingleFramePreviewSource = image;
        m_previewSourceWidth = width;
        m_previewSourceHeight = height;
        m_previewSourceBytesPerPixel = bytesPerPixel;
        if (firstPreviewFrame || singleFramePreview) {
            m_previewAutoMinimum = displayMin;
            m_previewAutoMaximum = displayMax;
            m_previewAutoWindowLevel = (static_cast<double>(displayMin) + displayMax) / 2.0;
            m_previewAutoWindowWidth = qMax(1.0,
                                             static_cast<double>(displayMax) - displayMin);
            m_previewWindowLevel = m_previewAutoWindowLevel;
            m_previewWindowWidth = m_previewAutoWindowWidth;
            m_previewWindowLevelManual = false;
        }
        if (!m_singleFramePreviewAdjustable) {
            setSingleFramePreviewAdjustable(true);
        }
    }

    m_lastPreviewImage = std::move(preview);
    if (m_acquirePreviewRangeLabel) {
        m_acquirePreviewRangeLabel->setText(
            QStringLiteral("灰度范围：%1 - %2").arg(displayMin).arg(displayMax));
        m_acquirePreviewRangeLabel->show();
    }
    ++m_acquireDisplayedFrames;

    // UI 预览按转置后的方向显示，因此宽高也要互换。
    updateAcquireFrameInfoText(frameNo, height, width, bytesPerPixel);
    updatePreviewPixmap();

    if (previewOnly) {
        return;
    }

    if (linkedAcquisitionActive()) {
        handleLinkedFrame(image,
                          frameNo,
                          width,
                          height,
                          bytesPerPixel,
                          arrivalTimestampMs);
        return;
    }

    // 连续采集的前 N 帧已从 DetectorWorker 直接进入保存队列；
    // UI 在这里逐帧显示，第 N 帧成功入队后由保存 worker 通知主窗口停止探测器。
    if (m_acquireState == AcquireState::StartingContinuous ||
        m_acquireState == AcquireState::Continuous ||
        m_acquireState == AcquireState::Stopping) {
        return;
    }

    const bool normalAcquisitionSaving =
        m_acquireState == AcquireState::StartingSingle ||
        m_acquireState == AcquireState::Single ||
        m_acquireState == AcquireState::Continuous;

    // Frames that arrive while stopping are detector-buffer tail frames: preview only.
    if (normalAcquisitionSaving && !m_acquireSessionDir.isEmpty()) {
        emit saveAcquiredFrame(m_acquireSessionDir,
                               m_nextAcquireSequenceNo++,
                               image,
                               width,
                               height,
                               bytesPerPixel);
    }
}

void MainWindow::onAcquireFrameSaved(int sequenceNo, const QString& filePath)
{
    if (!m_acquireSessionDir.isEmpty() &&
        QFileInfo(filePath).absolutePath() == QFileInfo(m_acquireSessionDir).absoluteFilePath()) {
        ++m_acquireSavedFrames;
    }

    if (!linkedAcquisitionBusy()) {
        if (m_currentSessionContinuous) {
            const bool stillRunning = m_acquireState == AcquireState::Continuous ||
                                      m_acquireState == AcquireState::StartingContinuous ||
                                      m_acquireState == AcquireState::Stopping;
            if (m_continuousAverageEnabled) {
                updateAcquireStatusText(
                    (stillRunning
                         ? QStringLiteral("连续采集平均中：已接收 %1/%2 张，已保存 %3/1 张")
                         : QStringLiteral("连续采集平均完成：已接收 %1/%2 张，已保存 %3/1 张"))
                        .arg(m_continuousAverageFramesAccepted)
                        .arg(m_continuousSourceFrameTarget)
                        .arg(m_acquireSavedFrames));
            } else {
                updateAcquireStatusText(
                    (stillRunning
                         ? QStringLiteral("连续预览中：UI 已显示 %1 帧，已保存 %2/%3 张")
                         : QStringLiteral("连续预览已停止：UI 已显示 %1 帧，已保存 %2/%3 张"))
                        .arg(m_acquireDisplayedFrames)
                        .arg(m_acquireSavedFrames)
                        .arg(m_acquireSaveTarget));
            }
        }
        return;
    }

    const auto pendingIt = m_linkedPendingFrames.find(sequenceNo);
    if (pendingIt == m_linkedPendingFrames.end()) {
        finishLinkedAcquisition(false,
                                QStringLiteral("save"),
                                buildLinkedFailureMessage(
                                    QStringLiteral("收到未知联动帧保存完成信号: sequence=%1。")
                                        .arg(sequenceNo)));
        return;
    }

    const LinkedPendingFrame pending = pendingIt.value();
    m_linkedPendingFrames.erase(pendingIt);

    LinkedFrameRecord record;
    record.sequenceNo = sequenceNo;
    record.shotId = pending.shotId;
    record.fileName = QFileInfo(filePath).fileName();
    record.detectorFrameNo = pending.detectorFrameNo;
    record.targetPosition = pending.targetPosition;
    record.commandPosition = pending.commandPosition;
    record.actualPosition = pending.actualPosition;
    record.runningState = pending.runningState;
    record.speed = pending.speed;
    record.discardedFrames = pending.discardedFrames;
    record.motorSettledTimestampMs = pending.motorSettledTimestampMs;
    record.frameArrivalTimestampMs = pending.frameArrivalTimestampMs;
    record.timestamp = pending.timestamp;
    m_linkedFrameRecords.append(record);
    qInfo() << "[LinkedAcquire] frame saved:"
            << "sequenceNo =" << sequenceNo
            << ", shotId =" << pending.shotId
            << ", file =" << filePath
            << ", records =" << m_linkedFrameRecords.size()
            << "/" << m_linkedAcquireParams.projectionCount;
    writeLinkedManifest(false, m_linkedFailureStage, m_linkedFailureMessage);
    if (m_linkedAcquireState == LinkedAcquireState::Draining ||
        m_linkedAcquireState == LinkedAcquireState::Stopping) {
        ui->lbLinkedAcquireStatus->setText(
            QStringLiteral("正在完成后台平均和写盘：已采满 %1/%2 个角度，已保存 %3 个")
                .arg(m_linkedCurrentIndex)
                .arg(m_linkedAcquireParams.projectionCount)
                .arg(m_linkedFrameRecords.size()));
    }
    tryFinalizeLinkedAcquisition();
}

void MainWindow::onAcquireFrameSaveFailed(int sequenceNo, const QString& message)
{
    if (!linkedAcquisitionBusy() || !m_linkedPendingFrames.contains(sequenceNo)) {
        return;
    }

    m_linkedPendingFrames.remove(sequenceNo);
    if (m_linkedAverageWorker && m_linkedAverageSessionStarted) {
        m_linkedAverageWorker->cancelSession(m_linkedSessionId);
    }
    finishLinkedAcquisition(false,
                            QStringLiteral("save"),
                            buildLinkedFailureMessage(
                                QStringLiteral("联动平均投影 %1 保存失败: %2")
                                    .arg(sequenceNo)
                                    .arg(message)));
}

void MainWindow::onLinkedProjectionAveraged(quint64 sessionId,
                                            int sequenceNo,
                                            int detectorFrameNo,
                                            qint64 arrivalTimestampMs)
{
    Q_UNUSED(detectorFrameNo);
    Q_UNUSED(arrivalTimestampMs);
    if (sessionId != m_linkedSessionId) {
        return;
    }

    auto it = m_linkedPendingFrames.find(sequenceNo);
    if (it != m_linkedPendingFrames.end()) {
        it->averaged = true;
    }
    ++m_linkedAveragedCount;
}

void MainWindow::onLinkedAverageFailed(quint64 sessionId, const QString& message)
{
    if (sessionId != m_linkedSessionId || !linkedAcquisitionBusy()) {
        return;
    }

    for (auto it = m_linkedPendingFrames.begin(); it != m_linkedPendingFrames.end();) {
        if (!it->averaged) {
            it = m_linkedPendingFrames.erase(it);
        } else {
            ++it;
        }
    }
    finishLinkedAcquisition(false,
                            QStringLiteral("average"),
                            buildLinkedFailureMessage(
                                QStringLiteral("联动投影平均失败: %1").arg(message)));
}

void MainWindow::onLinkedAverageDrained(quint64 sessionId)
{
    if (sessionId != m_linkedSessionId) {
        return;
    }
    m_linkedAverageDrained = true;
    m_linkedAverageSessionStarted = false;
    if (!m_linkedFailureStage.isEmpty()) {
        for (auto it = m_linkedPendingFrames.begin(); it != m_linkedPendingFrames.end();) {
            if (!it->averaged) {
                it = m_linkedPendingFrames.erase(it);
            } else {
                ++it;
            }
        }
    }
    tryFinalizeLinkedAcquisition();
}

void MainWindow::onLinkedAxisSettled(quint8 axisId,
                                     float targetPos,
                                     bool ok,
                                     float commandPos,
                                     float actualPos,
                                     qint32 runningState,
                                     float speed,
                                     qint64 settledTimestampMs,
                                     const QString& message)
{
    if (m_linkedAcquireState != LinkedAcquireState::Settling ||
        axisId != static_cast<quint8>(m_linkedAcquireParams.axisId)) {
        return;
    }

    m_lastMotorCommandPos[m_linkedAcquireParams.axisId] = commandPos;
    m_lastMotorActualPos[m_linkedAcquireParams.axisId] = actualPos;
    m_lastMotorSpeed[m_linkedAcquireParams.axisId] = speed;
    m_lastMotorRunningStates[m_linkedAcquireParams.axisId] = runningState;
    m_linkedCurrentTarget = targetPos;

    if (!ok) {
        finishLinkedAcquisition(false,
                                QStringLiteral("motor_settle"),
                                buildLinkedFailureMessage(QStringLiteral("电机到位失败: %1").arg(message)));
        return;
    }

    ++m_linkedCurrentShotId;
    m_linkedShotFrameReceived = false;
    m_linkedCurrentSampleCount = 0;
    m_linkedMotorSettledTimestampMs = settledTimestampMs;
    m_linkedSettledCommandPosition = commandPos;
    m_linkedSettledActualPosition = actualPos;
    m_linkedSettledRunningState = runningState;
    m_linkedSettledSpeed = speed;
    m_linkedDiscardFramesTarget = linkedDiscardFrameCount(m_currentMode.Frequency);
    m_linkedDiscardFramesRemaining = m_linkedDiscardFramesTarget;
    m_linkedAcquireState = LinkedAcquireState::WaitingFrame;
    qInfo() << "[LinkedAcquire] motor settled; arm adaptive frame discard:"
            << linkedShotSummary()
            << ", motorCommand =" << commandPos
            << ", motorActual =" << actualPos
            << ", motorRunning =" << runningState
            << ", motorSpeed =" << speed
            << ", settledTimestampMs =" << settledTimestampMs
            << ", discardFrames =" << m_linkedDiscardFramesTarget
            << ", detectorMode =" << QStringLiteral("%1x%2, binning=%3, frequency=%4, exposure=%5")
                                      .arg(m_currentMode.ImageWidth)
                                      .arg(m_currentMode.ImageHeight)
                                      .arg(m_currentMode.Binning)
                                      .arg(m_currentMode.Frequency)
                                      .arg(m_currentMode.ExposureMode);
    ui->lbLinkedAcquireStatus->setText(
        QStringLiteral("电机已停止并到位 %1，将丢弃 %2 帧后采集第 %3/%4 个角度的 %5 张平均帧")
            .arg(QString::number(targetPos, 'f', 3))
            .arg(m_linkedDiscardFramesTarget)
            .arg(m_linkedCurrentIndex + 1)
            .arg(m_linkedAcquireParams.projectionCount)
            .arg(m_linkedAcquireParams.framesPerProjection));
    updateAcquireStatusText(QStringLiteral("联动采集中，正在丢弃电机停止后的过渡帧..."));
    updateLinkedAcquireControls();
}

void MainWindow::onLinkedHomeFinished(quint8 axisId,
                                      bool ok,
                                      quint32 homeState,
                                      const QString& message)
{
    if (axisId != static_cast<quint8>(kLinkedHomeAxisId) ||
        m_linkedAcquireState != LinkedAcquireState::Homing) {
        return;
    }

    m_lastMotorHomeStates[kLinkedHomeAxisId] = homeState;
    qInfo() << "[LinkedAcquire] Z-axis home confirmation:"
            << "ok =" << ok
            << ", state =" << QString::number(homeState, 16)
            << ", message =" << message;

    if (!ok) {
        finishLinkedAcquisition(
            false,
            QStringLiteral("z_home"),
            QStringLiteral("Z 轴未能确认归零，联动采集不会启动：%1").arg(message));
        return;
    }

    setMotorOperationStatusText(message);
    beginLinkedAcquisitionAfterHome();
}

void MainWindow::resizeEvent(QResizeEvent* event)
{
    QMainWindow::resizeEvent(event);
    resizeReconstructionHeader();
    updatePreviewPixmap();
}

ReconWorker::Task MainWindow::buildReconstructionTask() const
{
    /*
     * 把界面参数打包成一份不可变 Task，作为 UI 线程与重建线程之间的契约。
     * 这里最容易出错的是坐标/轴顺序，因此 volume spacing/size/origin 的赋值不要随意调换。
     */
    ReconWorker::Task task;

    switch (ui->cbReconAlgm->currentIndex()) {
    case 1:
        task.algorithm = ReconWorker::Algorithm::SART;
        break;
    case 0:
    default:
        task.algorithm = ReconWorker::Algorithm::FDK;
        break;
    }

    task.useCuda = ui->rbCUDA->isChecked();
    task.projectionDirectory = ui->leProjFolder->text();
    task.outputFilePath = ui->leReconSavePath->text();

    task.projectionImageParams.spacing[0] = ui->dSpinDetSpacingX->value();
    task.projectionImageParams.spacing[1] = ui->dSpinDetSpacingY->value();
    task.projectionImageParams.spacing[2] = 1.0;
    /*
     * 投影 origin 取探测器中心为坐标原点。
     * 这样 RTK 读入的投影在物理空间里是居中的，后续几何参数更直观。
     */
    task.projectionImageParams.origin[0] =
        -(ui->spinDetU->value() - 1) * task.projectionImageParams.spacing[0] / 2;
    task.projectionImageParams.origin[1] =
        -(ui->spinDetV->value() - 1) * task.projectionImageParams.spacing[1] / 2;
    task.projectionImageParams.origin[2] = 0.0;
    task.projectionImageParams.computeLineIntegral = ui->cbReconRawIntensity->isChecked();
    task.projectionImageParams.estimateGlobalI0 = ui->cbReconRawIntensity->isChecked();
    task.projectionImageParams.iDark = 0.0;
    if (task.projectionImageParams.computeLineIntegral && m_reconFixedI0 > 0.0) {
        task.projectionImageParams.i0 = m_reconFixedI0;
        task.projectionImageParams.estimateGlobalI0 = false;
    }

    /*
     * 当前工程约定 UI 中体数据轴顺序是 X / Y / Z，但重建内部按 X / Z / Y 组织。
     * 这里和 ReconWorker::writeImage() 的轴置换是一对，后续修改必须一起检查。
     */
    task.volumeParams.spacing[0] = ui->dSpinVolSpacingX->value();
    task.volumeParams.spacing[1] = ui->dSpinVolSpacingZ->value();
    task.volumeParams.spacing[2] = ui->dSpinVolSpacingY->value();
    task.volumeParams.size[0] = ui->spinVolX->value();
    task.volumeParams.size[1] = ui->spinVolZ->value();
    task.volumeParams.size[2] = ui->spinVolY->value();
    task.volumeParams.origin[0] =
        -(task.volumeParams.size[0] - 1.0) * task.volumeParams.spacing[0] / 2;
    task.volumeParams.origin[1] =
        -(task.volumeParams.size[1] - 1.0) * task.volumeParams.spacing[1] / 2;
    task.volumeParams.origin[2] =
        -(task.volumeParams.size[2] - 1.0) * task.volumeParams.spacing[2] / 2;

    const int projectionCount = ui->spinAngleNum->value();
    if (m_reconOverrideOrigin) {
        task.volumeParams.origin[0] = m_reconOrigin[0];
        task.volumeParams.origin[1] = m_reconOrigin[2];
        task.volumeParams.origin[2] = m_reconOrigin[1];
    }
    const double sid = ui->dSpinSID->value();
    const double sdd = ui->dSpinSDD->value();
    const double rtkAngleDirection = m_reconAngleDirection != 0
        ? static_cast<double>(m_reconAngleDirection)
        : (m_hasAppliedCorrectionGeometry
               ? -static_cast<double>(m_correctionAcquisitionDirection)
               : 1.0);
    task.geometryParams.views.clear();
    task.geometryParams.views.reserve(projectionCount);
    /*
     * 当前默认把一圈投影均匀分布在 360 度。
     * 如果后续改成读取真实角度表，应从这里替换为逐帧角度输入。
     */
    for (int projectionIndex = 0; projectionIndex < projectionCount; ++projectionIndex) {
        FdkPipeline::ProjectionViewParam view;
        view.sid = sid;
        view.sdd = sdd;
        view.gantryAngleDeg = rtkAngleDirection *
            static_cast<double>(projectionIndex) / projectionCount * 360.0;
        view.projOffsetX = ui->dSpinOffsetX->value();
        view.projOffsetY = ui->dSpinOffsetY->value();
        view.inPlaneAngleDeg = m_hasAppliedCorrectionGeometry
            ? m_correctionInPlaneAngleDeg
            : 0.0;
        task.geometryParams.views.push_back(view);
        if (m_reconOverrideInPlane)
            task.geometryParams.views.back().inPlaneAngleDeg = m_reconInPlane;
    }

    task.fdkParams.hannCutFrequency = ui->dSpinFDKhannCut->value();
    task.fdkParams.truncationCorrection = ui->dSpinFDKtrucCorrect->value();
    task.fdkParams.applyFieldOfViewMask = ui->cbFDKFoV->isChecked();

    task.initParams.mode = task.useCuda
        ? SartPipeline::InitializationMode::FDK_CUDA
        : SartPipeline::InitializationMode::FDK_CPU;
    task.initParams.fdkParams = task.fdkParams;

    task.sartParams.numberOfIterations = static_cast<unsigned int>(ui->spinSARTIter->value());
    task.sartParams.numberOfProjectionsPerSubset = ui->spinSARTSubset->value();
    task.sartParams.lambda = ui->dSpinSARTLambda->value();
    task.sartParams.applyFieldOfViewMask = ui->cbSARTFoV->isChecked();

    task.tvParams.enabled = ui->spinSARTTVIter->value() > 0;
    task.tvParams.numberOfIterations = static_cast<unsigned int>(ui->spinSARTTVIter->value());
    task.tvParams.gamma = ui->dSpinSARTTVGamma->value();
    return task;
}

void MainWindow::startReconstructionTask(const ReconWorker::Task& task)
{
    /*
     * MainWindow 只负责把 UI 参数打包后交给 ReconWorker。
     * 真正的重建执行、进度上报和取消检查都在独立线程里完成。
     */
    ui->btnReconEx->setEnabled(false);
    ui->btnReconCancel->setEnabled(true);
    ui->lbReconProgress->setText(QStringLiteral("正在启动重建任务..."));

    m_reconThread = new QThread(this);
    m_reconWorker = new ReconWorker(task);
    m_reconWorker->moveToThread(m_reconThread);
    updateReconstructionSummary();
    ui->lblReconWorkflow->setText(QStringLiteral("状态：正在启动\n等待重建线程开始工作..."));

    connect(m_reconThread, &QThread::started,
            m_reconWorker, &ReconWorker::process);

    connect(m_reconWorker, &ReconWorker::progress,
            this,
            [this](const QString& msg) {
                ui->lbReconProgress->setText(msg);
                ui->lblReconWorkflow->setText(
                    QStringLiteral("状态：运行中\n当前阶段：%1").arg(msg));
            },
            Qt::QueuedConnection);

    connect(m_reconWorker, &ReconWorker::finished,
            this,
            [this](const QString& path) {
                Q_UNUSED(path);
                ui->btnReconCancel->setEnabled(false);
                ui->lbReconProgress->setText(QStringLiteral("重建完成"));
                ui->lblReconWorkflow->setText(QStringLiteral("状态：已完成\n重建结果已写入指定输出路径。"));
            },
            Qt::QueuedConnection);

    connect(m_reconWorker, &ReconWorker::failed,
            this,
            [this](const QString& err) {
                ui->btnReconCancel->setEnabled(false);
                ui->lbReconProgress->setText(QStringLiteral("重建失败"));
                ui->lblReconWorkflow->setText(
                    QStringLiteral("状态：失败\n%1").arg(err));
                QMessageBox::critical(this, QStringLiteral("重建错误"), err);
                qCritical() << err;
            },
            Qt::QueuedConnection);

    connect(m_reconWorker, &ReconWorker::canceled,
            this,
            [this](const QString& msg) {
                ui->btnReconCancel->setEnabled(false);
                ui->lbReconProgress->setText(msg);
                ui->lblReconWorkflow->setText(
                    QStringLiteral("状态：已取消\n%1").arg(msg));
            },
            Qt::QueuedConnection);

    connect(m_reconWorker, &ReconWorker::finished,
            m_reconThread, &QThread::quit);
    connect(m_reconWorker, &ReconWorker::failed,
            m_reconThread, &QThread::quit);
    connect(m_reconWorker, &ReconWorker::canceled,
            m_reconThread, &QThread::quit);

    connect(m_reconThread, &QThread::finished,
            m_reconWorker, &QObject::deleteLater);
    connect(m_reconThread, &QThread::finished,
            this, [this, thread = m_reconThread, worker = m_reconWorker]() {
                ui->btnReconEx->setEnabled(true);
                ui->btnReconCancel->setEnabled(false);
                if (m_reconWorker == worker) {
                    m_reconWorker = nullptr;
                }
                if (m_reconThread == thread) {
                    m_reconThread = nullptr;
                }
                thread->deleteLater();
            });

    m_reconThread->start();
}

void MainWindow::on_btnReconEx_clicked()
{
    if (m_reconThread)
        return;

    syncReconstructionParametersFromProjectionDir();

    QString error;
    if (!validateReconstructionInputs(&error)) {
        QMessageBox::warning(this, QStringLiteral("Reconstruction"), error);
        return;
    }

    if (ui->rbCUDA->isChecked() && !HnuctCudaCompiledIn()) {
        QMessageBox::warning(
            this,
            QStringLiteral("Reconstruction"),
            QStringLiteral("当前程序未编译 CUDA 支持，请选择 CPU 重建后重新完整编译工程。"));
        return;
    }

    startReconstructionTask(buildReconstructionTask());
}

void MainWindow::on_btnReconCancel_clicked()
{
    if (!m_reconWorker || !m_reconThread || !m_reconThread->isRunning())
        return;

    /*
     * 取消是协作式的。
     * 如果当前正处在某个 RTK/ITK Update() 内部，需要等该阶段自然返回后线程才会退出。
     */
    ui->btnReconCancel->setEnabled(false);
    m_reconWorker->requestStop();
    ui->lbReconProgress->setText(QStringLiteral("已发送停止请求，等待当前计算阶段结束..."));
    ui->lblReconWorkflow->setText(QStringLiteral("状态：正在取消\n等待当前计算阶段结束..."));
}

void MainWindow::on_cbFDKFoV_checkStateChanged(const Qt::CheckState &state)
{
    ui->cbSARTFoV->setCheckState(state);
}

void MainWindow::on_cbSARTFoV_checkStateChanged(const Qt::CheckState &state)
{
    ui->cbFDKFoV->setCheckState(state);
}

void MainWindow::on_btnSelectProjFolder_clicked()
{
    const QString projDir = QFileDialog::getExistingDirectory(
        this, QStringLiteral("选择投影文件目录"), QString());
    if (projDir.isEmpty())
        return;

    ui->leProjFolder->setText(projDir);
    ui->leReconSavePath->setText(reconstructionOutputPathForProjectionDir(projDir, workdir));

    QDir dir(projDir);
    const QStringList projectionFiles =
        dir.entryList(QStringList() << QStringLiteral("*.mha") << QStringLiteral("*.MHA"),
                      QDir::Files,
                      QDir::Name);
    if (!projectionFiles.isEmpty()) {
        ui->spinAngleNum->setValue(projectionFiles.size());

        int detU = 0;
        int detV = 0;
        if (readMhaDimSize(dir.filePath(projectionFiles.first()), detU, detV)) {
            ui->spinDetU->setValue(detU);
            ui->spinDetV->setValue(detV);
        }
    }

    if (!m_reconThread) {
        ui->btnReconEx->setEnabled(true);
        ui->btnReconCancel->setEnabled(false);
    }
}

void MainWindow::on_btSelectReconSavePath_clicked()
{
    const QString projectionDirPath = ui->leProjFolder->text().trimmed();
    const QString currentOutputPath = ui->leReconSavePath->text().trimmed();
    QString initialDirPath;

    if (!currentOutputPath.isEmpty()) {
        initialDirPath = QFileInfo(currentOutputPath).dir().absolutePath();
    }

    if (initialDirPath.isEmpty() || initialDirPath == QStringLiteral(".")) {
        initialDirPath = reconstructionOutputDirForProjectionDir(projectionDirPath, workdir);
    }

    if (!QDir(initialDirPath).exists()) {
        QDir().mkpath(initialDirPath);
    }

    const QString selectedDir = QFileDialog::getExistingDirectory(
        this,
        QStringLiteral("选择重建CT保存目录"),
        initialDirPath);

    if (selectedDir.isEmpty())
        return;

    ui->leReconSavePath->setText(
        QDir(selectedDir).filePath(
            reconstructionFileNameForSelectedDir(currentOutputPath, projectionDirPath)));
}
