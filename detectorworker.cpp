#include "detectorworker.h"

#include <QCoreApplication>
#include <QDateTime>
#include <QDebug>
#include <QDir>
#include <QEventLoop>
#include <QFileInfo>
#include <QMetaObject>
#include <QMetaType>
#include <QSettings>
#include <QStringList>
#include <QThread>
#include <QtGlobal>

#include <limits>

namespace
{
constexpr int kImagePollIntervalMs = 20;
constexpr quint64 kMinImageBufferBytes = 8ULL * 1024ULL * 1024ULL;
constexpr quint64 kBufferedFrameCount = 8ULL;
constexpr int kInvokeTimeoutMs = 2000;
constexpr int kAcquisitionResetDelayMs = 150;
constexpr int kAcquisitionModeSwitchDelayMs = 150;
constexpr int kSingleFrameMaxRetries = 2;
constexpr int kSingleFrameRetryDelayMs = 300;
constexpr int kSingleStableWarmupFrames = 2;

QString defaultCaliSubset(const QString& workDir)
{
    const QString configPath = QDir(workDir).filePath(QStringLiteral("config.ini"));
    QSettings config(configPath, QSettings::IniFormat);
    const QString subset = config.value(QStringLiteral("Calibration/Cfg_DefaultSubset"),
                                        QStringLiteral("Mode1")).toString().trimmed();
    return subset.isEmpty() ? QStringLiteral("Mode1") : subset;
}

QFileInfo latestOffsetTemplateFile(const QString& workDir, const QString& subset)
{
    const QDir subsetDir(QDir(workDir).filePath(QStringLiteral("Correct/%1").arg(subset)));
    const QFileInfoList offsetFiles = subsetDir.entryInfoList(
        QStringList{
            QStringLiteral("*offset*"),
            QStringLiteral("*Offset*"),
            QStringLiteral("*.of"),
            QStringLiteral("*.off"),
            QStringLiteral("*.offset")
        },
        QDir::Files,
        QDir::Time);
    return offsetFiles.isEmpty() ? QFileInfo() : offsetFiles.first();
}

bool offsetTemplateFileLooksFresh(const QFileInfo& fileInfo, const QDateTime& generationStart)
{
    if (!fileInfo.exists() || !fileInfo.isFile() || fileInfo.size() <= 0)
        return false;

    return fileInfo.lastModified() >= generationStart.addSecs(-2);
}
}

DetectorWorker::DetectorWorker(QObject* parent)
    : QObject(parent)
    , m_controller(nullptr)
{
    qRegisterMetaType<QString>("QString");
    qRegisterMetaType<QByteArray>("QByteArray");
}

DetectorWorker::~DetectorWorker()
{
    shutdown();
}

void DetectorWorker::initialize(const QString& workDir)
{
    m_workDir = workDir;
    m_currentCaliSubset = defaultCaliSubset(workDir);

    if (!m_controller) {
        m_controller = std::make_unique<DetectorController>();

        /*
         * 鍘傚晢 SDK 鍥炶皟绾跨▼涓嶅彲鎺э紝鍥犳杩欓噷缁熶竴 repost 鍥?worker 鑷繁鐨勭嚎绋嬨€?         * 鍚庣画鎵€鏈夌姸鎬佸彉鏇撮兘鍦ㄥ悓涓€绾跨▼鍐呬覆琛屾墽琛岋紝閬垮厤閿佸拰璺ㄧ嚎绋?UI 闂銆?         */
        m_controller->setErrorCallback([this](const QString& msg) {
            QMetaObject::invokeMethod(
                this,
                "onControllerError",
                Qt::QueuedConnection,
                Q_ARG(QString, msg));
        });

        m_controller->setEventCallback([this](int detectorId,
                                              int eventId,
                                              int eventLevel,
                                              const QString& msg,
                                              int param1,
                                              int param2) {
            QMetaObject::invokeMethod(
                this,
                "onControllerEvent",
                Qt::QueuedConnection,
                Q_ARG(int, detectorId),
                Q_ARG(int, eventId),
                Q_ARG(int, eventLevel),
                Q_ARG(QString, msg),
                Q_ARG(int, param1),
                Q_ARG(int, param2));
        });

        m_controller->setImageCallback([this](const QByteArray& image,
                                               int imageSize,
                                               int frameNo,
                                               int width,
                                               int height,
                                               int bytesPerPixel,
                                               qint64 arrivalTimestampMs) {
            const bool singleFrameAcceptedAtArrival =
                m_singleFrameAcceptEnabled.load(std::memory_order_relaxed);
            QMetaObject::invokeMethod(
                this,
                "onControllerImage",
                Qt::QueuedConnection,
                Q_ARG(QByteArray, image),
                Q_ARG(int, imageSize),
                Q_ARG(int, frameNo),
                Q_ARG(int, width),
                Q_ARG(int, height),
                Q_ARG(int, bytesPerPixel),
                Q_ARG(qint64, arrivalTimestampMs),
                Q_ARG(bool, singleFrameAcceptedAtArrival));
        });
    }

    if (!m_imagePollTimer) {
        /* 鍥惧儚缂撳瓨閲囩敤鈥滅煭鍛ㄦ湡杞 + 涓€娆″敖閲忔帓绌衡€濈殑绛栫暐锛屽噺灏戦瑙堝欢杩熴€?*/
        m_imagePollTimer = new QTimer(this);
        m_imagePollTimer->setInterval(kImagePollIntervalMs);
        m_imagePollTimer->setSingleShot(false);
        connect(m_imagePollTimer, &QTimer::timeout,
                this, &DetectorWorker::pollBufferedImages);
    }

    QString err;
    const bool ok = m_controller->initialize(workDir, err);
    if (!ok) {
        emitError(err);
    } else {
        m_currentCorrectOption = Enm_CorrectOp_Null;
    }

    emit initialized(ok);
}

void DetectorWorker::shutdown()
{
    stopPollingInternal(true);

    if (m_controller) {
        m_controller->shutdown();
        m_controller.reset();
    }

    m_workDir.clear();
    m_currentCaliSubset.clear();
    m_currentCorrectOption = Enm_CorrectOp_Null;
    m_lastContinuousFrameNo = -1;
}

void DetectorWorker::scanOnce(const QString& ip)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    if (!m_controller->scanOnce(ip, err)) {
        emitError(err);
    }
}

void DetectorWorker::detectorIsConnected()
{
    const bool ok = m_controller && m_controller->detectorIsConnected();
    emit connected(ok);
}

void DetectorWorker::setAttrInt(int attrId, int value)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    if (!m_controller->setAttrInt(attrId, value, err)) {
        emitError(err);
    }
}

void DetectorWorker::setAttrFloat(int attrId, float value)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    if (!m_controller->setAttrFloat(attrId, value, err)) {
        emitError(err);
    }
}

void DetectorWorker::setAttrStr(int attrId, const QString& value)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    if (!m_controller->setAttrStr(attrId, value, err)) {
        emitError(err);
    }
}

void DetectorWorker::getAttrInt(int attrId)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    int value = 0;
    if (!m_controller->getAttrInt(attrId, value, err)) {
        emitError(err);
        return;
    }

    emit attrIntRead(attrId, value);
}

void DetectorWorker::getAttrFloat(int attrId)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    float value = 0.0f;
    if (!m_controller->getAttrFloat(attrId, value, err)) {
        emitError(err);
        return;
    }

    emit attrFloatRead(attrId, value);
}

void DetectorWorker::getAttrStr(int attrId)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    QString value;
    if (!m_controller->getAttrStr(attrId, value, err)) {
        emitError(err);
        return;
    }

    emit attrStrRead(attrId, value);
}

void DetectorWorker::invoke(int cmdId, const QVariantList& args)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    if (!m_controller->invoke(cmdId, args, err)) {
        emitError(err);
    }
}

void DetectorWorker::syncInvoke(int cmdId, const QVariantList& args, int timeoutMs)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    if (!m_controller->syncInvoke(cmdId, args, timeoutMs, err)) {
        emitError(err);
    }
}

void DetectorWorker::readCurrentCorrectOption()
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    int option = 0;
    if (!m_controller->getAttrInt(Attr_CurrentCorrectOption, option, err)) {
        emitError(err);
        return;
    }

    m_currentCorrectOption = option;
    emit currentCorrectOptionRead(option);
}

void DetectorWorker::applyCorrectionSelection(bool enableOffset, bool enableGain, bool enableDefect)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    int currentOption = m_currentCorrectOption;
    if (!m_controller->getAttrInt(Attr_CurrentCorrectOption, currentOption, err)) {
        emitError(err);
        return;
    }

    /*
     * 鍙浛鎹㈢晫闈㈡帶鍒剁殑 Offset/Gain/Defect 涓変釜浣嶃€?     * 鍏跺畠鏍℃浣嶅彲鑳界敱 SDK 鎴栧巶瀹跺伐鍏风淮鎶わ紝蹇呴』鍘熸牱淇濈暀锛屽惁鍒欎細鎰忓鏀瑰彉鎺㈡祴鍣ㄧ姸鎬併€?     */
    if (enableOffset && !validateOffsetTemplate(err)) {
        m_currentCorrectOption = currentOption;
        emit currentCorrectOptionRead(currentOption);
        emitError(err);
        return;
    }

    if (enableGain && !validateGainTemplate(err)) {
        m_currentCorrectOption = currentOption;
        emit currentCorrectOptionRead(currentOption);
        emitError(err);
        return;
    }

    int mergedOption = currentOption & ~(CDetector::OFFSETMASK | CDetector::GAINMASK | CDetector::DEFECTMASK);
    if (enableOffset)
        mergedOption |= Enm_CorrectOp_SW_PreOffset;
    if (enableGain)
        mergedOption |= Enm_CorrectOp_SW_Gain;
    if (enableDefect)
        mergedOption |= Enm_CorrectOp_SW_Defect;

    if (!m_controller->syncInvoke(Cmd_SetCorrectOption, QVariantList{mergedOption}, kInvokeTimeoutMs, err)) {
        m_currentCorrectOption = currentOption;
        emit currentCorrectOptionRead(currentOption);
        emitError(err);
        return;
    }

    m_currentCorrectOption = mergedOption;
    emit currentCorrectOptionApplied(mergedOption);
}

void DetectorWorker::setCaliSubset(const QString& subset)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    /*
     * 涓嶅悓 ApplicationMode 鍙兘瀵瑰簲涓嶅悓鏍℃瀛愰泦銆?     * 鍒囨崲妯″紡鍚庡厛鍛婅瘔 SDK 褰撳墠 subset锛屽啀閲嶆柊璇诲彇鏍℃浣嶏紝淇濊瘉 UI 涓庡疄闄呯‖浠剁姸鎬佷竴鑷淬€?     */
    if (!m_controller->syncInvoke(Cmd_SetCaliSubset, QVariantList{subset}, kInvokeTimeoutMs, err)) {
        emitError(err);
        return;
    }

    m_currentCaliSubset = subset.trimmed().isEmpty() ? defaultCaliSubset(m_workDir) : subset.trimmed();

    readCurrentCorrectOption();
}

void DetectorWorker::applyAcqModeParams(int binning, int exposureMode)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    /*
     * DynamicApplicationMode.ini 涓殑 Binning/ExposureMode 闇€瑕佹槧灏勪负 SDK 鍙?     * 鎺ュ彈鐨勭‖浠跺弬鏁板悗涓嬪彂銆?     *
     * - Binning (INI 鍊?0/1) 涓?Enm_Binning 鏋氫妇涓€鑷达紝鐩存帴鍐欏叆鍗冲彲銆?     * - ExposureMode (INI 鍊?129=Continous / 131=Flush) 灞炰簬 Enm_ExpMode 鏋氫妇銆?     *   浣?Attr_AcqParam_Mode_W 鏈熸湜鐨勬槸 Enm_AcqMode 鏋氫妇 (4=Continous / 5=Flush)锛?     *   闇€瑕佸仛涓€灞傛槧灏勶紝鍚﹀垯 SDK 浼氭姤 Err_InvalidParamValue(20)銆?     */
    if (!m_controller->setAttrInt(Attr_AcqParam_Binning_W, binning, err)) {
        emitError(QString("Failed to set Binning: %1").arg(err));
        return;
    }

    const int acqMode = exposureModeToAcqMode(exposureMode);
    if (acqMode < 0) {
        emitError(QString("Unsupported ExposureMode from INI: %1").arg(exposureMode));
        return;
    }

    if (!m_controller->setAttrInt(Attr_AcqParam_Mode_W, acqMode, err)) {
        emitError(QString("Failed to set AcqMode: %1").arg(err));
        return;
    }

    qInfo() << "[DetectorWorker] applyAcqModeParams: Binning =" << binning
            << ", ExposureMode(INI) =" << exposureMode
            << ", AcqMode(SDK) =" << acqMode;
}

int DetectorWorker::exposureModeToAcqMode(int exposureMode)
{
    switch (exposureMode) {
    case Enm_ExpMode_Continous:   // 129 (0x81)
        return Enm_AcqMode_Continous;  // 4
    case Enm_ExpMode_Flush:       // 131 (0x83)
        return Enm_AcqMode_Flush;      // 5
    default:
        return -1;
    }
}

void DetectorWorker::setCaliSubsetAndVerify(const QString& subset,
                                            int expectedBinning,
                                            int expectedFrequency,
                                            int expectedExposureMode)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    const QString expectedSubset = subset.trimmed().isEmpty() ? defaultCaliSubset(m_workDir) : subset.trimmed();
    if (!m_controller->syncInvoke(Cmd_SetCaliSubset, QVariantList{expectedSubset}, kInvokeTimeoutMs, err)) {
        emit applicationModeVerified(false, err, m_currentCorrectOption);
        emitError(err);
        return;
    }

    m_currentCaliSubset = expectedSubset;

    QString actualSubset;
    int actualCorrectOption = 0;
    int actualBinning = -1;
    int actualIntervalMs = 0;
    int actualExposureMode = -1;

    QStringList failures;
    auto readInt = [&](int attrId, int& value, const QString& label) {
        QString readErr;
        if (!m_controller->getAttrInt(attrId, value, readErr)) {
            failures << QString("Failed to read %1: %2").arg(label, readErr);
        }
    };

    QString readErr;
    if (!m_controller->getAttrStr(Attr_CurrentSubset, actualSubset, readErr)) {
        failures << QString("Failed to read current subset: %1").arg(readErr);
    }
    readInt(Attr_CurrentCorrectOption, actualCorrectOption, QStringLiteral("CorrectOption"));
    readInt(Attr_UROM_BinningMode, actualBinning, QStringLiteral("Binning"));
    readInt(Attr_UROM_SequenceIntervalTime, actualIntervalMs, QStringLiteral("SequenceInterval"));
    readInt(Attr_UROM_ExpMode, actualExposureMode, QStringLiteral("ExposureMode"));

    if (failures.isEmpty()) {
        const int actualFrequency = actualIntervalMs > 0
            ? qRound(1000.0 / static_cast<double>(actualIntervalMs))
            : 0;
        if (QString::compare(actualSubset.trimmed(), expectedSubset, Qt::CaseInsensitive) != 0) {
            failures << QStringLiteral("subset mismatch: expected %1, actual %2")
                            .arg(expectedSubset, actualSubset.trimmed());
        }
        if (actualBinning != expectedBinning) {
            failures << QStringLiteral("Binning mismatch: expected %1, actual %2")
                            .arg(expectedBinning)
                            .arg(actualBinning);
        }
        if (qAbs(actualFrequency - expectedFrequency) > 1) {
            failures << QStringLiteral("frequency mismatch: expected %1fps, actual about %2fps(interval=%3ms)")
                            .arg(expectedFrequency)
                            .arg(actualFrequency)
                            .arg(actualIntervalMs);
        }
        if (actualExposureMode != expectedExposureMode) {
            failures << QStringLiteral("ExposureMode mismatch: expected %1, actual %2")
                            .arg(expectedExposureMode)
                            .arg(actualExposureMode);
        }
    }

    m_currentCorrectOption = actualCorrectOption;
    const QString summary = QStringLiteral("subset=%1, binning=%2, fpsInterval=%3ms, exposure=%4, correct=0x%5")
                                .arg(actualSubset.trimmed().isEmpty() ? expectedSubset : actualSubset.trimmed())
                                .arg(actualBinning)
                                .arg(actualIntervalMs)
                                .arg(actualExposureMode)
                                .arg(actualCorrectOption, 0, 16);

    if (!failures.isEmpty()) {
        const QString message = QStringLiteral("Application mode verification failed: %1 | %2")
                                    .arg(failures.join(QStringLiteral("; ")), summary);
        qWarning() << "[DetectorWorker]" << message;
        emit applicationModeVerified(false, message, actualCorrectOption);
        return;
    }

    qInfo() << "[DetectorWorker] application mode verified:" << summary;
    emit applicationModeVerified(true, summary, actualCorrectOption);
}

void DetectorWorker::useImageBuffer(quint64 bufSizeBytes)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    if (!m_controller->useImageBuffer(bufSizeBytes, err)) {
        emitError(err);
    }
}

void DetectorWorker::clearImageBuffer()
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    if (!m_controller->clearImageBuffer(err)) {
        emitError(err);
    }
}

void DetectorWorker::fetchOneImage()
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        return;
    }

    DetectorController::ImageBufferInfo info;
    if (!m_controller->queryImageBufferInfo(info, err)) {
        emitError(err);
        return;
    }

    if (info.frameCount <= 0) {
        return;
    }

    if (!m_controller->fetchOneImage(info, err)) {
        emitError(err);
    }
}

void DetectorWorker::startSingleAcquisition(int expectedWidth, int expectedHeight, int expectedBytesPerPixel)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        emit acquisitionStateChanged(false, false);
        return;
    }

    if (m_acquisitionActive) {
        emitError("Detector acquisition is already running.");
        emit acquisitionStateChanged(true, m_continuousAcquisition);
        return;
    }

    m_singleExpectedWidth = expectedWidth;
    m_singleExpectedHeight = expectedHeight;
    m_singleExpectedBytesPerPixel = expectedBytesPerPixel;
    m_singleFrameRetryCount = 0;
    m_singleFrameDelivered = false;
    m_singleFrameAcceptEnabled.store(false, std::memory_order_relaxed);
    m_singleWarmupFramesSeen = 0;
    ++m_singleRequestId;

    m_acquisitionActive = true;
    m_continuousAcquisition = false;
    m_acquisitionPurpose = DetectorAcquisitionPurpose::SingleFrame;
    emit acquisitionStateChanged(true, false);

    /*
     * Keep the UI semantics as a single shot, but use the detector's stable
     * continuous-stream path internally: drop warm-up frames, save one frame,
     * then stop acquisition.
     */
    if (!startSingleStableStream("start", err)) {
        stopPollingInternal(true);
        emitError(err);
        return;
    }
}

void DetectorWorker::startContinuousAcquisition(int expectedWidth, int expectedHeight, int expectedBytesPerPixel)
{
    startContinuousAcquisitionInternal(expectedWidth,
                                       expectedHeight,
                                       expectedBytesPerPixel,
                                       false);
}

void DetectorWorker::startPreviewAcquisition(int expectedWidth,
                                              int expectedHeight,
                                              int expectedBytesPerPixel)
{
    startContinuousAcquisitionInternal(expectedWidth,
                                       expectedHeight,
                                       expectedBytesPerPixel,
                                       true);
}

void DetectorWorker::startContinuousAcquisitionInternal(int expectedWidth,
                                                        int expectedHeight,
                                                        int expectedBytesPerPixel,
                                                        bool previewOnly)
{
    QString err;
    if (!ensureController(err)) {
        emitError(err);
        emit acquisitionStateChanged(false, false);
        return;
    }

    if (m_acquisitionActive) {
        emitError("Detector acquisition is already running.");
        emit acquisitionStateChanged(true, m_continuousAcquisition);
        return;
    }

    auto startSdkContinuous = [this](QString& startErr) {
        return m_controller->invoke(Cmd_StartAcq, QVariantList{}, startErr);
    };

    if (!resetSdkTransaction(err)) {
        emitError(err);
        emit acquisitionStateChanged(false, false);
        return;
    }

    if (!switchToCallbackMode(err)) {
        emitError(err);
        emit acquisitionStateChanged(false, false);
        return;
    }

    /* 杩炵画閲囬泦涓庡崟甯ч噰闆嗗叡鐢ㄥ悓涓€鏉＄紦瀛樺嚭鍥鹃摼璺紝浠呭簳灞傚惎鍔ㄥ懡浠や笉鍚屻€?*/
    // After a single-frame acquisition, the E4 SDK needs an explicit reset and
    // callback-mode switch before StartAcq can be accepted again.
    if (!startSdkContinuous(err)) {
        const QString firstStartError = err;
        qWarning() << "[DetectorWorker] Continuous acquisition start failed once, resetting SDK transaction and retrying:"
                   << firstStartError;

        err.clear();
        if (!resetSdkTransaction(err) ||
            !switchToCallbackMode(err) ||
            !startSdkContinuous(err)) {
            const QString retryError = err.isEmpty() ? firstStartError : err;
            emitError(QString("%1; retry failed: %2").arg(firstStartError, retryError));
            emit acquisitionStateChanged(false, false);
            return;
        }
    }

    m_acquisitionActive = true;
    m_continuousAcquisition = true;
    m_acquisitionPurpose = previewOnly
        ? DetectorAcquisitionPurpose::PreviewOnly
        : DetectorAcquisitionPurpose::ContinuousSave;
    m_singleFrameRetryCount = 0;
    m_lastContinuousFrameNo = -1;
    m_continuousExpectedWidth = expectedWidth;
    m_continuousExpectedHeight = expectedHeight;
    m_continuousExpectedBytesPerPixel = expectedBytesPerPixel;

    emit acquisitionStateChanged(true, true);
}

void DetectorWorker::stopAcquisition()
{
    if (!m_controller) {
        stopPollingInternal(true);
        return;
    }

    QString err;
    if ((m_acquisitionActive || m_continuousAcquisition) &&
        !stopSdkAcquisition(true, err)) {
        stopPollingInternal(true);
        emitError(err);
        return;
    }

    stopPollingInternal(true);
}

void DetectorWorker::generateOffsetTemplate(const QString& subset)
{
    QString err;
    if (!ensureController(err)) {
        emit offsetTemplateFinished(false, err);
        return;
    }

    if (m_acquisitionActive) {
        const QString busy = QStringLiteral("Acquisition is running; cannot generate Offset template.");
        emit offsetTemplateFinished(false, busy);
        return;
    }

    const QString targetSubset = subset.trimmed().isEmpty() ? defaultCaliSubset(m_workDir) : subset.trimmed();
    emit offsetTemplateProgress(0, 0,
                                QStringLiteral("正在切换校正子集 %1").arg(targetSubset));

    if (!m_controller->syncInvoke(Cmd_SetCaliSubset, QVariantList{targetSubset}, 5000, err)) {
        emit offsetTemplateFinished(false, err);
        return;
    }
    m_currentCaliSubset = targetSubset;

    int totalFrames = 0;
    if (!m_controller->getAttrInt(Attr_OffsetTotalFrames, totalFrames, err)) {
        emit offsetTemplateFinished(false, err);
        return;
    }

    int intervalMs = 1000;
    QString intervalErr;
    if (!m_controller->getAttrInt(Attr_UROM_SequenceIntervalTime, intervalMs, intervalErr)) {
        qWarning() << "[DetectorWorker] read sequence interval failed before offset generation:" << intervalErr;
    }

    totalFrames = qMax(totalFrames, 1);
    intervalMs = qMax(intervalMs, 100);
    const qint64 timeoutMs = (static_cast<qint64>(totalFrames) + 10) * intervalMs + 5000;
    const QDateTime deadline = QDateTime::currentDateTime().addMSecs(timeoutMs);
    const QDateTime generationStart = QDateTime::currentDateTime();

    emit offsetTemplateProgress(
        0,
        totalFrames,
        QStringLiteral("正在制作 Offset 模板，请保持暗场条件"));
    m_offsetGenerationRunning = true;
    m_offsetGenerationFinished = false;
    m_offsetGenerationSucceeded = false;
    m_offsetGenerationErrorCode = 0;
    if (!m_controller->invoke(Cmd_OffsetGeneration, QVariantList{}, err)) {
        m_offsetGenerationRunning = false;
        emit offsetTemplateFinished(false, err);
        return;
    }

    int lastValidFrames = -1;
    while (QDateTime::currentDateTime() < deadline) {
        int validFrames = 0;
        QString progressErr;
        if (m_controller->getAttrInt(Attr_OffsetValidFrames, validFrames, progressErr)) {
            if (validFrames != lastValidFrames) {
                lastValidFrames = validFrames;
                emit offsetTemplateProgress(validFrames,
                                            totalFrames,
                                            QStringLiteral("Offset 模板制作中"));
            }
        } else {
            qWarning() << "[DetectorWorker] read offset progress failed:" << progressErr;
        }

        if (m_offsetGenerationFinished) {
            break;
        }

        // SDK 回调会重新投递到 worker 线程，这里要让事件队列处理完成通知。
        QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
        QThread::msleep(50);
    }

    QCoreApplication::processEvents(QEventLoop::AllEvents, 50);

    int validityState = 0;
    if (!m_controller->getAttrInt(Attr_OffsetValidityState, validityState, err)) {
        m_offsetGenerationRunning = false;
        m_offsetGenerationFinished = false;
        m_offsetGenerationSucceeded = false;
        m_offsetGenerationErrorCode = 0;
        emit offsetTemplateFinished(false, err);
        return;
    }

    int validFrames = 0;
    QString validErr;
    m_controller->getAttrInt(Attr_OffsetValidFrames, validFrames, validErr);
    const bool taskFinished = m_offsetGenerationFinished;
    const bool taskSucceeded = m_offsetGenerationSucceeded;
    const int taskErrorCode = m_offsetGenerationErrorCode;
    const QFileInfo offsetFile = latestOffsetTemplateFile(m_workDir, targetSubset);
    const bool fileLooksFresh = offsetTemplateFileLooksFresh(offsetFile, generationStart);
    const bool templateReady = (validityState != 0) && fileLooksFresh;
    m_offsetGenerationRunning = false;
    m_offsetGenerationFinished = false;
    m_offsetGenerationSucceeded = false;
    m_offsetGenerationErrorCode = 0;

    qInfo() << "[DetectorWorker] offset generation result:"
            << "taskFinished =" << taskFinished
            << ", taskSucceeded =" << taskSucceeded
            << ", taskErrorCode =" << taskErrorCode
            << ", validityState =" << validityState
            << ", validFrames =" << validFrames
            << ", totalFrames =" << totalFrames
            << ", file =" << offsetFile.filePath()
            << ", fileSize =" << offsetFile.size()
            << ", fileMtime =" << offsetFile.lastModified()
            << ", fileLooksFresh =" << fileLooksFresh;

    if (!taskFinished && !templateReady) {
        const QString msg = QStringLiteral("Offset 模板制作等待超时: valid=%1/%2, state=%3")
                                .arg(validFrames)
                                .arg(totalFrames)
                                .arg(validityState);
        qWarning() << "[DetectorWorker]" << msg;
        emit offsetTemplateFinished(false, msg);
        return;
    }

    if (taskFinished && !taskSucceeded && !templateReady) {
        const QString msg = QStringLiteral("Offset 模板未确认有效: valid=%1/%2, state=%3, taskErr=%4")
                                .arg(validFrames)
                                .arg(totalFrames)
                                .arg(validityState)
                                .arg(taskErrorCode);
        qWarning() << "[DetectorWorker]" << msg;
        emit offsetTemplateFinished(false, msg);
        return;
    }

    if (validityState == 0) {
        const QString msg = QStringLiteral("Offset 模板制作完成后 SDK 仍报告模板无效: valid=%1/%2, state=%3")
                                .arg(validFrames)
                                .arg(totalFrames)
                                .arg(validityState);
        qWarning() << "[DetectorWorker]" << msg;
        emit offsetTemplateFinished(false, msg);
        return;
    }

    QString reloadErr;
    if (!m_controller->syncInvoke(Cmd_SetCaliSubset, QVariantList{targetSubset}, 5000, reloadErr)) {
        qWarning() << "[DetectorWorker] reload subset after offset generation failed:" << reloadErr;
    }

    readCurrentCorrectOption();
    emit offsetTemplateProgress(totalFrames,
                                totalFrames,
                                QStringLiteral("Offset 模板制作完成"));
    emit offsetTemplateFinished(true,
                                QStringLiteral("Offset 模板制作完成，SDK 已确认当前模板有效。"));
}

void DetectorWorker::onControllerError(const QString& msg)
{
    if (m_acquisitionActive)
        stopPollingInternal(true);

    emit errorOccurred(msg);
}

void DetectorWorker::onControllerEvent(int detectorId,
                                       int eventId,
                                       int eventLevel,
                                       const QString& msg,
                                       int param1,
                                       int param2)
{
    if (m_offsetGenerationRunning &&
        (eventId == Evt_TaskResult_Succeed || eventId == Evt_TaskResult_Failed) &&
        param1 == Cmd_OffsetGeneration) {
        m_offsetGenerationFinished = true;
        m_offsetGenerationSucceeded = (eventId == Evt_TaskResult_Succeed && param2 == Err_OK);
        m_offsetGenerationErrorCode = param2;
    }

    emit detectorEvent(detectorId, eventId, eventLevel, msg, param1, param2);
}

void DetectorWorker::onControllerImage(const QByteArray& image,
                                       int imageSize,
                                       int frameNo,
                                       int width,
                                       int height,
                                       int bytesPerPixel,
                                       qint64 arrivalTimestampMs,
                                       bool singleFrameAcceptedAtArrival)
{
    if (!m_acquisitionActive) {
        qInfo() << "[DetectorWorker] dropped inactive detector frame:"
                << "requestId =" << m_singleRequestId
                << ", frameNo =" << frameNo
                << ", width =" << width
                << ", height =" << height
                << ", delivered =" << m_singleFrameDelivered
                << ", acceptEnabledAtArrival =" << singleFrameAcceptedAtArrival;
        return;
    }

    if (m_acquisitionActive && !m_continuousAcquisition) {
        if (!singleFrameAcceptedAtArrival) {
            ++m_singleWarmupFramesSeen;
            qInfo() << "[DetectorWorker] dropped single warm-up frame:"
                    << "requestId =" << m_singleRequestId
                    << ", frameNo =" << frameNo
                    << ", width =" << width
                    << ", height =" << height
                    << ", warmup =" << m_singleWarmupFramesSeen
                    << "/" << kSingleStableWarmupFrames;

            if (m_singleWarmupFramesSeen >= kSingleStableWarmupFrames) {
                m_singleFrameAcceptEnabled.store(true, std::memory_order_relaxed);
                qInfo() << "[DetectorWorker] stable single acquisition armed:"
                        << "requestId =" << m_singleRequestId
                        << ", next frame will be saved";
            }
            return;
        }

        if (m_singleFrameDelivered) {
            qInfo() << "[DetectorWorker] dropped extra single frame after request delivery:"
                    << "requestId =" << m_singleRequestId
                    << ", frameNo =" << frameNo
                    << ", width =" << width
                    << ", height =" << height;
            return;
        }

        QString invalidReason;
        if (isInvalidSingleFrame(image, width, height, bytesPerPixel, invalidReason)) {
            qWarning() << "[DetectorWorker] dropped invalid single frame:"
                       << "requestId =" << m_singleRequestId
                       << invalidReason
                       << ", frameNo =" << frameNo
                       << ", retry =" << m_singleFrameRetryCount
                       << "/" << kSingleFrameMaxRetries;

            if (m_singleFrameRetryCount < kSingleFrameMaxRetries) {
                ++m_singleFrameRetryCount;

                QString err;
                if (!restartSingleAcquisition(err)) {
                    stopPollingInternal(true);
                    emitError(QString("Single acquisition retry failed after invalid frame: %1; %2")
                                  .arg(invalidReason, err));
                }
                return;
            }

            QString stopErr;
            if (!stopSdkAcquisition(true, stopErr))
                qWarning() << "[DetectorWorker] StopAcq after invalid single frame failed:" << stopErr;

            stopPollingInternal(true);
            emitError(QString("Single acquisition returned invalid frame after retries: %1")
                          .arg(invalidReason));
            return;
        }

        m_singleFrameDelivered = true;
        m_singleFrameAcceptEnabled.store(false, std::memory_order_relaxed);
    }

    if (m_continuousAcquisition) {
        const qint64 expectedPayload = static_cast<qint64>(width) * height * bytesPerPixel;
        if ((m_continuousExpectedWidth > 0 && width != m_continuousExpectedWidth) ||
            (m_continuousExpectedHeight > 0 && height != m_continuousExpectedHeight) ||
            (m_continuousExpectedBytesPerPixel > 0 &&
             bytesPerPixel != m_continuousExpectedBytesPerPixel) ||
            expectedPayload <= 0 || expectedPayload > image.size()) {
            const QString detail = QString("Continuous acquisition frame format mismatch: expected %1x%2, %3 Bpp; got %4x%5, %6 Bpp, payload=%7")
                                       .arg(m_continuousExpectedWidth)
                                       .arg(m_continuousExpectedHeight)
                                       .arg(m_continuousExpectedBytesPerPixel)
                                       .arg(width)
                                       .arg(height)
                                       .arg(bytesPerPixel)
                                       .arg(image.size());
            QString stopErr;
            stopSdkAcquisition(true, stopErr);
            stopPollingInternal(true);
            emitError(detail);
            return;
        }

        if (m_acquisitionPurpose != DetectorAcquisitionPurpose::PreviewOnly &&
            frameNo >= 0 && m_lastContinuousFrameNo >= 0 &&
            frameNo != m_lastContinuousFrameNo + 1) {
            emit continuousFrameGapDetected(m_lastContinuousFrameNo, frameNo);
        }
        if (frameNo >= 0) {
            m_lastContinuousFrameNo = frameNo;
        }

        // 正式连续/联动采集才进入保存或平均队列；环境预览只保留 UI 显示支路。
        if (shouldEmitContinuousFrame(m_acquisitionPurpose)) {
            emit continuousFrameReady(image, imageSize, frameNo, width, height, bytesPerPixel);
        }
    }

    emit imageReady(image,
                    imageSize,
                    frameNo,
                    width,
                    height,
                    bytesPerPixel,
                    arrivalTimestampMs);

    if (m_acquisitionActive && !m_continuousAcquisition) {
        QString err;
        if (!stopSdkAcquisition(true, err)) {
            stopPollingInternal(true);
            emitError(err);
            return;
        }

        stopPollingInternal(true);
    }
}

void DetectorWorker::pollBufferedImages()
{
    if (!m_controller || !m_acquisitionActive)
        return;

    /* 姣忔瓒呮椂灏介噺鎶婂綋鍓嶇紦瀛樹腑鐨勫抚鍏ㄩ儴鍙栧畬锛岄檷浣?UI 棰勮婊炲悗銆?*/
    while (m_acquisitionActive) {
        QString err;
        DetectorController::ImageBufferInfo info;
        if (!m_controller->queryImageBufferInfo(info, err)) {
            stopPollingInternal(true);
            emitError(err);
            return;
        }

        if (info.frameCount <= 0)
            return;

        if (!m_controller->fetchOneImage(info, err)) {
            stopPollingInternal(true);
            emitError(err);
            return;
        }
    }
}

bool DetectorWorker::ensureController(QString& errMsg)
{
    if (m_controller)
        return true;

    errMsg = "Detector is not initialized.";
    return false;
}

bool DetectorWorker::stopSdkAcquisition(bool allowAlreadyStopped, QString& errMsg)
{
    if (!m_controller->stopAcquisition(kInvokeTimeoutMs, allowAlreadyStopped, errMsg))
        return false;

    QThread::msleep(kAcquisitionResetDelayMs);
    return true;
}

bool DetectorWorker::resetSdkTransaction(QString& errMsg)
{
    if (!stopSdkAcquisition(true, errMsg))
        return false;

    if (!m_controller->abortTask(errMsg))
        return false;

    QThread::msleep(kAcquisitionResetDelayMs);
    return true;
}

bool DetectorWorker::switchToCallbackMode(QString& errMsg)
{
    if (!m_controller->useImageBuffer(0, errMsg))
        return false;

    QThread::msleep(kAcquisitionModeSwitchDelayMs);
    return true;
}

void DetectorWorker::clearCallbackImageBufferBestEffort(const char* phase)
{
    QString clearErr;
    if (m_controller->clearImageBuffer(clearErr)) {
        qInfo() << "[DetectorWorker] cleared SDK image buffer in callback mode:"
                << "phase =" << phase;
        return;
    }

    qWarning() << "[DetectorWorker] ClearImageBuf ignored in callback mode:"
               << "phase =" << phase
               << ", error =" << clearErr;
}

bool DetectorWorker::prepareSingleCallbackAttempt(const char* phase,
                                                  int expectedWidth,
                                                  int expectedHeight,
                                                  int expectedBytesPerPixel,
                                                  QString& errMsg)
{
    qInfo() << "[DetectorWorker] preparing single acquisition:"
            << "phase =" << phase
            << ", retry =" << m_singleFrameRetryCount
            << ", expectedWidth =" << expectedWidth
            << ", expectedHeight =" << expectedHeight
            << ", expectedBytesPerPixel =" << expectedBytesPerPixel;

    /* Reset and switch mode before each shot so stale or warm-up frames are less likely to surface. */
    if (!resetSdkTransaction(errMsg))
        return false;

    if (!switchToCallbackMode(errMsg))
        return false;

    clearCallbackImageBufferBestEffort(phase);
    return true;
}

bool DetectorWorker::startSingleStableStream(const char* phase, QString& errMsg)
{
    qInfo() << "[DetectorWorker] starting stable single acquisition:"
            << "phase =" << phase
            << ", requestId =" << m_singleRequestId
            << ", retry =" << m_singleFrameRetryCount
            << ", warmupFrames =" << kSingleStableWarmupFrames
            << ", expected =" << QString("%1x%2, %3 Bpp")
                                   .arg(m_singleExpectedWidth)
                                   .arg(m_singleExpectedHeight)
                                   .arg(m_singleExpectedBytesPerPixel);

    if (!prepareSingleCallbackAttempt(phase,
                                      m_singleExpectedWidth,
                                      m_singleExpectedHeight,
                                      m_singleExpectedBytesPerPixel,
                                      errMsg)) {
        return false;
    }

    m_singleFrameDelivered = false;
    m_singleWarmupFramesSeen = 0;
    m_singleFrameAcceptEnabled.store(kSingleStableWarmupFrames <= 0,
                                     std::memory_order_relaxed);

    auto startSdkContinuous = [this](QString& startErr) {
        return m_controller->invoke(Cmd_StartAcq, QVariantList{}, startErr);
    };

    if (startSdkContinuous(errMsg))
        return true;

    const QString firstStartError = errMsg;
    qWarning() << "[DetectorWorker] stable single StartAcq failed once, resetting and retrying:"
               << "requestId =" << m_singleRequestId
               << ", error =" << firstStartError;

    errMsg.clear();
    if (!resetSdkTransaction(errMsg) ||
        !switchToCallbackMode(errMsg) ||
        !startSdkContinuous(errMsg)) {
        const QString retryError = errMsg.isEmpty() ? firstStartError : errMsg;
        errMsg = QString("%1; retry failed: %2").arg(firstStartError, retryError);
        m_singleFrameAcceptEnabled.store(false, std::memory_order_relaxed);
        return false;
    }

    clearCallbackImageBufferBestEffort(phase);
    m_singleWarmupFramesSeen = 0;
    m_singleFrameAcceptEnabled.store(kSingleStableWarmupFrames <= 0,
                                     std::memory_order_relaxed);
    return true;
}

bool DetectorWorker::restartSingleAcquisition(QString& errMsg)
{
    QThread::msleep(kSingleFrameRetryDelayMs);

    m_singleFrameDelivered = false;
    m_singleFrameAcceptEnabled.store(false, std::memory_order_relaxed);
    m_singleWarmupFramesSeen = 0;
    return startSingleStableStream("retry", errMsg);

}

bool DetectorWorker::isInvalidSingleFrame(const QByteArray& image,
                                          int width,
                                          int height,
                                          int bytesPerPixel,
                                          QString& reason) const
{
    if (width <= 0 || height <= 0 || bytesPerPixel <= 0) {
        reason = QString("invalid metadata: %1x%2, %3 Bpp")
                     .arg(width)
                     .arg(height)
                     .arg(bytesPerPixel);
        return true;
    }

    if ((m_singleExpectedWidth > 0 && width != m_singleExpectedWidth) ||
        (m_singleExpectedHeight > 0 && height != m_singleExpectedHeight) ||
        (m_singleExpectedBytesPerPixel > 0 &&
         bytesPerPixel != m_singleExpectedBytesPerPixel)) {
        reason = QString("unexpected frame format: expected %1x%2, %3 Bpp; got %4x%5, %6 Bpp")
                     .arg(m_singleExpectedWidth)
                     .arg(m_singleExpectedHeight)
                     .arg(m_singleExpectedBytesPerPixel)
                     .arg(width)
                     .arg(height)
                     .arg(bytesPerPixel);
        return true;
    }

    const qint64 pixelCount = static_cast<qint64>(width) * static_cast<qint64>(height);
    const qint64 expectedSize = pixelCount * static_cast<qint64>(bytesPerPixel);
    if (pixelCount <= 0 ||
        expectedSize <= 0 ||
        expectedSize > image.size()) {
        reason = QString("invalid payload size: expected %1 bytes, actual %2 bytes")
                     .arg(expectedSize)
                     .arg(image.size());
        return true;
    }

    if (bytesPerPixel == 1) {
        const auto* src = reinterpret_cast<const uchar*>(image.constData());
        uchar minValue = 255;
        uchar maxValue = 0;

        for (qint64 i = 0; i < pixelCount; ++i) {
            const uchar value = src[i];
            minValue = qMin(minValue, value);
            maxValue = qMax(maxValue, value);
            if (minValue != maxValue)
                return false;
        }

        reason = QString("constant 8-bit frame: value=%1").arg(maxValue);
        return true;
    }

    if (bytesPerPixel == 2) {
        const auto* src = reinterpret_cast<const uchar*>(image.constData());
        quint16 minValue = (std::numeric_limits<quint16>::max)();
        quint16 maxValue = 0;

        for (qint64 i = 0; i < pixelCount; ++i) {
            const qint64 offset = i * 2;
            const quint16 value = static_cast<quint16>(src[offset]) |
                                  (static_cast<quint16>(src[offset + 1]) << 8);
            minValue = qMin(minValue, value);
            maxValue = qMax(maxValue, value);
            if (minValue != maxValue)
                return false;
        }

        reason = QString("constant 16-bit frame: value=%1").arg(maxValue);
        return true;
    }

    return false;
}

bool DetectorWorker::validateOffsetTemplate(QString& errMsg) const
{
    if (!m_controller) {
        errMsg = QStringLiteral("Detector is not initialized; cannot validate Offset template.");
        return false;
    }

    int validityState = 0;
    QString sdkErr;
    if (m_controller->getAttrInt(Attr_OffsetValidityState, validityState, sdkErr) && validityState != 0) {
        return true;
    }

    const QString subset = m_currentCaliSubset.trimmed().isEmpty()
                               ? defaultCaliSubset(m_workDir)
                               : m_currentCaliSubset.trimmed();
    const QDir subsetDir(QDir(m_workDir).filePath(QStringLiteral("Correct/%1").arg(subset)));
    const QFileInfoList offsetFiles = subsetDir.entryInfoList(
        QStringList{
            QStringLiteral("*offset*"),
            QStringLiteral("*Offset*"),
            QStringLiteral("*.of"),
            QStringLiteral("*.off"),
            QStringLiteral("*.offset")
        },
        QDir::Files,
        QDir::Time);

    QString fileHint;
    if (offsetFiles.isEmpty()) {
        fileHint = QStringLiteral("No Offset template file found in %1.").arg(subsetDir.path());
    } else if (offsetFiles.first().size() <= 0) {
        fileHint = QStringLiteral("Offset template file is empty: %1").arg(offsetFiles.first().filePath());
    } else {
        fileHint = QStringLiteral("Found template file %1, but SDK validity state is %2.")
                       .arg(offsetFiles.first().filePath())
                       .arg(validityState);
    }

    if (!sdkErr.isEmpty()) {
        errMsg = QStringLiteral("Offset template is invalid; SDK state read failed: %1. %2 Please generate Offset template first.")
                     .arg(sdkErr, fileHint);
    } else {
        errMsg = QStringLiteral("Offset template is invalid; SDK state=%1. %2 Please generate Offset template first.")
                     .arg(validityState)
                     .arg(fileHint);
    }
    return false;
}

bool DetectorWorker::validateGainTemplate(QString& errMsg) const
{
    if (m_workDir.trimmed().isEmpty())
        return true;

    const QString configPath = QDir(m_workDir).filePath(QStringLiteral("config.ini"));
    QSettings config(configPath, QSettings::IniFormat);
    if (config.value(QStringLiteral("Calibration/Cfg_CaliValidity_Enable"), 1).toInt() == 0)
        return true;

    const int gainAlarmDays = config.value(QStringLiteral("Calibration/Cfg_GainAlarmTime"), 0).toInt();
    const QString subset = m_currentCaliSubset.trimmed().isEmpty()
                               ? defaultCaliSubset(m_workDir)
                               : m_currentCaliSubset.trimmed();
    const QDir subsetDir(QDir(m_workDir).filePath(QStringLiteral("Correct/%1").arg(subset)));
    const QFileInfoList gainFiles = subsetDir.entryInfoList(
        QStringList{QStringLiteral("gain_*.gn"), QStringLiteral("*.gn")},
        QDir::Files,
        QDir::Time);

    if (gainFiles.isEmpty()) {
        errMsg = QStringLiteral("Gain template not found in %1").arg(subsetDir.path());
        return false;
    }

    const QFileInfo gainFile = gainFiles.first();
    if (gainFile.size() <= 0) {
        errMsg = QStringLiteral("Gain template file is empty: %1").arg(gainFile.filePath());
        return false;
    }

    if (gainAlarmDays > 0) {
        constexpr qint64 kSecondsPerDay = 24 * 60 * 60;
        const qint64 ageSeconds = gainFile.lastModified().secsTo(QDateTime::currentDateTime());
        if (ageSeconds > static_cast<qint64>(gainAlarmDays) * kSecondsPerDay) {
            const qint64 ageDays = (ageSeconds + kSecondsPerDay - 1) / kSecondsPerDay;
            errMsg = QStringLiteral("Gain template is expired: %1 (age %2 days, alarm threshold %3 days). Please regenerate Gain template.")
                         .arg(gainFile.filePath())
                         .arg(ageDays)
                         .arg(gainAlarmDays);
            return false;
        }
    }

    return true;
}

bool DetectorWorker::prepareImageBuffer(int expectedWidth,
                                        int expectedHeight,
                                        int expectedBytesPerPixel,
                                        QString& errMsg)
{
    /*
     * 缂撳啿鍖哄ぇ灏忕敱棰勬湡甯у昂瀵告帹瀵硷紝浣嗕粛淇濈暀涓€涓浐瀹氫笅闄愩€?     * 杩欐牱鍗充究 ROI 寰堝皬锛屼篃鑳芥壙鍙楃煭鏃堕棿鍐呯獊鍙戠殑 SDK 鍥炶皟銆?     */
    const quint64 safeWidth = static_cast<quint64>(qMax(expectedWidth, 1));
    const quint64 safeHeight = static_cast<quint64>(qMax(expectedHeight, 1));
    const quint64 safeBytesPerPixel = static_cast<quint64>(qMax(expectedBytesPerPixel, 2));
    const quint64 frameBytes = safeWidth * safeHeight * safeBytesPerPixel;
    const quint64 bufferBytes = qMax(frameBytes * kBufferedFrameCount, kMinImageBufferBytes);

    if (!m_controller->useImageBuffer(bufferBytes, errMsg))
        return false;

    if (!m_controller->clearImageBuffer(errMsg))
        return false;

    return true;
}

void DetectorWorker::stopPollingInternal(bool emitStateChanged)
{
    if (m_imagePollTimer)
        m_imagePollTimer->stop();

    const bool wasActive = m_acquisitionActive || m_continuousAcquisition;
    m_acquisitionActive = false;
    m_continuousAcquisition = false;
    m_acquisitionPurpose = DetectorAcquisitionPurpose::SingleFrame;
    m_singleFrameAcceptEnabled.store(false, std::memory_order_relaxed);
    m_singleWarmupFramesSeen = 0;
    m_lastContinuousFrameNo = -1;
    m_continuousExpectedWidth = 0;
    m_continuousExpectedHeight = 0;
    m_continuousExpectedBytesPerPixel = 2;

    if (emitStateChanged && wasActive)
        emit acquisitionStateChanged(false, false);
}

void DetectorWorker::emitError(const QString& msg)
{
    qWarning() << "[DetectorWorker]" << msg;
    emit errorOccurred(msg);
}
