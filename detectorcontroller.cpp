#include "detectorcontroller.h"

#include <cstring>
#include <limits>

#include <QDir>
#include <QDateTime>
#include <QDebug>
#include <QMetaType>
#include <QSettings>
#include <QThread>

namespace
{
constexpr int kDetectorConnectTimeoutMs = 30000;
constexpr int kDetectorDisconnectTimeoutMs = 5000;
}

DetectorController::DetectorController()
{
    /*
     * 图像数据通过信号跨线程传给 UI/保存线程，QByteArray 需要注册后才能安全排队传递。
     */
    qRegisterMetaType<QByteArray>("QByteArray");
}

DetectorController::~DetectorController()
{
    shutdown();
}

bool DetectorController::initialize(const QString& workDir, QString& errMsg)
{
    if (m_initialized) {
        qInfo() << "[DetectorController] already initialized";
        return true;
    }

    /* 初始化顺序固定为：打开 SDK 动态库 -> 创建 CDetector -> 绑定回调。 */
    qInfo() << "[DetectorController] initialize, workDir =" << workDir;

    m_sdk = std::make_unique<SDKAPIHelper>();
    int ret = m_sdk->OpenLibrary();
    if (!checkResult(ret, errMsg, "OpenLibrary")) {
        return false;
    }

    m_detector = std::make_unique<CDetector>(m_sdk.get());

    QByteArray workDirBytes = QDir::toNativeSeparators(workDir).toLocal8Bit();
    ret = m_detector->Create(workDirBytes.constData(), this);
    if (!checkResult(ret, errMsg, "Create detector")) {
        m_detector.reset();
        m_sdk->CloseLibrary();
        m_sdk.reset();
        return false;
    }

    m_initialized = true;
    qInfo() << "[DetectorController] detector created successfully, detectorId ="
            << m_detector->DetectorID();

    if (!syncInvoke(Cmd_Connect, QVariantList{}, kDetectorConnectTimeoutMs, errMsg)) {
        qWarning() << "[DetectorController] connect detector hardware failed, cleanup SDK object";
        m_detector->Destroy();
        m_detector.reset();
        m_sdk->CloseLibrary();
        m_sdk.reset();
        m_initialized = false;
        m_connected = false;
        return false;
    }

    m_connected = true;
    qInfo() << "[DetectorController] detector connected successfully";

    QSettings config(QDir(workDir).filePath(QStringLiteral("config.ini")), QSettings::IniFormat);
    const int sdkLogLevel = config.value(QStringLiteral("System/Cfg_LogLevel"), 2).toInt();
    QString logLevelErr;
    if (!syncInvoke(Cmd_SetLogLevel, QVariantList{sdkLogLevel}, 5000, logLevelErr)) {
        qWarning() << "[DetectorController] SetLogLevel failed:" << logLevelErr;
    }

    return true;
}

void DetectorController::shutdown()
{
    if (!m_initialized) {
        return;
    }

    qInfo() << "[DetectorController] shutdown";

    if (m_detector) {
        if (m_connected) {
            QString err;
            if (!syncInvoke(Cmd_Disconnect, QVariantList{}, kDetectorDisconnectTimeoutMs, err)) {
                qWarning() << "[DetectorController] disconnect detector failed before destroy:" << err;
            }
            m_connected = false;
        }
        m_detector->Destroy();
        // Destroy 返回后厂商网络线程仍可能有迟到回调。此时全局映射已经摘除，
        // 短暂排空可避免紧接着创建的新实例复用 detectorId 时接到旧事件。
        QThread::msleep(250);
        m_detector.reset();
    }

    if (m_sdk) {
        m_sdk->CloseLibrary();
        m_sdk.reset();
    }

    m_initialized = false;
    m_connected = false;
}

bool DetectorController::scanOnce(const QString& ip, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    QByteArray ipBytes = ip.toLocal8Bit();
    int ret = m_detector->ScanOnce(ipBytes.constData());
    return checkResult(ret, errMsg, "ScanOnce");
}

bool DetectorController::detectorIsConnected()
{
    return m_initialized and m_connected;
}

bool DetectorController::setAttrInt(int attrId, int value, QString& errMsg)
{
    /*
     * SetAttr/GetAttr 是 SDK 最常用的低层接口。
     * Controller 只负责类型匹配和错误包装，具体 attrId 含义参考厂家 IRayAttrDef.h。
     */
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    int ret = m_detector->SetAttr(attrId, value);
    return checkResult(ret, errMsg, QString("SetAttr(int), attr=%1").arg(attrId));
}

bool DetectorController::setAttrFloat(int attrId, float value, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    int ret = m_detector->SetAttr(attrId, value);
    return checkResult(ret, errMsg, QString("SetAttr(float), attr=%1").arg(attrId));
}

bool DetectorController::setAttrStr(int attrId, const QString& value, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    QByteArray bytes = value.toLocal8Bit();
    int ret = m_detector->SetAttr(attrId, bytes.constData());
    return checkResult(ret, errMsg, QString("SetAttr(string), attr=%1").arg(attrId));
}

bool DetectorController::getAttrInt(int attrId, int& value, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    int ret = m_detector->GetAttr(attrId, value);
    return checkResult(ret, errMsg, QString("GetAttr(int), attr=%1").arg(attrId));
}

bool DetectorController::getAttrFloat(int attrId, float& value, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    int ret = m_detector->GetAttr(attrId, value);
    return checkResult(ret, errMsg, QString("GetAttr(float), attr=%1").arg(attrId));
}

bool DetectorController::getAttrStr(int attrId, QString& value, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    std::string tmp;
    int ret = m_detector->GetAttr(attrId, tmp);
    if (!checkResult(ret, errMsg, QString("GetAttr(string), attr=%1").arg(attrId))) {
        return false;
    }

    value = QString::fromStdString(tmp);
    return true;
}

bool DetectorController::invoke(int cmdId, const QVariantList& args, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    /*
     * 应用层用 QVariantList 表示命令参数，这里统一降成 SDK 的 IRayCmdObject。
     * 这样 UI/Worker 不需要包含厂家参数对象，也便于通过 Qt queued connection 跨线程调用。
     */
    std::vector<IRayCmdObject> cmdArgs;
    cmdArgs.reserve(args.size());

    for (const QVariant& v : args) {
        switch (v.typeId()) {
        case QMetaType::Int:
        case QMetaType::UInt:
        case QMetaType::LongLong:
        case QMetaType::ULongLong:
        case QMetaType::Bool:
            cmdArgs.emplace_back(v.toInt());
            break;

        case QMetaType::Float:
        case QMetaType::Double:
            cmdArgs.emplace_back(v.toDouble());
            break;

        case QMetaType::QString:
        case QMetaType::QByteArray:
            cmdArgs.emplace_back(v.toString().toStdString());
            break;

        default:
            errMsg = QString("Invoke, cmd=%1 failed: unsupported QVariant type (%2)")
                         .arg(cmdId)
                         .arg(QString::fromLatin1(v.typeName() ? v.typeName() : "unknown"));
            return false;
        }
    }

    /*
     * 厂家 SDK 的 Invoke 是重载函数，不接受参数数组。
     * 这里用 switch 显式分发到 0~8 个参数版本，后续新增命令时不用重复写转换代码。
     */
    int ret = Err_InvalidParamValue;

    switch (cmdArgs.size()) {
    case 0: ret = m_detector->Invoke(cmdId); break;
    case 1: ret = m_detector->Invoke(cmdId, cmdArgs[0]); break;
    case 2: ret = m_detector->Invoke(cmdId, cmdArgs[0], cmdArgs[1]); break;
    case 3: ret = m_detector->Invoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2]); break;
    case 4: ret = m_detector->Invoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3]); break;
    case 5: ret = m_detector->Invoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], cmdArgs[4]); break;
    case 6: ret = m_detector->Invoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], cmdArgs[4], cmdArgs[5]); break;
    case 7: ret = m_detector->Invoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], cmdArgs[4], cmdArgs[5], cmdArgs[6]); break;
    case 8: ret = m_detector->Invoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], cmdArgs[4], cmdArgs[5], cmdArgs[6], cmdArgs[7]); break;
    default:
        errMsg = QString("Invoke, cmd=%1 failed: too many parameters (%2), max supported = 8")
                     .arg(cmdId)
                     .arg(cmdArgs.size());
        return false;
    }

    if (ret == Err_OK || ret == Err_TaskPending) {
        qDebug() << "[DetectorController] Invoke accepted, cmd =" << cmdId
                << ", ret =" << ret
                << ", argCount =" << args.size();
        return true;
    }

    errMsg = QString("Invoke, cmd=%1 failed: %2").arg(cmdId).arg(fpdErrorToString(ret));
    qWarning() << "[DetectorController]" << errMsg;
    return false;
}

bool DetectorController::syncInvoke(int cmdId, const QVariantList& args, int timeoutMs, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    if (timeoutMs < 0) {
        errMsg = QString("SyncInvoke, cmd=%1 failed: invalid timeout %2")
        .arg(cmdId)
            .arg(timeoutMs);
        return false;
    }

    /*
     * SyncInvoke 与 Invoke 共用同一套参数降级逻辑，只是最终调用的 SDK API 不同。
     * 同步命令适合“设置后必须确认完成”的流程，例如切换校正选项、开始/停止采集。
     */
    std::vector<IRayCmdObject> cmdArgs;
    cmdArgs.reserve(args.size());

    for (const QVariant& v : args) {
        switch (v.typeId()) {
        case QMetaType::Int:
        case QMetaType::UInt:
        case QMetaType::LongLong:
        case QMetaType::ULongLong:
        case QMetaType::Bool:
            cmdArgs.emplace_back(v.toInt());
            break;

        case QMetaType::Float:
        case QMetaType::Double:
            cmdArgs.emplace_back(v.toDouble());
            break;

        case QMetaType::QString:
        case QMetaType::QByteArray:
            cmdArgs.emplace_back(v.toString().toStdString());
            break;

        default:
            errMsg = QString("SyncInvoke, cmd=%1 failed: unsupported QVariant type (%2)")
                         .arg(cmdId)
                         .arg(QString::fromLatin1(v.typeName() ? v.typeName() : "unknown"));
            return false;
        }
    }

    int ret = Err_InvalidParamValue;

    switch (cmdArgs.size()) {
    case 0: ret = m_detector->SyncInvoke(cmdId, timeoutMs); break;
    case 1: ret = m_detector->SyncInvoke(cmdId, cmdArgs[0], timeoutMs); break;
    case 2: ret = m_detector->SyncInvoke(cmdId, cmdArgs[0], cmdArgs[1], timeoutMs); break;
    case 3: ret = m_detector->SyncInvoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], timeoutMs); break;
    case 4: ret = m_detector->SyncInvoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], timeoutMs); break;
    case 5: ret = m_detector->SyncInvoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], cmdArgs[4], timeoutMs); break;
    case 6: ret = m_detector->SyncInvoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], cmdArgs[4], cmdArgs[5], timeoutMs); break;
    case 7: ret = m_detector->SyncInvoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], cmdArgs[4], cmdArgs[5], cmdArgs[6], timeoutMs); break;
    case 8: ret = m_detector->SyncInvoke(cmdId, cmdArgs[0], cmdArgs[1], cmdArgs[2], cmdArgs[3], cmdArgs[4], cmdArgs[5], cmdArgs[6], cmdArgs[7], timeoutMs); break;
    default:
        errMsg = QString("SyncInvoke, cmd=%1 failed: too many parameters (%2), max supported = 8")
                     .arg(cmdId)
                     .arg(cmdArgs.size());
        return false;
    }

    return checkResult(ret, errMsg, QString("SyncInvoke, cmd=%1").arg(cmdId));
}

bool DetectorController::stopAcquisition(int timeoutMs, bool allowAlreadyStopped, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    if (timeoutMs < 0) {
        errMsg = QString("StopAcq failed: invalid timeout %1").arg(timeoutMs);
        return false;
    }

    const int ret = m_detector->SyncInvoke(Cmd_StopAcq, timeoutMs);
    if (allowAlreadyStopped && ret == Err_StateErr) {
        qInfo() << "[DetectorController] StopAcq no-op: acquisition is already stopped";
        errMsg.clear();
        return true;
    }

    return checkResult(ret, errMsg, QString("SyncInvoke, cmd=%1").arg(Cmd_StopAcq));
}

bool DetectorController::abortTask(QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    const int ret = m_detector->Abort();
    if (ret == Err_NotImplemented) {
        /*
         * E4 SDK returns 7 when Abort is called while no task is running,
         * even though its own log reports "No task is running." Treat that
         * as a successful reset before switching acquisition modes.
         */
        qInfo() << "[DetectorController] Abort no-op: no task is running";
        errMsg.clear();
        return true;
    }

    return checkResult(ret, errMsg, "Abort");
}

bool DetectorController::useImageBuffer(quint64 bufSizeBytes, QString& errMsg)
{
    /*
     * SDK 的图像缓冲区由应用侧显式申请。
     * 采集前必须先 UseImageBuf，再 ClearImageBuf，否则可能读到旧帧或因缓存不足丢帧。
     */
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    int ret = m_detector->UseImageBuf(static_cast<unsigned long long>(bufSizeBytes));
    return checkResult(ret, errMsg, "UseImageBuf");
}

bool DetectorController::clearImageBuffer(QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    int ret = m_detector->ClearImageBuf();
    return checkResult(ret, errMsg, "ClearImageBuf");
}

bool DetectorController::queryImageBufferInfo(ImageBufferInfo& info, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    if (!m_sdk || !m_sdk->IsOpened() || !m_sdk->m_pFnQueryImageBuf) {
        errMsg = "Detector SDK image buffer interface is unavailable.";
        return false;
    }

    /* 每次都重新查询缓冲区快照，避免沿用上一帧过时的宽高和队列数量。 */
    info = ImageBufferInfo{};

    int ret = m_sdk->m_pFnQueryImageBuf(
        m_detector->DetectorID(),
        &info.frameCount,
        &info.height,
        &info.width,
        &info.bytesPerPixel,
        &info.propListMemSize);

    if (ret == Err_ImageBufferEmpty) {
        return true;
    }

    if (!checkResult(ret, errMsg, "QueryImageBuf")) {
        return false;
    }

    if (info.frameCount <= 0)
        return true;

    if (info.width <= 0 || info.height <= 0 || info.bytesPerPixel <= 0) {
        errMsg = QString("Detector returned invalid image metadata: %1x%2, %3 Bpp")
                     .arg(info.width)
                     .arg(info.height)
                     .arg(info.bytesPerPixel);
        return false;
    }

    info.imageSize = info.width * info.height * info.bytesPerPixel;
    return true;
}

bool DetectorController::fetchOneImage(const ImageBufferInfo& info, QString& errMsg)
{
    if (!m_detector) {
        errMsg = "Detector is not initialized.";
        return false;
    }

    if (info.imageSize <= 0 || info.propListMemSize < 0) {
        errMsg = "Invalid image buffer info.";
        return false;
    }

    /* SDK 通过调用方提供的连续内存返回一帧，这里先准备好同尺寸 QByteArray。 */
    QByteArray image;
    image.resize(info.imageSize);

    int frameNo = -1;
    int ret = m_detector->GetImageFromBuf(image.data(), info.imageSize, info.propListMemSize, frameNo);
    if (!checkResult(ret, errMsg, "GetImageFromBuf")) {
        return false;
    }

    qDebug() << "[DetectorController] fetched one image:"
            << "frameCount =" << info.frameCount
            << ", frameNo =" << frameNo
            << ", imageSize =" << info.imageSize
            << ", width =" << info.width
            << ", height =" << info.height
            << ", bytesPerPixel =" << info.bytesPerPixel
            << ", propListMemSize =" << info.propListMemSize;

    if (m_imageCallback) {
        m_imageCallback(image,
                        info.imageSize,
                        frameNo,
                        info.width,
                        info.height,
                        info.bytesPerPixel,
                        QDateTime::currentMSecsSinceEpoch());
    }

    return true;
}

void DetectorController::setErrorCallback(ErrorCallback cb)
{
    m_errorCallback = std::move(cb);
}

void DetectorController::setEventCallback(EventCallback cb)
{
    m_eventCallback = std::move(cb);
}

void DetectorController::setImageCallback(ImageCallback cb)
{
    m_imageCallback = std::move(cb);
}

bool DetectorController::isInitialized() const
{
    return m_initialized;
}

bool DetectorController::isConnected() const
{
    return m_connected;
}

void DetectorController::UserCallbackHandler(int nDetectorID,
                                             int nEventID,
                                             int nEventLevel,
                                             const char* pszMsg,
                                             int nParam1,
                                             int nParam2,
                                             int nPtrParamLen,
                                             void* pParam)
{
    Q_UNUSED(nPtrParamLen);

    /* SDK 回调可能来自非 Qt 线程，这里只做轻量解码和转发，不直接碰 UI。 */
    const QString msg = pszMsg ? QString::fromLocal8Bit(pszMsg) : QString();

    if (nEventID != Evt_Image && nEventID != Evt_Prev_Image) {
        qDebug() << "[DetectorController] SDK callback:"
                 << "detectorId =" << nDetectorID
                 << ", eventId =" << nEventID
                 << ", eventLevel =" << nEventLevel
                 << ", msg =" << msg
                 << ", param1 =" << nParam1
                 << ", param2 =" << nParam2;
    }

    if ((nEventID == Evt_Image || nEventID == Evt_Prev_Image) && pParam && m_imageCallback) {
        const qint64 arrivalTimestampMs = QDateTime::currentMSecsSinceEpoch();
        const auto* sdkImage = static_cast<const IRayImage*>(pParam);
        const int width = sdkImage->nWidth;
        const int height = sdkImage->nHeight;
        const int bytesPerPixel = sdkImage->nBytesPerPixel;
        const qint64 imageSize64 = static_cast<qint64>(width) *
                                   static_cast<qint64>(height) *
                                   static_cast<qint64>(bytesPerPixel);

        if (width > 0 && height > 0 && bytesPerPixel > 0 &&
            imageSize64 > 0 && imageSize64 <= (std::numeric_limits<int>::max)() &&
            sdkImage->pData) {
            const int imageSize = static_cast<int>(imageSize64);
            QByteArray image;
            image.resize(imageSize);
            std::memcpy(image.data(), sdkImage->pData, static_cast<size_t>(imageSize));

            const int frameNo = m_detector
                                    ? m_detector->GetImagePropertyInt(
                                          const_cast<IRayVariantMap*>(&sdkImage->propList),
                                          Enm_ImageTag_FrameNo)
                                    : -1;

            m_imageCallback(image,
                            imageSize,
                            frameNo,
                            width,
                            height,
                            bytesPerPixel,
                            arrivalTimestampMs);
        } else if (m_errorCallback) {
            m_errorCallback(QString("Detector callback image is invalid: %1x%2, %3 Bpp")
                                .arg(width)
                                .arg(height)
                                .arg(bytesPerPixel));
        }
    }

    if (m_eventCallback) {
        m_eventCallback(nDetectorID, nEventID, nEventLevel, msg, nParam1, nParam2);
    }

    if (nEventLevel < 0 && m_errorCallback) {
        m_errorCallback(QString("Detector callback error: event=%1, level=%2, msg=%3")
                            .arg(nEventID)
                            .arg(nEventLevel)
                            .arg(msg));
    }
}

QString DetectorController::fpdErrorToString(int code) const
{
    QString detail;
    switch (code) {
    case Err_OK:
        detail = QStringLiteral("Err_OK");
        break;
    case Err_TaskPending:
        detail = QStringLiteral("Err_TaskPending");
        break;
    case Err_StateErr:
        detail = QStringLiteral("Err_StateErr: SDK state error");
        break;
    case Err_LoadDllFailed:
        detail = QStringLiteral("Err_LoadDllFailed: SDK DLL 加载失败");
        break;
    case Err_ConfigFileNotExist:
        detail = QStringLiteral("Err_ConfigFileNotExist: 工作目录配置文件缺失");
        break;
    case Err_TemplateFileNotExist:
        detail = QStringLiteral("Err_TemplateFileNotExist: 校正模板不存在或已过期");
        break;
    case Err_InvalidParamValue:
        detail = QStringLiteral("Err_InvalidParamValue: 参数值非法");
        break;
    case Err_PreCondition:
        detail = QStringLiteral("Err_PreCondition: 前置条件不满足");
        break;
    case Err_TaskTimeOut:
        detail = QStringLiteral("Err_TaskTimeOut: 命令等待超时");
        break;
    case Err_DetectorRespTimeout:
        detail = QStringLiteral("Err_DetectorRespTimeout: 探测器响应超时");
        break;
    case Err_ImgChBreak:
        detail = QStringLiteral("Err_ImgChBreak: 图像通道断开");
        break;
    case Err_GeneralSocketErr:
        detail = QStringLiteral("Err_GeneralSocketErr: 网络 Socket 错误");
        break;
    case Err_CommDeviceNotFound:
        detail = QStringLiteral("Err_CommDeviceNotFound: 通信设备未找到");
        break;
    case Err_CommDeviceOccupied:
        detail = QStringLiteral("Err_CommDeviceOccupied: 通信设备被占用");
        break;
    case Err_ClientIPNotMatch:
        detail = QStringLiteral("Err_ClientIPNotMatch: 本机 IP 与配置不匹配");
        break;
    case Err_NotInSameNetworkSegment:
        detail = QStringLiteral("Err_NotInSameNetworkSegment: 不在同一网段");
        break;
    case Err_FPD_Busy:
        detail = QStringLiteral("Err_FPD_Busy: 探测器忙");
        break;
    case Err_FPD_CmdExecuteTimeout:
        detail = QStringLiteral("Err_FPD_CmdExecuteTimeout: 探测器命令执行超时");
        break;
    case Err_FPD_NotSupportInCurrMode:
        detail = QStringLiteral("Err_FPD_NotSupportInCurrMode: 当前模式不支持");
        break;
    default:
        break;
    }

    if (detail.isEmpty()) {
        return QString("FPD error code = %1").arg(code);
    }
    return QString("FPD error code = %1 (%2)").arg(code).arg(detail);
}

bool DetectorController::checkResult(int ret, QString& errMsg, const QString& action) const
{
    if (ret == Err_OK) {
        qInfo() << "[DetectorController]" << action << "success";
        return true;
    }

    errMsg = QString("%1 failed: %2").arg(action, fpdErrorToString(ret));
    qWarning() << "[DetectorController]" << errMsg;
    return false;
}
