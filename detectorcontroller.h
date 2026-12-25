#pragma once

#include <functional>
#include <memory>
#include <string>

#include <QString>
#include <QByteArray>
#include <QVariantList>

#include "detector.h"

/*
 * DetectorController 是 iRay 探测器 SDK 的薄封装层。
 *
 * 它只做“SDK 适配”，不做 UI，也不做线程切换：
 * 1. 加载/释放厂商动态库；
 * 2. 创建/销毁 CDetector 对象；
 * 3. 把 Qt 类型转换为 SDK 的 IRayCmdParam/Attr 参数；
 * 4. 封装属性读写、命令调用、图像缓存读取；
 * 5. 接收 SDK 回调并转发给 DetectorWorker。
 *
 * 线程边界：
 * DetectorController 由 DetectorWorker 独占持有，并运行在探测器工作线程中。
 * MainWindow 只能通过 DetectorWorker 的信号/槽间接访问它。
 */
class DetectorController : public iSDKCallback
{
public:
    // SDK 图像缓存当前可读状态的快照。
    // fetchOneImage() 会依据这些字段分配目标缓冲区并取出一帧。
    struct ImageBufferInfo
    {
        int frameCount = 0;
        int width = 0;
        int height = 0;
        int bytesPerPixel = 0;
        int imageSize = 0;
        int propListMemSize = 0;
    };

    using ErrorCallback = std::function<void(const QString&)>;
    using EventCallback = std::function<void(int detectorId,
                                             int eventId,
                                             int eventLevel,
                                             const QString& msg,
                                             int param1,
                                             int param2)>;
    using ImageCallback = std::function<void(const QByteArray& image,
                                              int imageSize,
                                              int frameNo,
                                              int width,
                                              int height,
                                              int bytesPerPixel,
                                              qint64 arrivalTimestampMs)>;

    DetectorController();
    ~DetectorController();

    // 初始化 SDK，并在给定工作目录下创建探测器对象。
    // workDir 必须包含厂商要求的配置文件，例如 DynamicApplicationMode.ini。
    bool initialize(const QString& workDir, QString& errMsg);
    // 释放探测器对象和动态库句柄。重复调用应保持安全。
    void shutdown();

    bool scanOnce(const QString& ip, QString& errMsg);
    bool detectorIsConnected();

    bool setAttrInt(int attrId, int value, QString& errMsg);
    bool setAttrFloat(int attrId, float value, QString& errMsg);
    bool setAttrStr(int attrId, const QString& value, QString& errMsg);

    bool getAttrInt(int attrId, int& value, QString& errMsg);
    bool getAttrFloat(int attrId, float& value, QString& errMsg);
    bool getAttrStr(int attrId, QString& value, QString& errMsg);

    bool invoke(int cmdId, const QVariantList& args, QString& errMsg);
    bool syncInvoke(int cmdId, const QVariantList& args, int timeoutMs, QString& errMsg);
    bool stopAcquisition(int timeoutMs, bool allowAlreadyStopped, QString& errMsg);
    bool abortTask(QString& errMsg);

    bool useImageBuffer(quint64 bufSizeBytes, QString& errMsg);
    bool clearImageBuffer(QString& errMsg);
    bool queryImageBufferInfo(ImageBufferInfo& info, QString& errMsg);
    bool fetchOneImage(const ImageBufferInfo& info, QString& errMsg);

    void setErrorCallback(ErrorCallback cb);
    void setEventCallback(EventCallback cb);
    void setImageCallback(ImageCallback cb);

    bool isInitialized() const;
    bool isConnected() const;

    // SDK 原始回调统一先落到这里，再转发给上层回调。
    // 注意：回调发生在哪个线程由 SDK 决定，所以不要在这里直接操作 UI。
    void UserCallbackHandler(int nDetectorID,
                             int nEventID,
                             int nEventLevel,
                             const char* pszMsg,
                             int nParam1,
                             int nParam2,
                             int nPtrParamLen,
                             void* pParam) override;

private:
    // 把 SDK 返回码包装成统一的日志/错误信息。
    QString fpdErrorToString(int code) const;
    bool checkResult(int ret, QString& errMsg, const QString& action) const;

private:
    std::unique_ptr<SDKAPIHelper> m_sdk;
    std::unique_ptr<CDetector> m_detector;

    bool m_initialized = false;
    bool m_connected = false;

    ErrorCallback m_errorCallback;
    EventCallback m_eventCallback;
    ImageCallback m_imageCallback;
};
