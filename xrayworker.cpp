#include "XRayWorker.h"

#include <QDebug>
#include <QThread>

namespace
{
constexpr int kInitialConnectTimeoutMs = 2000;
constexpr int kRetryConnectTimeoutMs = 1500;
constexpr int kRetryDelayMs = 1000;
constexpr int kFirstRetryDelayMs = 2500;
constexpr int kConnectRetryCount = 20;
}

XRayWorker::XRayWorker(QObject* parent)
    : QObject(parent),
      m_controller(nullptr)
{
}

XRayWorker::~XRayWorker()
{
    cleanupController(true);
}

void XRayWorker::emitControllerError()
{
    if (!m_controller) {
        emit errorOccurred(QStringLiteral("XRayController 未初始化"));
        return;
    }

    const QString error = m_controller->lastError();
    if (!error.isEmpty()) {
        emit errorOccurred(error);
    }
}

void XRayWorker::cleanupController(bool stopVendorSoftware)
{
    /*
     * 控制器清理顺序固定：
     * 先断 TCP，再按需停厂商 EXE，最后销毁控制器对象。
     */
    if (!m_controller) {
        return;
    }

    if (m_controller->isConnected()) {
        m_controller->disconnectFromDevice();
    }

    if (stopVendorSoftware) {
        m_controller->stopVendorSoftware();
    }

    m_controller.reset();
}

bool XRayWorker::connectWithAutoStart()
{
    if (!m_controller) {
        return false;
    }

    /* 先走直连快路径；只有端口不可达时，才尝试拉起厂商软件。 */
    if (m_controller->connectToDevice(m_host, m_port, kInitialConnectTimeoutMs)) {
        return true;
    }

    const QString trimmedExePath = m_vendorExePath.trimmed();
    if (trimmedExePath.isEmpty()) {
        return false;
    }

    if (!m_controller->startVendorSoftware(trimmedExePath, m_vendorArgs, m_workingDirectory)) {
        return false;
    }

    /* 厂商进程启动后通常要等一小段时间，控制端口才会开始监听。 */
    for (int attempt = 0; attempt < kConnectRetryCount; ++attempt) {
        QThread::msleep(attempt == 0 ? kFirstRetryDelayMs : kRetryDelayMs);
        if (m_controller->connectToDevice(m_host, m_port, kRetryConnectTimeoutMs)) {
            return true;
        }
    }

    return false;
}

void XRayWorker::initialize(const QString& vendorExePath,
                            const QStringList& vendorArgs,
                            const QString& workingDirectory,
                            const QString& host,
                            const quint16& port)
{
    /* 每次重连都从干净状态重新建控制器，避免沿用上一轮 socket/process 残留。 */
    m_vendorExePath = vendorExePath;
    m_vendorArgs = vendorArgs;
    m_workingDirectory = workingDirectory;
    m_host = host;
    m_port = port;

    cleanupController(true);
    m_controller = std::make_unique<XRayController>();

    if (!connectWithAutoStart()) {
        emitControllerError();
        cleanupController(true);
        emit connectionChanged(false);
        emit initialized(false);
        return;
    }

    emit connectionChanged(true);
    emit initialized(true);
}

void XRayWorker::shutdown()
{
    // 只释放通信链路和由本程序启动的厂商进程，不发送任何光源控制指令。
    cleanupController(true);
    emit connectionChanged(false);
}
