#include "XRayController.h"

#include <QDebug>
#include <QFileInfo>

XRayController::XRayController()
    : m_process(std::make_unique<QProcess>()),
      m_socket(std::make_unique<QTcpSocket>())
{
    /*
     * 只要厂商 EXE 退出，就把“由本程序启动”的标志清掉。
     * 后续 stopVendorSoftware() 会依赖这个标志判断是否需要主动结束厂商进程。
     */
    QObject::connect(
        m_process.get(),
        qOverload<int, QProcess::ExitStatus>(&QProcess::finished),
        [this](int, QProcess::ExitStatus) {
            m_vendorStartedByUs = false;
        });
}

XRayController::~XRayController()
{
    disconnectFromDevice();
    stopVendorSoftware();
}

void XRayController::setError(const QString& msg)
{
    m_lastError = msg;
    qWarning() << "[XRayController]" << msg;
}

QString XRayController::lastError() const
{
    return m_lastError;
}

bool XRayController::startVendorSoftware(const QString& program,
                                         const QStringList& arguments,
                                         const QString& workingDirectory,
                                         int startTimeoutMs)
{
    /* 某些现场环境必须先启动厂商 EXE，控制端口才会真正开放。 */
    m_lastError.clear();

    const QString trimmedProgram = program.trimmed();
    if (trimmedProgram.isEmpty()) {
        setError(QStringLiteral("厂商软件路径为空"));
        return false;
    }

    const QFileInfo fileInfo(trimmedProgram);
    if (!fileInfo.exists() || !fileInfo.isFile()) {
        setError(QStringLiteral("厂商软件不存在: %1").arg(trimmedProgram));
        return false;
    }

    if (m_process->state() != QProcess::NotRunning) {
        qInfo() << "[XRayController] vendor software already started by this process.";
        return true;
    }

    if (!workingDirectory.isEmpty()) {
        m_process->setWorkingDirectory(workingDirectory);
    } else {
        m_process->setWorkingDirectory(fileInfo.absolutePath());
    }

    m_process->start(trimmedProgram, arguments);

    if (!m_process->waitForStarted(startTimeoutMs)) {
        m_vendorStartedByUs = false;
        setError(QStringLiteral("启动厂商软件失败: %1").arg(m_process->errorString()));
        return false;
    }

    m_vendorStartedByUs = true;
    qInfo() << "[XRayController] vendor software started:" << trimmedProgram;
    return true;
}

void XRayController::stopVendorSoftware(int timeoutMs)
{
    if (!m_process || !m_vendorStartedByUs) {
        return;
    }

    if (m_process->state() == QProcess::NotRunning) {
        m_vendorStartedByUs = false;
        return;
    }

    m_process->terminate();
    if (!m_process->waitForFinished(timeoutMs)) {
        m_process->kill();
        m_process->waitForFinished(1000);
    }

    m_vendorStartedByUs = false;
    qInfo() << "[XRayController] vendor software stopped.";
}

bool XRayController::connectToDevice(const QString& host, quint16 port, int timeoutMs)
{
    /* 传输层就是一条普通 TCP 连接，既可以连本机 EXE，也可以连远端控制端口。 */
    m_lastError.clear();

    if (!m_socket) {
        setError(QStringLiteral("内部 socket 未初始化"));
        return false;
    }

    if (m_socket->state() == QAbstractSocket::ConnectedState) {
        return true;
    }

    m_socket->abort();
    m_socket->connectToHost(host, port);

    if (!m_socket->waitForConnected(timeoutMs)) {
        setError(QStringLiteral("连接光源失败: %1").arg(m_socket->errorString()));
        return false;
    }

    qInfo() << "[XRayController] connected to" << host << port;
    return true;
}

void XRayController::disconnectFromDevice()
{
    if (!m_socket) {
        return;
    }

    if (m_socket->state() != QAbstractSocket::UnconnectedState) {
        m_socket->disconnectFromHost();
        if (m_socket->state() != QAbstractSocket::UnconnectedState) {
            m_socket->waitForDisconnected(1000);
        }
    }

    qInfo() << "[XRayController] disconnected.";
}

bool XRayController::isConnected() const
{
    return m_socket && m_socket->state() == QAbstractSocket::ConnectedState;
}
