#pragma once

#include <QProcess>
#include <QString>
#include <QTcpSocket>

#include <memory>

/*
 * XRayController 封装 X 射线源厂商软件进程和 TCP 连接。
 * 它负责：
 * 1. 启停厂商 EXE；
 * 2. 维护与厂商软件端口的 TCP 连接。
 *
 * 管电压、管电流、开关光及状态查看完全由厂商软件负责；本类不组装或发送控制帧。
 * 线程上由 XRayWorker 独占使用，MainWindow 不直接接触 socket/process。
 */
class XRayController
{
public:
    XRayController();
    ~XRayController();

    bool startVendorSoftware(const QString& program,
                             const QStringList& arguments = {},
                             const QString& workingDirectory = QString(),
                             int startTimeoutMs = 5000);

    void stopVendorSoftware(int timeoutMs = 3000);

    bool connectToDevice(const QString& host = "127.0.0.1",
                         quint16 port = 3600,
                         int timeoutMs = 3000);

    void disconnectFromDevice();

    bool isConnected() const;

    QString lastError() const;

private:
    void setError(const QString& msg);

private:
    std::unique_ptr<QProcess> m_process;
    std::unique_ptr<QTcpSocket> m_socket;

    bool m_vendorStartedByUs = false;
    QString m_lastError;
};
