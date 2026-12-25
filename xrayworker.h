#pragma once

#include <QObject>
#include <QString>
#include <QStringList>
#include <memory>

#include "xraycontroller.h"

/*
 * XRayWorker 是 X 射线源子系统的线程边界对象。
 *
 * 它持有 XRayController，并把以下操作都放在工作线程里执行：
 * 1. 启动/停止厂商控制程序；
 * 2. 建立或断开 TCP 连接。
 *
 * MainWindow 不直接操作 socket 或 QProcess，只通过本 worker 的 slots/signals 交互。
 */
class XRayWorker : public QObject
{
    Q_OBJECT

public:
    explicit XRayWorker(QObject* parent = nullptr);
    ~XRayWorker();

public slots:
    void initialize(const QString& vendorExePath,
                    const QStringList& vendorArgs = {},
                    const QString& workingDirectory = QString(),
                    const QString& host = "127.0.0.1",
                    const quint16& port = 3600);

    void shutdown();

signals:
    void errorOccurred(const QString& message);

    void initialized(bool ok);
    void connectionChanged(bool connected);

private:
    // 先尝试直连端口；失败后再拉起厂商软件并重试连接。
    bool connectWithAutoStart();
    void emitControllerError();
    void cleanupController(bool stopVendorSoftware);

private:
    std::unique_ptr<XRayController> m_controller;
    QString m_vendorExePath;
    QStringList m_vendorArgs;
    QString m_workingDirectory;
    QString m_host = QStringLiteral("127.0.0.1");
    quint16 m_port = 3600;
};
