#ifndef LOGGER_H
#define LOGGER_H

#include <QString>
#include <QtGlobal>

class Logger
{
public:
    struct Options
    {
        QtMsgType minimumFileLevel = QtInfoMsg;
        qint64 maxFileBytes = 50LL * 1024LL * 1024LL;
        int maxBackupFiles = 5;
    };

    /*
     * 初始化全局 Qt 日志处理器。
     *
     * 调用后 qDebug/qInfo/qWarning/qCritical 等输出会统一写入 logFilePath；
     * alsoPrintToStderr 为 true 时仍然同步输出到控制台，便于开发调试。
     * minLevel 过滤低于指定等级的日志（默认 QtInfoMsg，即 DEBUG 不写文件）。
     *
     * 约定：程序入口处调用一次即可，重复初始化会先关闭旧文件再绑定新文件。
     */
    static bool init(const QString& logFilePath, bool alsoPrintToStderr = true);
    static bool init(const QString& logFilePath, bool alsoPrintToStderr, QtMsgType minLevel);
    static bool init(const QString& logFilePath,
                     bool alsoPrintToStderr,
                     const Options& options);

    /*
     * 主动恢复 Qt 默认日志处理器并关闭日志文件。
     * 正常退出时可以不手动调用，但在单元测试或需要切换日志文件时很有用。
     */
    static void shutdown();
};

#endif // LOGGER_H
