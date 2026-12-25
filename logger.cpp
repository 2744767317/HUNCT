#include "logger.h"

#include <QFile>
#include <QFileInfo>
#include <QTextStream>
#include <QDateTime>
#include <QDir>
#include <QMutex>
#include <QMutexLocker>
#include <QThread>
#include <QCoreApplication>
#include <QtGlobal>

namespace {

QFile*        g_file = nullptr;
QTextStream*  g_stream = nullptr;
QMutex        g_mutex;
bool          g_alsoStderr = true;
Logger::Options g_options;

static inline const char* levelToString(QtMsgType type)
{
    switch (type) {
    case QtDebugMsg:    return "DEBUG";
#if (QT_VERSION >= QT_VERSION_CHECK(5, 5, 0))
    case QtInfoMsg:     return "INFO";
#endif
    case QtWarningMsg:  return "WARN";
    case QtCriticalMsg: return "ERROR";
    case QtFatalMsg:    return "FATAL";
    default:            return "LOG";
    }
}

static inline int severityRank(QtMsgType type)
{
    switch (type) {
    case QtDebugMsg:    return 0;
#if (QT_VERSION >= QT_VERSION_CHECK(5, 5, 0))
    case QtInfoMsg:     return 1;
#endif
    case QtWarningMsg:  return 2;
    case QtCriticalMsg: return 3;
    case QtFatalMsg:    return 4;
    default:            return 1;
    }
}

static void messageHandler(QtMsgType type, const QMessageLogContext& ctx, const QString& msg)
{
    if (severityRank(type) < severityRank(g_options.minimumFileLevel)) {
        if (g_alsoStderr && type == QtDebugMsg) {
            // stderr 仍然输出，方便开发时 IDE 里查看。
            fprintf(stderr, "[DEBUG] %s\n", msg.toLocal8Bit().constData());
            fflush(stderr);
        }
        return;
    }

    /*
     * Qt 的全局日志回调。
     * 任何线程里的 qDebug/qInfo/qWarning 都会进入这里，所以写文件必须加锁。
     */
    // 时间戳使用本地时间，便于和设备日志、采集文件时间对照。
    const QString ts = QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss.zzz");
    const quintptr tid = reinterpret_cast<quintptr>(QThread::currentThreadId());

    // ctx.file/ctx.function 取决于编译选项和调用方式，发布环境里可能为空。
    const char* file = ctx.file ? ctx.file : "";
    const char* func = ctx.function ? ctx.function : "";
    const int line = ctx.line;

    // 单行日志包含时间、级别、线程号、源文件位置和原始消息，方便排查多线程流程。
    QString lineStr = QString("[%1] [%2] [T%3] %4:%5 (%6) - %7")
                          .arg(ts)
                          .arg(levelToString(type))
                          .arg(QString::number(tid, 16))
                          .arg(QString::fromUtf8(file))
                          .arg(line)
                          .arg(QString::fromUtf8(func))
                          .arg(msg);

    // qFatal 结束行更清晰
    lineStr.append('\n');

    {
        QMutexLocker locker(&g_mutex);

        if (g_stream && severityRank(type) >= severityRank(g_options.minimumFileLevel)) {
            (*g_stream) << lineStr;
            /*
             * 采集/重建异常时程序可能被直接关闭，实时 flush 能最大化保留现场日志。
             * 代价是日志频繁时略慢，但本项目日志量可接受。
             */
            g_stream->flush();
            if (g_file) g_file->flush();
        }
    }

    // 同步输出到 stderr（可选），开发时能在 IDE/控制台立即看到同样内容。
    if (g_alsoStderr) {
#if (QT_VERSION >= QT_VERSION_CHECK(5, 4, 0))
        fprintf(stderr, "%s", lineStr.toLocal8Bit().constData());
#else
        fprintf(stderr, "%s", lineStr.toUtf8().constData());
#endif
        fflush(stderr);
    }

    // QtFatalMsg 必须终止
    if (type == QtFatalMsg) {
        abort();
    }
}

void closeLogFile()
{
    if (g_stream) { g_stream->flush(); delete g_stream; g_stream = nullptr; }
    if (g_file)   { g_file->flush(); g_file->close(); delete g_file; g_file = nullptr; }
}

bool rotateLogFileIfNeeded(const QString& logFilePath, const Logger::Options& options)
{
    if (options.maxFileBytes <= 0 || options.maxBackupFiles <= 0) {
        return true;
    }

    QFileInfo currentInfo(logFilePath);
    if (!currentInfo.exists() || currentInfo.size() < options.maxFileBytes) {
        return true;
    }

    const QString oldestBackup = QStringLiteral("%1.%2").arg(logFilePath).arg(options.maxBackupFiles);
    if (QFile::exists(oldestBackup) && !QFile::remove(oldestBackup)) {
        return false;
    }

    for (int i = options.maxBackupFiles - 1; i >= 1; --i) {
        const QString src = QStringLiteral("%1.%2").arg(logFilePath).arg(i);
        const QString dst = QStringLiteral("%1.%2").arg(logFilePath).arg(i + 1);
        if (QFile::exists(src) && !QFile::rename(src, dst)) {
            return false;
        }
    }

    const QString firstBackup = QStringLiteral("%1.1").arg(logFilePath);
    return QFile::rename(logFilePath, firstBackup);
}

} // namespace

bool Logger::init(const QString& logFilePath, bool alsoPrintToStderr)
{
    Options options;
    return init(logFilePath, alsoPrintToStderr, options);
}

bool Logger::init(const QString& logFilePath, bool alsoPrintToStderr,
                  QtMsgType minLevel)
{
    Options options;
    options.minimumFileLevel = minLevel;
    return init(logFilePath, alsoPrintToStderr, options);
}

bool Logger::init(const QString& logFilePath,
                  bool alsoPrintToStderr,
                  const Options& options)
{
    QMutexLocker locker(&g_mutex);

    g_alsoStderr = alsoPrintToStderr;
    g_options = options;

    // 重复 init 时先关闭旧文件，避免多个 QTextStream 同时写同一个目标。
    closeLogFile();

    QFileInfo logInfo(logFilePath);
    QDir logDir = logInfo.dir();
    if (!logDir.exists() && !logDir.mkpath(QStringLiteral("."))) {
        return false;
    }

    if (!rotateLogFileIfNeeded(logFilePath, g_options)) {
        return false;
    }

    g_file = new QFile(logFilePath);
    // 追加写入 + 文本模式：每次启动保留历史，同时保证换行按文本文件处理。
    if (!g_file->open(QIODevice::WriteOnly | QIODevice::Append | QIODevice::Text)) {
        delete g_file;
        g_file = nullptr;
        return false;
    }

    g_stream = new QTextStream(g_file);
    g_stream->setEncoding(QStringConverter::Encoding::Utf8);

    // 写一条启动标记，便于在同一个日志文件中分辨多次运行。
    const QString header = QString("\n===== LOG START %1 | app=%2 =====\n")
                               .arg(QDateTime::currentDateTime().toString("yyyy-MM-dd HH:mm:ss"))
                               .arg(QCoreApplication::applicationName());
    (*g_stream) << header;
    g_stream->flush();
    g_file->flush();

    qInstallMessageHandler(messageHandler);
    return true;
}

void Logger::shutdown()
{
    QMutexLocker locker(&g_mutex);

    // 还原默认 handler，避免关闭文件后 Qt 仍然把日志写入悬空指针。
    qInstallMessageHandler(nullptr);

    closeLogFile();
}
