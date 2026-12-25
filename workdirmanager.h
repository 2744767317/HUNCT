#ifndef WORKDIRMANAGER_H
#define WORKDIRMANAGER_H

#include <QObject>
#include <QDir>
#include <QSettings>
#include <QVector>
#include <QComboBox>
#include <QFileSystemWatcher>
#include <QTimer>

/*
 * 探测器工作目录中的一条应用模式记录。
 *
 * 数据来源：DynamicApplicationMode.ini。
 * 使用位置：WorkdirManager 解析后填充 appmode_info，并同步到界面上的模式下拉框；
 * 采集流程选择某个模式时，会把这些尺寸、频率、曝光方式等参数传给探测器 SDK。
 *
 * 这里保留字段名与 INI/SDK 概念接近，便于后续对照厂家文档排查配置问题。
 */
struct ApplicationMode {
    int Index;
    int FullWell;
    int Binning;
    int Frequency;
    int ExposureMode;
    QString ROIRange;
    QString subset;
    int ImageWidth;
    int ImageHeight;
};

/*
 * 探测器工作目录管理器。
 *
 * 这个类负责把厂家 SDK 的 workdir 目录转换成程序内部可用的配置：
 * 1. 检查目录与关键 INI 文件是否存在；
 * 2. 读取并校验 DynamicApplicationMode.ini 中的 ApplicationMode；
 * 3. 初始化 UI 下拉框，保证用户看到的模式与探测器配置一致；
 * 4. 监听 INI 文件外部修改，重新解析后通知界面刷新。
 *
 * 注意：WorkdirManager 只负责配置文件层面的读取与校验，不直接连接硬件。
 */
class WorkdirManager : public QObject
{
    Q_OBJECT

public:
    explicit WorkdirManager(QString dir);
    ~WorkdirManager();

    int CheckWorkdir();
    void ParseApplicationModeInfo();
    void initComboBox(QComboBox* comboBox);

    const QVector<ApplicationMode>& getAppModes() const { return appmode_info; }

signals:
    /*
     * INI 文件被外部工具修改并重新解析成功后发出。
     * MainWindow 收到后应重新填充模式下拉框，避免 UI 继续使用旧的曝光/尺寸参数。
     */
    void applicationModesChanged();

private slots:
    /*
     * QFileSystemWatcher 的回调。
     * Windows 上保存 INI 文件时可能触发“删除后重建”，实现里需要在处理完后重新加入监听。
     */
    void onIniFileChanged(const QString &path);
    void reloadApplicationModes();

private:
    bool ValidateApplicationMode(ApplicationMode& mode);

private:
    QDir workdir;
    QSettings* config_file = nullptr;
    QSettings* appmode_file = nullptr;

    QVector<ApplicationMode> appmode_info;

    /*
     * 监听 DynamicApplicationMode.ini 的变化。
     * 只保存指针是为了跟随 QObject 生命周期统一释放，避免跨对象手动管理。
     */
    QFileSystemWatcher* m_fileWatcher = nullptr;
    QTimer* m_reloadTimer = nullptr;
    QString m_appmodePath;
};

#endif // WORKDIRMANAGER_H
