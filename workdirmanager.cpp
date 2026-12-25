#include "workdirmanager.h"
#include <QDebug>
#include <QVariant>
#include <QRegularExpression>
#include <QFile>
#include <algorithm>

WorkdirManager::WorkdirManager(QString dir)
    : QObject(nullptr)
    , workdir(dir)
{
    /*
     * 实例化文件监控器并连接信号。
     * 现场调试时，厂家工具或人工编辑可能会直接修改 DynamicApplicationMode.ini；
     * 通过 watcher 可以让 UI 自动刷新，而不是要求用户重启程序。
     */
    m_fileWatcher = new QFileSystemWatcher(this);
    connect(m_fileWatcher, &QFileSystemWatcher::fileChanged, this, &WorkdirManager::onIniFileChanged);
    connect(m_fileWatcher, &QFileSystemWatcher::directoryChanged, this, [this](const QString& path) {
        // 目录监听只负责补上被“原子替换”后丢失的文件监听，避免工作目录中
        // 日志等无关文件变化时反复解析模式配置。
        if (!m_appmodePath.isEmpty() && !m_fileWatcher->files().contains(m_appmodePath))
            onIniFileChanged(path);
    });

    // 编辑器常通过“删除旧文件后重命名临时文件”保存 INI。延迟一点读取，
    // 避免恰好在新文件尚未落盘时把模式列表清空。
    m_reloadTimer = new QTimer(this);
    m_reloadTimer->setSingleShot(true);
    m_reloadTimer->setInterval(200);
    connect(m_reloadTimer, &QTimer::timeout, this, &WorkdirManager::reloadApplicationModes);
}


WorkdirManager::~WorkdirManager()
{
    if (config_file) {
        delete config_file;
        config_file = nullptr;
    }
    if (appmode_file) {
        delete appmode_file;
        appmode_file = nullptr;
    }
    if (m_fileWatcher) {
        delete m_fileWatcher;
        m_fileWatcher = nullptr;
    }
}

int WorkdirManager::CheckWorkdir()
{
    /*
     * 对探测器 workdir 做一次完整入口检查。
     * 后续 SDK 初始化和模式下拉框都依赖这里创建的 QSettings，因此失败时直接返回错误。
     */
    // 1. 检查必要的配置文件是否存在。
    if (!workdir.exists("config.ini") || !workdir.exists("DynamicApplicationMode.ini")) {
        qWarning() << "Missing required ini files in:" << workdir.absolutePath();
        return -1;
    }

    /*
     * 2. 检查并创建必要的子目录。
     * Correct 通常保存校正文件，Others 保存 SDK 运行时附加数据；缺失时补建，避免 SDK 后续失败。
     */
    if (!workdir.exists("Correct"))
        workdir.mkdir("Correct");
    if (!workdir.exists("Others"))
        workdir.mkdir("Others");

    // 3. 实例化 QSettings 用于读取配置文件。
    QString configPath = workdir.absoluteFilePath("config.ini");
    m_appmodePath = workdir.absoluteFilePath("DynamicApplicationMode.ini");

    config_file = new QSettings(configPath, QSettings::IniFormat);
    appmode_file = new QSettings(m_appmodePath, QSettings::IniFormat);

    /*
     * 4. 解析探测器模式信息。
     * 先解析再监听，保证调用方马上能拿到第一份有效模式列表。
     */
    ParseApplicationModeInfo();
    if (!m_fileWatcher->files().contains(m_appmodePath)) {
        m_fileWatcher->addPath(m_appmodePath);
    }
    const QString workdirPath = workdir.absolutePath();
    if (!m_fileWatcher->directories().contains(workdirPath)) {
        m_fileWatcher->addPath(workdirPath);
    }
    return 0;
}

void WorkdirManager::onIniFileChanged(const QString &path)
{
    qInfo() << "External INI modification detected in:" << path;
    m_reloadTimer->start();
}

void WorkdirManager::reloadApplicationModes()
{
    if (!QFile::exists(m_appmodePath)) {
        // 目录监听仍然有效；文件由编辑器重建后会再次触发 directoryChanged。
        qInfo() << "Application mode INI is temporarily unavailable:" << m_appmodePath;
        return;
    }

    if (!m_fileWatcher->files().contains(m_appmodePath)) {
        m_fileWatcher->addPath(m_appmodePath);
    }

    // 丢弃旧 QSettings 实例，确保外部修改后不会继续读取进程内缓存。
    delete appmode_file;
    appmode_file = new QSettings(m_appmodePath, QSettings::IniFormat);
    ParseApplicationModeInfo();
    emit applicationModesChanged();
}


void WorkdirManager::ParseApplicationModeInfo()
{
    if (appmode_file)
    {
        /*
         * QSettings 默认会缓存 INI 内容。
         * 文件在外部被修改时，必须 sync() 让后续读取看到磁盘上的最新版本。
         */
        appmode_file->sync();

        appmode_info.clear();

        QStringList groups = appmode_file->childGroups();
        const QRegularExpression groupPattern(QStringLiteral("^ApplicationMode(\\d+)$"));
        groups.erase(std::remove_if(groups.begin(), groups.end(), [&](const QString& group) {
            return !groupPattern.match(group).hasMatch();
        }), groups.end());
        std::sort(groups.begin(), groups.end(), [&](const QString& lhs, const QString& rhs) {
            return groupPattern.match(lhs).captured(1).toInt() <
                   groupPattern.match(rhs).captured(1).toInt();
        });
        appmode_info.reserve(groups.size());

        for (int i = 0; i < groups.size(); i++)
        {
            ApplicationMode mode = { 0 };
            const QString group = groups.at(i);
            mode.Index = groupPattern.match(group).captured(1).toInt() - 1;
            appmode_file->beginGroup(group);

            mode.FullWell = appmode_file->value("FullWell").toInt();
            mode.Binning = appmode_file->value("Binning").toInt();
            mode.Frequency = appmode_file->value("Frequency").toInt();
            mode.ExposureMode = appmode_file->value("ExposureMode").toInt();
            /*
             * QSettings 读取带逗号的 ROIRange 时可能把它拆成 StringList。
             * 这里再拼回字符串，后续统一用正则解析 "(colStart,rowStart,colEnd,rowEnd)"。
             */
            mode.ROIRange = appmode_file->value("ROIRange").toStringList().join(",");
            mode.subset = appmode_file->value("subset").toString();

            appmode_file->endGroup();

            if (ValidateApplicationMode(mode)) {
                appmode_info.push_back(mode);
            } else {
                qWarning() << "Mode" << mode.Index + 1 << "failed validation and was ignored.";
            }
        }

        qDebug() << "Parsed" << appmode_info.size() << "Valid Application Modes.";
    }
}

bool WorkdirManager::ValidateApplicationMode(ApplicationMode& mode)
{
    /*
     * NDT0506PHS 当前只接受 1x1 和 2x2 两种 binning。
     * 这里提前过滤非法配置，避免用户选择后才在 SDK 调用阶段失败。
     */
    if (mode.Binning != 0 && mode.Binning != 1) {
        qWarning() << "Invalid Binning value:" << mode.Binning << "in Mode" << mode.Index + 1;
        return false;
    }

    /*
     * 帧率上限与 binning 强相关：
     * 1x1 全分辨率数据量大，上限低；2x2 数据量小，上限高。
     */
    if (mode.Frequency <= 0) {
        qWarning() << "Invalid Frequency:" << mode.Frequency << "in Mode" << mode.Index + 1;
        return false;
    }
    if (mode.Binning == 0 && mode.Frequency > 18) {
        // Binning 0 (1x1) 时，最大帧率为 18 fps
        qWarning() << "Frequency exceeds Max 18fps for Binning 0 in Mode" << mode.Index + 1;
        return false;
    }
    if (mode.Binning == 1 && mode.Frequency > 36) {
        // Binning 1 (2x2) 时，最大帧率为 36 fps
        qWarning() << "Frequency exceeds Max 36fps for Binning 1 in Mode" << mode.Index + 1;
        return false;
    }

    // 当前采集流程只处理 Continuous 和 Flush 两类曝光模式。
    if (mode.ExposureMode != 129 && mode.ExposureMode != 131) {
        qWarning() << "Invalid ExposureMode for NDT0506PHS:" << mode.ExposureMode << "in Mode" << mode.Index + 1;
        return false;
    }

    /*
     * ROIRange 决定输出图像宽高。
     * SDK 使用闭区间坐标，因此宽高要 +1，再按 binning 缩放。
     */
    QRegularExpression rx("\\((\\d+),\\s*(\\d+),\\s*(\\d+),\\s*(\\d+)\\)");
    QRegularExpressionMatch match = rx.match(mode.ROIRange);

    if (match.hasMatch()) {
        int colStart = match.captured(1).toInt();
        int rowStart = match.captured(2).toInt();
        int colEnd   = match.captured(3).toInt();
        int rowEnd   = match.captured(4).toInt();

        if (colStart > colEnd || rowStart > rowEnd) {
            qWarning() << "Invalid ROI coordinates order in Mode" << mode.Index + 1;
            return false;
        }

        mode.ImageWidth = (colEnd - colStart + 1) / (mode.Binning + 1);
        mode.ImageHeight = (rowEnd - rowStart + 1) / (mode.Binning + 1);

        // NDT0506PHS 专属限制 1：图像宽度不能小于 256
        if (mode.ImageWidth < 256) {
            qWarning() << "Image width must be >= 256. Calculated:" << mode.ImageWidth << "in Mode" << mode.Index + 1;
            return false;
        }
        int roiCols = colEnd - colStart + 1;
        // NDT0506PHS 专属限制 2：总 ROI 列数必须是 16 的倍数
        if (roiCols % 16 != 0 && roiCols != 2340) {
            qWarning() << "Total ROI columns is not a multiple of 16. Current:" << roiCols
                       << "in Mode" << mode.Index + 1 << "(SDK might pad the image automatically).";
        }
        // 这里我们去掉 return false; 让它继续往下走，保护全画幅设置
    } else {
        qWarning() << "Invalid ROIRange format:" << mode.ROIRange << "in Mode" << mode.Index + 1;
        return false;
    }

    return true;
}



void WorkdirManager::initComboBox(QComboBox* comboBox)
{
    if (!comboBox) return;

    /*
     * 填充下拉框期间临时阻断信号。
     * 否则 clear()/addItem() 可能触发 activated/currentIndexChanged，
     * 导致上层误以为用户主动切换了探测器模式。
     */
    comboBox->blockSignals(true);

    comboBox->clear();

    for (int i = 0; i < appmode_info.size(); i++) {
        const ApplicationMode& mode = appmode_info[i];

        QString expModeStr = "Unknown";
        if (mode.ExposureMode == 129) expModeStr = "Continuous";
        else if (mode.ExposureMode == 131) expModeStr = "Flush";

        QString fwStr = (mode.FullWell == 0) ? "HFW(0)" : "LFW(1)";

        QString displayText = QString("Mode %1: %2 | %3x%4 | Bin:%5x%8 | %6fps | FW:%7")
                                  .arg(mode.Index + 1)
                                  .arg(expModeStr)
                                  .arg(mode.ImageWidth)
                                  .arg(mode.ImageHeight)
                                  .arg(mode.Binning+1)
                                  .arg(mode.Frequency)
                                  .arg(fwStr)
                                  .arg(mode.Binning+1) ;

        // itemData 保存 INI 中的真实模式编号，不依赖过滤后的 QVector 下标。
        // 这样外部增删或插入模式后仍能保持用户原先选择的模式。
        comboBox->addItem(displayText, QVariant(mode.Index));
    }

    // 恢复信号响应
    comboBox->blockSignals(false);
}
