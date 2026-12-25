#pragma once

#include <QByteArray>
#include <QDateTime>
#include <QJsonObject>
#include <QProcess>
#include <QString>
#include <QWidget>

class QComboBox;
class QDoubleSpinBox;
class QLineEdit;
class QLabel;
class QPlainTextEdit;
class QSpinBox;
class QEvent;
class QObject;

/*
 * 系统矫正页面。
 *
 * 1. 厂商 EXE/DLL 与 HNUCT.exe 同目录部署，不再复制整个 geo_correct 目录；
 * 2. 选择 MHA 目录后，在其中创建 geo_correct 任务目录；
 * 3. 每次执行前都按当前 UI 参数覆盖任务目录内的 geo_config.json；
 * 4. 外部程序以任务目录为工作目录运行，所有写出位置均使用绝对路径。
 */
class SystemCorrectWidget : public QWidget
{
    Q_OBJECT

public:
    explicit SystemCorrectWidget(QWidget* parent = nullptr);
    ~SystemCorrectWidget() override;

signals:
    // direction 是生成该结果时的采集方向，MainWindow 用它换算 RTK 角度正负号。
    void correctionResultReady(const QJsonObject& result, int acquisitionDirection);

private slots:
    void convertRaw();
    void saveAndRun();
    void refreshResultJsonPreview();
    void importMhaSession();
    void applyResultToReconstruction();
    void onBrowseInputDir();
    void onBrowseResultJson();
    void onBrowsePointsCsv();
    void onOpenToolDir();
    void onProcessReadyReadStdOut();
    void onProcessReadyReadStdErr();
    void onProcessFinished(int exitCode, QProcess::ExitStatus exitStatus);
    void onProcessError(QProcess::ProcessError error);

private:
    bool eventFilter(QObject* watched, QEvent* event) override;
    void buildUi();
    void setDefaults();
    void setStatus(const QString& text, bool error = false);
    void appendLog(const QString& text);
    QString applicationDirPath() const;
    QString taskDirPath() const;
    QString configFilePath() const;
    QString exePath() const;
    QString resolveTaskPath(const QString& path) const;
    // 写入配置 JSON 时统一使用绝对路径，避免外部程序因工作目录变化而读写错误位置。
    QString absolutePathWrittenToConfigJson(const QString& fieldText) const;
    // 旧配置中的相对路径按配置文件所在任务目录展开，界面始终显示绝对路径。
    QString displayPathFromLoadedConfig(const QString& storedPath) const;
    void updateConfigPathDisplay();
    void updateDerivedAcquisitionFields();
    bool loadConfigFile(const QString& path, QString* error);
    bool saveConfigFile(const QString& path, QString* error) const;
    bool validateConfig(QString* error, bool strictPaths) const;
    bool selectPreparedRawDirectory(QString* error);
    bool validateRawInputs(QString* error) const;
    bool ensureOutputDirectories(QString* error) const;
    bool configureMhaSessionDirectory(const QString& sessionDirPath, QString* error);
    bool convertConfiguredMhaToRaw(QString* error);
    bool preparedRawMatchesCurrentConfig(QString* reason) const;
    bool summarizeLinkedManifest(const QString& sessionDirPath, int projectionCount, QString* error);
    bool readCurrentResultJson(QJsonObject* result, QString* error) const;
    QJsonObject buildJson() const;
    void applyJson(const QJsonObject& root, QString* error);
    void startProcess();
    void stopProcess();
    static void setSpinValue(QSpinBox* spinBox, int value);
    static void setDoubleValue(QDoubleSpinBox* spinBox, double value);

private:
    QLineEdit* m_configPathEdit = nullptr;
    QLineEdit* m_mhaDirEdit = nullptr;
    QLineEdit* m_modeEdit = nullptr;
    QLineEdit* m_inputDirEdit = nullptr;
    QLineEdit* m_rawPatternEdit = nullptr;
    QLineEdit* m_resultJsonEdit = nullptr;
    QLineEdit* m_pointsCsvEdit = nullptr;

    QSpinBox* m_rowsSpin = nullptr;
    QSpinBox* m_colsSpin = nullptr;
    QDoubleSpinBox* m_duSpin = nullptr;
    QDoubleSpinBox* m_dvSpin = nullptr;

    QSpinBox* m_projectionCountSpin = nullptr;
    QDoubleSpinBox* m_angleStepSpin = nullptr;
    QComboBox* m_directionCombo = nullptr;

    QSpinBox* m_ballCountSpin = nullptr;
    QDoubleSpinBox* m_ballSpacingSpin = nullptr;

    QDoubleSpinBox* m_thresholdSpin = nullptr;
    QSpinBox* m_medianPreSizeSpin = nullptr;
    QSpinBox* m_medianBinarySizeSpin = nullptr;
    QSpinBox* m_topMaskRowsSpin = nullptr;
    QSpinBox* m_bottomMaskRowsSpin = nullptr;
    QSpinBox* m_minComponentAreaSpin = nullptr;
    QSpinBox* m_maxComponentAreaSpin = nullptr;
    QSpinBox* m_columnOutlierToleranceSpin = nullptr;

    QLabel* m_statusLabel = nullptr;
    QPlainTextEdit* m_outputText = nullptr;
    QPlainTextEdit* m_resultJsonPreview = nullptr;
    QProcess* m_process = nullptr;
    QDateTime m_processStartedAt;
    QString m_processResultPath;
    QString m_processPointsPath;
    QDateTime m_resultModifiedBeforeRun;
    QDateTime m_pointsModifiedBeforeRun;
    qint64 m_resultSizeBeforeRun = -1;
    qint64 m_pointsSizeBeforeRun = -1;
    QString m_mhaSessionDir;
    int m_sourceProjectionCount = 0;
};
