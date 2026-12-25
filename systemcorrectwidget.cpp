#include "systemcorrectwidget.h"

#include <QApplication>
#include <QAbstractSpinBox>
#include <QCoreApplication>
#include <QComboBox>
#include <QDesktopServices>
#include <QDoubleSpinBox>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QFontDatabase>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QFrame>
#include <QHash>
#include <QHBoxLayout>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QJsonParseError>
#include <QLabel>
#include <QLineEdit>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QPushButton>
#include <QRegularExpression>
#include <QScrollArea>
#include <QSaveFile>
#include <QSizePolicy>
#include <QSplitter>
#include <QSpinBox>
#include <QStringList>
#include <QSysInfo>
#include <QTime>
#include <QVBoxLayout>
#include <QUrl>
#include <QDir>
#include <QEventLoop>
#include <QEvent>

#include <algorithm>
#include <cstring>
#include <limits>
#include <utility>

namespace
{
QString jsonString(const QJsonObject& object, const char* key, const QString& fallback = QString())
{
    const auto value = object.value(QString::fromLatin1(key));
    return value.isString() ? value.toString() : fallback;
}

int jsonInt(const QJsonObject& object, const char* key, int fallback = 0)
{
    const auto value = object.value(QString::fromLatin1(key));
    return value.isDouble() ? value.toInt(fallback) : fallback;
}

double jsonDouble(const QJsonObject& object, const char* key, double fallback = 0.0)
{
    const auto value = object.value(QString::fromLatin1(key));
    return value.isDouble() ? value.toDouble(fallback) : fallback;
}

QJsonObject nestedObject(const QJsonObject& object, const char* key)
{
    return object.value(QString::fromLatin1(key)).toObject();
}

QString timeTag()
{
    return QTime::currentTime().toString("HH:mm:ss");
}

struct RawPatternInfo
{
    QString prefix;
    QString suffix;
    int width = 0;
    bool zeroPad = false;
};

bool parseRawPattern(const QString& pattern, RawPatternInfo* info)
{
    static const QRegularExpression placeholderRe(QStringLiteral("%(0?)(\\d*)d"));

    const QRegularExpressionMatch match = placeholderRe.match(pattern);
    if (!match.hasMatch()) {
        return false;
    }

    const int start = match.capturedStart();
    const int end = match.capturedEnd();
    if (placeholderRe.match(pattern, end).hasMatch()) {
        return false;
    }

    if (info) {
        info->prefix = pattern.left(start);
        info->suffix = pattern.mid(end);
        info->width = match.captured(2).isEmpty() ? 0 : match.captured(2).toInt();
        info->zeroPad = match.captured(1) == QLatin1String("0");
    }
    return true;
}

QString formatRawFileName(const RawPatternInfo& pattern, int index)
{
    QString number = QString::number(index);
    if (pattern.width > number.size()) {
        const QChar padChar = pattern.zeroPad ? QLatin1Char('0') : QLatin1Char(' ');
        number.prepend(QString(pattern.width - number.size(), padChar));
    }
    return pattern.prefix + number + pattern.suffix;
}

QString joinPreview(const QStringList& values, int maxCount)
{
    QStringList preview = values.mid(0, maxCount);
    if (values.size() > maxCount) {
        preview.append(QStringLiteral("..."));
    }
    return preview.join(QStringLiteral(", "));
}

struct MhaProjectionFile
{
    int sequenceNo = 0;
    QString filePath;
};

struct MhaHeader
{
    int width = 0;
    int height = 0;
    QString elementType;
    bool byteOrderMsb = false;
    qint64 pixelOffset = 0;
    qint64 pixelBytes = 0;
};

int elementBytes(const QString& elementType)
{
    if (elementType == QLatin1String("MET_UCHAR") ||
        elementType == QLatin1String("MET_CHAR")) {
        return 1;
    }
    if (elementType == QLatin1String("MET_USHORT") ||
        elementType == QLatin1String("MET_SHORT")) {
        return 2;
    }
    if (elementType == QLatin1String("MET_UINT") ||
        elementType == QLatin1String("MET_INT") ||
        elementType == QLatin1String("MET_FLOAT")) {
        return 4;
    }
    if (elementType == QLatin1String("MET_DOUBLE")) {
        return 8;
    }
    return 0;
}

bool parseProjectionMhaName(const QString& fileName, int* sequenceNo)
{
    static const QRegularExpression re(QStringLiteral("^proj_(\\d+)\\.mha$"),
                                       QRegularExpression::CaseInsensitiveOption);
    const QRegularExpressionMatch match = re.match(fileName);
    if (!match.hasMatch()) {
        return false;
    }

    if (sequenceNo) {
        *sequenceNo = match.captured(1).toInt();
    }
    return true;
}

QList<MhaProjectionFile> collectMhaProjectionFiles(const QString& sessionDirPath)
{
    QList<MhaProjectionFile> files;
    const QDir sessionDir(sessionDirPath);
    const QFileInfoList entries = sessionDir.entryInfoList(
        QStringList{QStringLiteral("proj_*.mha"), QStringLiteral("proj_*.MHA")},
        QDir::Files | QDir::NoSymLinks,
        QDir::Name);

    for (const QFileInfo& entry : entries) {
        int sequenceNo = 0;
        if (!parseProjectionMhaName(entry.fileName(), &sequenceNo)) {
            continue;
        }
        files.append(MhaProjectionFile{sequenceNo, entry.absoluteFilePath()});
    }

    std::sort(files.begin(), files.end(), [](const auto& lhs, const auto& rhs) {
        return lhs.sequenceNo < rhs.sequenceNo;
    });
    return files;
}

double linkedManifestAngleStepDeg(const QString& sessionDirPath, int projectionCount)
{
    const double fallback = projectionCount > 0
        ? 360.0 / static_cast<double>(projectionCount)
        : 0.0;

    QFile file(QDir(sessionDirPath).filePath(QStringLiteral("linked_acquisition_manifest.json")));
    if (!file.open(QIODevice::ReadOnly)) {
        return fallback;
    }

    QJsonParseError parseError{};
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
        return fallback;
    }

    const QJsonObject root = doc.object();
    const QJsonValue explicitStep = root.value(QStringLiteral("angle_step_deg"));
    if (explicitStep.isDouble() && explicitStep.toDouble() > 0.0) {
        return explicitStep.toDouble();
    }

    const QJsonValue scanAngle = root.value(QStringLiteral("scan_angle_deg"));
    const int manifestCount = root.value(QStringLiteral("projection_count")).toInt(projectionCount);
    if (scanAngle.isDouble() && scanAngle.toDouble() > 0.0 && manifestCount > 0) {
        return scanAngle.toDouble() / static_cast<double>(manifestCount);
    }

    return fallback;
}

bool readMhaHeader(const QString& filePath, MhaHeader* header, QString* error)
{
    QFile file(filePath);
    if (!file.open(QIODevice::ReadOnly)) {
        if (error) {
            *error = QStringLiteral("无法打开 MHA 文件: %1").arg(filePath);
        }
        return false;
    }

    QHash<QString, QString> fields;
    bool sawLocalData = false;
    while (!file.atEnd()) {
        const QByteArray rawLine = file.readLine();
        const QString line = QString::fromLatin1(rawLine).trimmed();
        if (line.isEmpty()) {
            continue;
        }

        const int eq = line.indexOf(QLatin1Char('='));
        if (eq < 0) {
            continue;
        }

        const QString key = line.left(eq).trimmed();
        const QString value = line.mid(eq + 1).trimmed();
        fields.insert(key, value);

        if (key == QLatin1String("ElementDataFile")) {
            if (value.compare(QStringLiteral("LOCAL"), Qt::CaseInsensitive) != 0) {
                if (error) {
                    *error = QStringLiteral("%1 不是 LOCAL MHA，当前不支持外部数据文件。").arg(filePath);
                }
                return false;
            }
            sawLocalData = true;
            break;
        }
    }

    if (!sawLocalData) {
        if (error) {
            *error = QStringLiteral("%1 缺少 ElementDataFile = LOCAL。").arg(filePath);
        }
        return false;
    }

    const QStringList dimParts =
        fields.value(QStringLiteral("DimSize")).split(QRegularExpression(QStringLiteral("\\s+")),
                                                      Qt::SkipEmptyParts);
    if (dimParts.size() < 2) {
        if (error) {
            *error = QStringLiteral("%1 的 DimSize 无效。").arg(filePath);
        }
        return false;
    }

    bool widthOk = false;
    bool heightOk = false;
    const int width = dimParts.at(0).toInt(&widthOk);
    const int height = dimParts.at(1).toInt(&heightOk);
    const QString elementType = fields.value(QStringLiteral("ElementType")).trimmed();
    const int bytesPerPixel = elementBytes(elementType);
    if (!widthOk || !heightOk || width <= 0 || height <= 0 || bytesPerPixel <= 0) {
        if (error) {
            *error = QStringLiteral("%1 的尺寸或 ElementType 无效: DimSize=%2 ElementType=%3")
                         .arg(filePath, fields.value(QStringLiteral("DimSize")), elementType);
        }
        return false;
    }

    const qint64 pixelCount = static_cast<qint64>(width) * static_cast<qint64>(height);
    if (pixelCount <= 0 || pixelCount > std::numeric_limits<qint64>::max() / bytesPerPixel) {
        if (error) {
            *error = QStringLiteral("%1 的像素数量过大。").arg(filePath);
        }
        return false;
    }

    const qint64 pixelBytes = pixelCount * bytesPerPixel;
    qint64 pixelOffset = file.pos();
    qint64 remainingBytes = file.size() - pixelOffset;
    if (remainingBytes != pixelBytes) {
        const qint64 extraBytes = remainingBytes - pixelBytes;
        if (extraBytes > 0 && extraBytes <= 2 && file.seek(pixelOffset)) {
            const QByteArray separator = file.read(extraBytes);
            if (separator == QByteArrayLiteral("\n") ||
                separator == QByteArrayLiteral("\r\n")) {
                pixelOffset += extraBytes;
                remainingBytes = file.size() - pixelOffset;
            }
        }
    }

    if (file.size() - pixelOffset != pixelBytes) {
        if (error) {
            *error = QStringLiteral("%1 像素数据大小不匹配，期望 %2 bytes，实际 %3 bytes。")
                         .arg(filePath)
                         .arg(pixelBytes)
                         .arg(file.size() - pixelOffset);
        }
        return false;
    }

    if (header) {
        header->width = width;
        header->height = height;
        header->elementType = elementType;
        header->byteOrderMsb =
            fields.value(QStringLiteral("BinaryDataByteOrderMSB"))
                .compare(QStringLiteral("True"), Qt::CaseInsensitive) == 0 ||
            fields.value(QStringLiteral("BinaryDataByteOrderMSB")) == QLatin1String("1");
        header->pixelOffset = pixelOffset;
        header->pixelBytes = pixelBytes;
    }
    return true;
}

template <typename T>
T readScalar(const char* src, bool sourceMsb)
{
    char bytes[sizeof(T)];
    std::memcpy(bytes, src, sizeof(T));
    const bool hostMsb = QSysInfo::ByteOrder == QSysInfo::BigEndian;
    if (sourceMsb != hostMsb && sizeof(T) > 1) {
        std::reverse(bytes, bytes + sizeof(T));
    }

    T value{};
    std::memcpy(&value, bytes, sizeof(T));
    return value;
}

bool convertPixelsToFloat32(const QByteArray& pixels,
                            const MhaHeader& header,
                            QByteArray* output,
                            QString* error)
{
    const int bytesPerPixel = elementBytes(header.elementType);
    if (bytesPerPixel <= 0 || pixels.size() % bytesPerPixel != 0) {
        if (error) {
            *error = QStringLiteral("MHA 像素数据与 ElementType 不匹配。");
        }
        return false;
    }

    const qsizetype pixelCount = pixels.size() / bytesPerPixel;
    output->resize(pixelCount * static_cast<qsizetype>(sizeof(float)));
    const char* src = pixels.constData();
    char* dst = output->data();

    auto writeFloat = [&](qsizetype index, float value) {
        std::memcpy(dst + index * static_cast<qsizetype>(sizeof(float)), &value, sizeof(float));
    };

    for (qsizetype i = 0; i < pixelCount; ++i) {
        const char* p = src + i * bytesPerPixel;
        float value = 0.0f;
        if (header.elementType == QLatin1String("MET_UCHAR")) {
            value = static_cast<float>(*reinterpret_cast<const quint8*>(p));
        } else if (header.elementType == QLatin1String("MET_CHAR")) {
            value = static_cast<float>(*reinterpret_cast<const qint8*>(p));
        } else if (header.elementType == QLatin1String("MET_USHORT")) {
            value = static_cast<float>(readScalar<quint16>(p, header.byteOrderMsb));
        } else if (header.elementType == QLatin1String("MET_SHORT")) {
            value = static_cast<float>(readScalar<qint16>(p, header.byteOrderMsb));
        } else if (header.elementType == QLatin1String("MET_UINT")) {
            value = static_cast<float>(readScalar<quint32>(p, header.byteOrderMsb));
        } else if (header.elementType == QLatin1String("MET_INT")) {
            value = static_cast<float>(readScalar<qint32>(p, header.byteOrderMsb));
        } else if (header.elementType == QLatin1String("MET_FLOAT")) {
            value = readScalar<float>(p, header.byteOrderMsb);
        } else if (header.elementType == QLatin1String("MET_DOUBLE")) {
            value = static_cast<float>(readScalar<double>(p, header.byteOrderMsb));
        } else {
            if (error) {
                *error = QStringLiteral("不支持的 MHA ElementType: %1").arg(header.elementType);
            }
            return false;
        }
        writeFloat(i, value);
    }

    return true;
}

bool convertMhaFileToRaw(const QString& mhaPath,
                         const QString& rawPath,
                         const MhaHeader& referenceHeader,
                         QString* error)
{
    MhaHeader header;
    if (!readMhaHeader(mhaPath, &header, error)) {
        return false;
    }

    if (header.width != referenceHeader.width ||
        header.height != referenceHeader.height ||
        header.elementType != referenceHeader.elementType ||
        header.byteOrderMsb != referenceHeader.byteOrderMsb) {
        if (error) {
            *error = QStringLiteral("%1 与首张 MHA 的尺寸、类型或字节序不一致。").arg(mhaPath);
        }
        return false;
    }

    QFile input(mhaPath);
    if (!input.open(QIODevice::ReadOnly) || !input.seek(header.pixelOffset)) {
        if (error) {
            *error = QStringLiteral("无法读取 MHA 像素数据: %1").arg(mhaPath);
        }
        return false;
    }

    const QByteArray pixels = input.read(header.pixelBytes);
    if (pixels.size() != header.pixelBytes) {
        if (error) {
            *error = QStringLiteral("读取 MHA 像素数据不完整: %1").arg(mhaPath);
        }
        return false;
    }

    QByteArray rawFloat32;
    if (!convertPixelsToFloat32(pixels, header, &rawFloat32, error)) {
        return false;
    }

    QSaveFile output(rawPath);
    if (!output.open(QIODevice::WriteOnly)) {
        if (error) {
            *error = QStringLiteral("无法写入 RAW 文件: %1").arg(rawPath);
        }
        return false;
    }

    if (output.write(rawFloat32) != rawFloat32.size() || !output.commit()) {
        if (error) {
            *error = QStringLiteral("RAW 文件写入失败: %1").arg(rawPath);
        }
        return false;
    }

    return true;
}
}

SystemCorrectWidget::SystemCorrectWidget(QWidget* parent)
    : QWidget(parent)
{
    buildUi();
    setDefaults();
    setStatus(QStringLiteral("请先导入 MHA 目录"));
}

SystemCorrectWidget::~SystemCorrectWidget()
{
    stopProcess();
}

bool SystemCorrectWidget::eventFilter(QObject* watched, QEvent* event)
{
    if (event && event->type() == QEvent::Wheel &&
        qobject_cast<QAbstractSpinBox*>(watched)) {
        event->ignore();
        return true;
    }
    return QWidget::eventFilter(watched, event);
}

void SystemCorrectWidget::buildUi()
{
    // 主标签栏使用大字号；参数密集的矫正页单独采用紧凑但可读的字号。
    QFont pageFont = font();
    pageFont.setPointSize(12);
    setFont(pageFont);

    auto* rootLayout = new QVBoxLayout(this);
    rootLayout->setContentsMargins(8, 8, 8, 8);
    rootLayout->setSpacing(8);

    auto* topBar = new QWidget(this);
    auto* topBarLayout = new QGridLayout(topBar);
    topBarLayout->setContentsMargins(0, 0, 0, 0);
    topBarLayout->setHorizontalSpacing(8);
    topBarLayout->setVerticalSpacing(6);

    m_configPathEdit = new QLineEdit(topBar);
    m_configPathEdit->setReadOnly(true);

    auto* convertRawButton = new QPushButton(QStringLiteral("转换 RAW"), topBar);
    auto* saveRunButton = new QPushButton(QStringLiteral("开始几何矫正"), topBar);
    auto* importMhaButton = new QPushButton(QStringLiteral("导入采集 MHA"), topBar);
    auto* applyResultButton = new QPushButton(QStringLiteral("应用结果到重建"), topBar);
    auto* openDirButton = new QPushButton(QStringLiteral("打开任务文件夹"), topBar);

    convertRawButton->setToolTip(QStringLiteral("按当前矫正投影数等间隔抽取 MHA 并转换为 float32 RAW；匹配的已有结果会直接复用"));
    saveRunButton->setToolTip(QStringLiteral("保存当前配置，然后启动厂商几何矫正程序"));
    importMhaButton->setToolTip(QStringLiteral("选择 MHA 目录并自动配置 geo_correct 任务路径，不执行 RAW 转换"));
    applyResultButton->setToolTip(QStringLiteral("读取矫正结果 JSON，并回填到重建页面"));
    openDirButton->setToolTip(QStringLiteral("在资源管理器中打开结果 JSON 所在的任务文件夹"));

    const QList<QPushButton*> workflowButtons = {
        importMhaButton, convertRawButton,
        saveRunButton, applyResultButton, openDirButton
    };
    for (QPushButton* button : workflowButtons) {
        button->setMinimumHeight(38);
        button->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
    }
    QFont primaryButtonFont = saveRunButton->font();
    primaryButtonFont.setBold(true);
    saveRunButton->setFont(primaryButtonFont);

    topBarLayout->addWidget(new QLabel(QStringLiteral("当前任务配置"), topBar), 0, 0);
    topBarLayout->addWidget(m_configPathEdit, 0, 1, 1, 5);
    topBarLayout->addWidget(importMhaButton, 1, 1);
    topBarLayout->addWidget(convertRawButton, 1, 2);
    topBarLayout->addWidget(saveRunButton, 1, 3);
    topBarLayout->addWidget(applyResultButton, 1, 4);
    topBarLayout->addWidget(openDirButton, 1, 5);
    topBarLayout->setColumnStretch(1, 1);
    topBarLayout->setColumnStretch(2, 1);
    topBarLayout->setColumnStretch(3, 1);
    topBarLayout->setColumnStretch(4, 1);
    topBarLayout->setColumnStretch(5, 1);

    rootLayout->addWidget(topBar);

    auto* scrollArea = new QScrollArea(this);
    scrollArea->setWidgetResizable(true);
    scrollArea->setFrameShape(QFrame::NoFrame);
    rootLayout->addWidget(scrollArea, 1);

    auto* scrollContent = new QWidget(scrollArea);
    auto* contentLayout = new QVBoxLayout(scrollContent);
    contentLayout->setContentsMargins(0, 0, 12, 0);
    contentLayout->setSpacing(8);

    auto createPathRow = [this, scrollContent](QLineEdit*& edit,
                                                const QString& placeholder,
                                                const QString& buttonText) {
        auto* row = new QWidget(scrollContent);
        auto* rowLayout = new QHBoxLayout(row);
        rowLayout->setContentsMargins(0, 0, 6, 0);
        rowLayout->setSpacing(8);

        edit = new QLineEdit(row);
        edit->setPlaceholderText(placeholder);
        edit->setMinimumWidth(180);

        auto* browseButton = new QPushButton(buttonText, row);
        browseButton->setMinimumWidth(104);

        rowLayout->addWidget(edit, 1);
        rowLayout->addWidget(browseButton);

        return std::pair<QWidget*, QPushButton*>(row, browseButton);
    };

    auto* inputGroup = new QGroupBox(QStringLiteral("输入与输出"), scrollContent);
    auto* inputForm = new QFormLayout(inputGroup);
    inputForm->setLabelAlignment(Qt::AlignRight);
    inputForm->setFormAlignment(Qt::AlignLeft | Qt::AlignTop);
    inputForm->setFieldGrowthPolicy(QFormLayout::AllNonFixedFieldsGrow);
    inputForm->setHorizontalSpacing(10);
    inputForm->setVerticalSpacing(8);

    m_mhaDirEdit = new QLineEdit(inputGroup);
    m_mhaDirEdit->setReadOnly(true);
    m_mhaDirEdit->setPlaceholderText(QStringLiteral("请先点击“导入采集 MHA”选择目录"));
    inputForm->addRow(QStringLiteral("MHA 目录"), m_mhaDirEdit);

    m_modeEdit = new QLineEdit(inputGroup);
    m_modeEdit->setPlaceholderText(QStringLiteral("例如 raw"));
    inputForm->addRow(QStringLiteral("输入模式"), m_modeEdit);

    auto [inputDirRow, inputDirBrowse] = createPathRow(
        m_inputDirEdit,
        QStringLiteral("请选择原始数据目录..."),
        QStringLiteral("选择目录"));
    inputForm->addRow(QStringLiteral("原始数据目录"), inputDirRow);
    m_inputDirEdit->setReadOnly(true);
    inputDirBrowse->hide();

    m_rawPatternEdit = new QLineEdit(inputGroup);
    m_rawPatternEdit->setPlaceholderText(QStringLiteral("例如 %04d_average.raw"));
    inputForm->addRow(QStringLiteral("RAW 文件模式"), m_rawPatternEdit);

    auto [resultJsonRow, resultJsonBrowse] = createPathRow(
        m_resultJsonEdit,
        QStringLiteral("请选择结果 JSON 保存位置..."),
        QStringLiteral("选择 JSON"));
    inputForm->addRow(QStringLiteral("结果 JSON"), resultJsonRow);
    m_resultJsonEdit->setReadOnly(true);
    resultJsonBrowse->hide();

    auto [pointsCsvRow, pointsCsvBrowse] = createPathRow(
        m_pointsCsvEdit,
        QStringLiteral("请选择特征点 CSV 保存位置..."),
        QStringLiteral("选择 CSV"));
    inputForm->addRow(QStringLiteral("特征点 CSV"), pointsCsvRow);
    m_pointsCsvEdit->setReadOnly(true);
    pointsCsvBrowse->hide();

    contentLayout->addWidget(inputGroup);

    auto* detectorGroup = new QGroupBox(QStringLiteral("探测器参数"), scrollContent);
    auto* detectorForm = new QFormLayout(detectorGroup);
    detectorForm->setLabelAlignment(Qt::AlignRight);
    detectorForm->setHorizontalSpacing(10);
    detectorForm->setVerticalSpacing(8);

    m_rowsSpin = new QSpinBox(detectorGroup);
    m_rowsSpin->setRange(1, 100000);
    detectorForm->addRow(QStringLiteral("行数"), m_rowsSpin);

    m_colsSpin = new QSpinBox(detectorGroup);
    m_colsSpin->setRange(1, 100000);
    detectorForm->addRow(QStringLiteral("列数"), m_colsSpin);

    m_duSpin = new QDoubleSpinBox(detectorGroup);
    m_duSpin->setRange(0.0001, 1000.0);
    m_duSpin->setDecimals(4);
    m_duSpin->setSingleStep(0.0001);
    detectorForm->addRow(QStringLiteral("像素尺寸 Du"), m_duSpin);

    m_dvSpin = new QDoubleSpinBox(detectorGroup);
    m_dvSpin->setRange(0.0001, 1000.0);
    m_dvSpin->setDecimals(4);
    m_dvSpin->setSingleStep(0.0001);
    detectorForm->addRow(QStringLiteral("像素尺寸 Dv"), m_dvSpin);

    contentLayout->addWidget(detectorGroup);

    auto* acquisitionGroup = new QGroupBox(QStringLiteral("采集参数"), scrollContent);
    auto* acquisitionForm = new QFormLayout(acquisitionGroup);
    acquisitionForm->setLabelAlignment(Qt::AlignRight);
    acquisitionForm->setHorizontalSpacing(10);
    acquisitionForm->setVerticalSpacing(8);

    m_projectionCountSpin = new QSpinBox(acquisitionGroup);
    m_projectionCountSpin->setRange(1, 100000);
    m_projectionCountSpin->setToolTip(
        QStringLiteral("从现有投影中等间隔抽取的校正张数。例如现有 360 张，输入 60 表示每 6 张取 1 张。"));
    acquisitionForm->addRow(QStringLiteral("校正投影数（等间隔抽取）"), m_projectionCountSpin);

    m_angleStepSpin = new QDoubleSpinBox(acquisitionGroup);
    m_angleStepSpin->setRange(0.0001, 3600.0);
    m_angleStepSpin->setDecimals(4);
    m_angleStepSpin->setSingleStep(0.1);
    m_angleStepSpin->setReadOnly(true);
    m_angleStepSpin->setButtonSymbols(QAbstractSpinBox::NoButtons);
    m_angleStepSpin->setToolTip(QStringLiteral("由源 MHA 数量 / 校正投影数自动计算，不支持手动修改"));
    acquisitionForm->addRow(QStringLiteral("角度步长 (deg)"), m_angleStepSpin);

    m_directionCombo = new QComboBox(acquisitionGroup);
    m_directionCombo->addItem(QStringLiteral("正向"), 1);
    m_directionCombo->addItem(QStringLiteral("反向"), -1);
    acquisitionForm->addRow(QStringLiteral("方向"), m_directionCombo);

    contentLayout->addWidget(acquisitionGroup);

    auto* phantomGroup = new QGroupBox(QStringLiteral("Phantom 参数"), scrollContent);
    auto* phantomForm = new QFormLayout(phantomGroup);
    phantomForm->setLabelAlignment(Qt::AlignRight);
    phantomForm->setHorizontalSpacing(10);
    phantomForm->setVerticalSpacing(8);

    m_ballCountSpin = new QSpinBox(phantomGroup);
    m_ballCountSpin->setRange(1, 1000);
    phantomForm->addRow(QStringLiteral("球数量"), m_ballCountSpin);

    m_ballSpacingSpin = new QDoubleSpinBox(phantomGroup);
    m_ballSpacingSpin->setRange(0.0001, 1000.0);
    m_ballSpacingSpin->setDecimals(4);
    m_ballSpacingSpin->setSingleStep(0.1);
    phantomForm->addRow(QStringLiteral("球间距 (mm)"), m_ballSpacingSpin);

    contentLayout->addWidget(phantomGroup);

    auto* featureGroup = new QGroupBox(QStringLiteral("特征提取参数"), scrollContent);
    auto* featureForm = new QFormLayout(featureGroup);
    featureForm->setLabelAlignment(Qt::AlignRight);
    featureForm->setHorizontalSpacing(10);
    featureForm->setVerticalSpacing(8);

    m_thresholdSpin = new QDoubleSpinBox(featureGroup);
    m_thresholdSpin->setRange(0.0, 1.0);
    m_thresholdSpin->setDecimals(4);
    m_thresholdSpin->setSingleStep(0.01);
    featureForm->addRow(QStringLiteral("阈值"), m_thresholdSpin);

    m_medianPreSizeSpin = new QSpinBox(featureGroup);
    m_medianPreSizeSpin->setRange(1, 999);
    featureForm->addRow(QStringLiteral("预处理中值核"), m_medianPreSizeSpin);

    m_medianBinarySizeSpin = new QSpinBox(featureGroup);
    m_medianBinarySizeSpin->setRange(1, 999);
    featureForm->addRow(QStringLiteral("二值中值核"), m_medianBinarySizeSpin);

    m_topMaskRowsSpin = new QSpinBox(featureGroup);
    m_topMaskRowsSpin->setRange(0, 10000);
    featureForm->addRow(QStringLiteral("顶部屏蔽行数"), m_topMaskRowsSpin);

    m_bottomMaskRowsSpin = new QSpinBox(featureGroup);
    m_bottomMaskRowsSpin->setRange(0, 10000);
    featureForm->addRow(QStringLiteral("底部屏蔽行数"), m_bottomMaskRowsSpin);

    m_minComponentAreaSpin = new QSpinBox(featureGroup);
    m_minComponentAreaSpin->setRange(0, 10000000);
    featureForm->addRow(QStringLiteral("最小连通域面积"), m_minComponentAreaSpin);

    m_maxComponentAreaSpin = new QSpinBox(featureGroup);
    m_maxComponentAreaSpin->setRange(0, 10000000);
    featureForm->addRow(QStringLiteral("最大连通域面积"), m_maxComponentAreaSpin);

    m_columnOutlierToleranceSpin = new QSpinBox(featureGroup);
    m_columnOutlierToleranceSpin->setRange(0, 100000);
    featureForm->addRow(QStringLiteral("列异常容差"), m_columnOutlierToleranceSpin);

    contentLayout->addWidget(featureGroup);

    contentLayout->addStretch(1);
    scrollArea->setWidget(scrollContent);

    auto* bottomBar = new QWidget(this);
    auto* bottomLayout = new QVBoxLayout(bottomBar);
    bottomLayout->setContentsMargins(0, 0, 0, 0);
    bottomLayout->setSpacing(6);

    m_statusLabel = new QLabel(QStringLiteral("就绪"), bottomBar);
    bottomLayout->addWidget(m_statusLabel);

    auto* outputAndResultSplitter = new QSplitter(Qt::Horizontal, bottomBar);
    outputAndResultSplitter->setObjectName(QStringLiteral("correctionOutputSplitter"));
    outputAndResultSplitter->setChildrenCollapsible(false);
    outputAndResultSplitter->setHandleWidth(8);

    auto* outputGroup = new QGroupBox(QStringLiteral("运行日志"), outputAndResultSplitter);
    auto* outputLayout = new QVBoxLayout(outputGroup);
    outputLayout->setContentsMargins(8, 10, 8, 8);
    outputLayout->setSpacing(6);
    auto* outputHint = new QLabel(
        QStringLiteral("厂商程序输出与错误信息（stdout / stderr）"), outputGroup);
    outputHint->setWordWrap(true);
    outputLayout->addWidget(outputHint);
    m_outputText = new QPlainTextEdit(outputGroup);
    m_outputText->setReadOnly(true);
    m_outputText->setMinimumHeight(170);
    outputLayout->addWidget(m_outputText, 1);

    auto* resultGroup = new QGroupBox(QStringLiteral("矫正结果 JSON"), outputAndResultSplitter);
    auto* resultLayout = new QVBoxLayout(resultGroup);
    resultLayout->setContentsMargins(8, 10, 8, 8);
    resultLayout->setSpacing(6);
    auto* previewHeaderRow = new QWidget(resultGroup);
    auto* previewHeaderLayout = new QHBoxLayout(previewHeaderRow);
    previewHeaderLayout->setContentsMargins(0, 0, 0, 0);
    previewHeaderLayout->setSpacing(8);
    previewHeaderLayout->addWidget(
        new QLabel(QStringLiteral("读取“结果 JSON”路径中的当前内容"), previewHeaderRow));
    auto* refreshPreviewBtn = new QPushButton(QStringLiteral("重新读取结果"), previewHeaderRow);
    refreshPreviewBtn->setToolTip(QStringLiteral("从磁盘重新读取当前结果 JSON，不会重新运行矫正"));
    previewHeaderLayout->addStretch(1);
    previewHeaderLayout->addWidget(refreshPreviewBtn);
    resultLayout->addWidget(previewHeaderRow);

    m_resultJsonPreview = new QPlainTextEdit(resultGroup);
    m_resultJsonPreview->setReadOnly(true);
    m_resultJsonPreview->setMinimumHeight(170);
    m_resultJsonPreview->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    resultLayout->addWidget(m_resultJsonPreview, 1);

    outputAndResultSplitter->addWidget(outputGroup);
    outputAndResultSplitter->addWidget(resultGroup);
    outputAndResultSplitter->setStretchFactor(0, 1);
    outputAndResultSplitter->setStretchFactor(1, 1);
    outputAndResultSplitter->setSizes({700, 700});
    bottomLayout->addWidget(outputAndResultSplitter, 1);
    rootLayout->addWidget(bottomBar);

    connect(convertRawButton, &QPushButton::clicked, this, &SystemCorrectWidget::convertRaw);
    connect(saveRunButton, &QPushButton::clicked, this, &SystemCorrectWidget::saveAndRun);
    connect(importMhaButton, &QPushButton::clicked, this, &SystemCorrectWidget::importMhaSession);
    connect(applyResultButton, &QPushButton::clicked, this, &SystemCorrectWidget::applyResultToReconstruction);
    connect(openDirButton, &QPushButton::clicked, this, &SystemCorrectWidget::onOpenToolDir);
    connect(refreshPreviewBtn, &QPushButton::clicked, this, &SystemCorrectWidget::refreshResultJsonPreview);
    connect(m_projectionCountSpin, qOverload<int>(&QSpinBox::valueChanged),
            this, [this](int) { updateDerivedAcquisitionFields(); });

    const auto numericInputs = findChildren<QAbstractSpinBox*>();
    for (QAbstractSpinBox* input : numericInputs) {
        input->installEventFilter(this);
    }
}

void SystemCorrectWidget::setDefaults()
{
    // 默认值采用当前 1x1 实际成像尺寸；任务路径由用户选择或从 MHA 会话自动生成。
    m_modeEdit->setText(QStringLiteral("raw"));
    m_mhaDirEdit->clear();
    m_inputDirEdit->clear();
    m_rawPatternEdit->setText(QStringLiteral("%04d_average.raw"));
    m_resultJsonEdit->clear();
    m_pointsCsvEdit->clear();

    setSpinValue(m_rowsSpin, 2813);
    setSpinValue(m_colsSpin, 2340);
    setDoubleValue(m_duSpin, 0.0498);
    setDoubleValue(m_dvSpin, 0.0498);

    setSpinValue(m_projectionCountSpin, 360);
    setDoubleValue(m_angleStepSpin, 1.0);
    m_directionCombo->setCurrentIndex(0);

    setSpinValue(m_ballCountSpin, 8);
    setDoubleValue(m_ballSpacingSpin, 7.8);

    setDoubleValue(m_thresholdSpin, 0.1);
    setSpinValue(m_medianPreSizeSpin, 5);
    setSpinValue(m_medianBinarySizeSpin, 3);
    setSpinValue(m_topMaskRowsSpin, 3);
    setSpinValue(m_bottomMaskRowsSpin, 0);
    setSpinValue(m_minComponentAreaSpin, 500);
    setSpinValue(m_maxComponentAreaSpin, 2000);
    setSpinValue(m_columnOutlierToleranceSpin, 200);
    updateConfigPathDisplay();
}

void SystemCorrectWidget::setStatus(const QString& text, bool error)
{
    if (!m_statusLabel) {
        return;
    }

    m_statusLabel->setText(text);
    m_statusLabel->setStyleSheet(QStringLiteral("font-weight: 600; color: %1;")
                                     .arg(error ? QStringLiteral("#dc2626")
                                                : QStringLiteral("#15803d")));
}

void SystemCorrectWidget::appendLog(const QString& text)
{
    if (!m_outputText) {
        return;
    }

    m_outputText->appendPlainText(QStringLiteral("[%1] %2").arg(timeTag(), text));
}

QString SystemCorrectWidget::applicationDirPath() const
{
    return QDir::cleanPath(QCoreApplication::applicationDirPath());
}

QString SystemCorrectWidget::taskDirPath() const
{
    const QString resultPath = m_resultJsonEdit ? m_resultJsonEdit->text().trimmed() : QString();
    if (!resultPath.isEmpty()) {
        const QString absoluteResult = QDir::isAbsolutePath(resultPath)
                                           ? QDir::cleanPath(resultPath)
                                           : QDir(applicationDirPath()).absoluteFilePath(resultPath);
        return QFileInfo(absoluteResult).absolutePath();
    }

    const QString pointsPath = m_pointsCsvEdit ? m_pointsCsvEdit->text().trimmed() : QString();
    if (!pointsPath.isEmpty()) {
        const QString absolutePoints = QDir::isAbsolutePath(pointsPath)
                                           ? QDir::cleanPath(pointsPath)
                                           : QDir(applicationDirPath()).absoluteFilePath(pointsPath);
        return QFileInfo(absolutePoints).absolutePath();
    }

    return {};
}

QString SystemCorrectWidget::configFilePath() const
{
    const QString taskDir = taskDirPath();
    return taskDir.isEmpty()
               ? QString()
               : QDir(taskDir).filePath(QStringLiteral("geo_config.json"));
}

QString SystemCorrectWidget::exePath() const
{
    return QDir(applicationDirPath()).filePath(QStringLiteral("hdcbct_geo_correct.exe"));
}

QString SystemCorrectWidget::resolveTaskPath(const QString& path) const
{
    if (path.trimmed().isEmpty()) {
        return {};
    }

    if (QDir::isAbsolutePath(path)) {
        return QDir::cleanPath(path);
    }

    const QString baseDir = taskDirPath().isEmpty() ? applicationDirPath() : taskDirPath();
    return QDir::cleanPath(QDir(baseDir).absoluteFilePath(path));
}

QString SystemCorrectWidget::absolutePathWrittenToConfigJson(const QString& fieldText) const
{
    const QString trimmed = fieldText.trimmed();
    if (trimmed.isEmpty()) {
        return {};
    }
    const QString abs = resolveTaskPath(trimmed);
    return QDir::fromNativeSeparators(abs);
}

QString SystemCorrectWidget::displayPathFromLoadedConfig(const QString& storedPath) const
{
    const QString trimmed = storedPath.trimmed();
    if (trimmed.isEmpty()) {
        return {};
    }

    return QDir::isAbsolutePath(trimmed)
               ? QDir::cleanPath(trimmed)
               : resolveTaskPath(trimmed);
}

void SystemCorrectWidget::updateConfigPathDisplay()
{
    if (!m_configPathEdit) {
        return;
    }
    const QString path = configFilePath();
    m_configPathEdit->setText(path.isEmpty()
                                  ? QStringLiteral("请先导入 MHA 目录")
                                  : QDir::toNativeSeparators(path));
}

void SystemCorrectWidget::refreshResultJsonPreview()
{
    if (!m_resultJsonPreview || !m_resultJsonEdit) {
        return;
    }

    const QString rel = m_resultJsonEdit->text().trimmed();
    if (rel.isEmpty()) {
        m_resultJsonPreview->setPlainText(QStringLiteral("(未设置结果 JSON 路径)"));
        return;
    }

    const QString absPath = resolveTaskPath(rel);
    const QFileInfo fileInfo(absPath);
    if (!fileInfo.exists()) {
        m_resultJsonPreview->setPlainText(
            QStringLiteral("(文件不存在，工具运行成功写入后可刷新预览)\n\n绝对路径：\n") + absPath);
        return;
    }

    QFile file(absPath);
    if (!file.open(QIODevice::ReadOnly)) {
        m_resultJsonPreview->setPlainText(
            QStringLiteral("无法读取：%1").arg(file.errorString()));
        return;
    }

    const QByteArray raw = file.readAll();
    QJsonParseError err{};
    const QJsonDocument doc = QJsonDocument::fromJson(raw, &err);
    if (err.error == QJsonParseError::NoError && doc.isObject()) {
        m_resultJsonPreview->setPlainText(QString::fromUtf8(
            QJsonDocument(doc.object()).toJson(QJsonDocument::Indented)));
        return;
    }
    if (err.error == QJsonParseError::NoError && doc.isArray()) {
        m_resultJsonPreview->setPlainText(QString::fromUtf8(
            QJsonDocument(doc.array()).toJson(QJsonDocument::Indented)));
        return;
    }

    m_resultJsonPreview->setPlainText(QString::fromUtf8(raw));
}

void SystemCorrectWidget::importMhaSession()
{
    const QString sessionDirPath = QFileDialog::getExistingDirectory(
        this,
        QStringLiteral("选择 MHA 联动采集会话目录"),
        QString());
    if (sessionDirPath.isEmpty()) {
        return;
    }

    QString error;
    if (!configureMhaSessionDirectory(sessionDirPath, &error)) {
        QMessageBox::warning(this, QStringLiteral("导入 MHA 失败"), error);
        appendLog(QStringLiteral("导入 MHA 失败: %1").arg(error));
        setStatus(QStringLiteral("导入 MHA 失败"), true);
    }
}

void SystemCorrectWidget::applyResultToReconstruction()
{
    QJsonObject result;
    QString error;
    if (!readCurrentResultJson(&result, &error)) {
        QMessageBox::warning(this, QStringLiteral("应用失败"), error);
        return;
    }

    emit correctionResultReady(result, m_directionCombo->currentData().toInt());
    appendLog(QStringLiteral("已发送矫正结果到重建页面。"));
    setStatus(QStringLiteral("矫正结果已发送到重建页面"));
}

bool SystemCorrectWidget::configureMhaSessionDirectory(const QString& sessionDirPath, QString* error)
{
    const QList<MhaProjectionFile> mhaFiles = collectMhaProjectionFiles(sessionDirPath);
    if (mhaFiles.isEmpty()) {
        if (error) {
            *error = QStringLiteral("目录中没有 proj_*.mha 文件: %1").arg(sessionDirPath);
        }
        return false;
    }

    MhaHeader referenceHeader;
    if (!readMhaHeader(mhaFiles.first().filePath, &referenceHeader, error)) {
        return false;
    }

    const QString cleanSessionDir = QDir::cleanPath(sessionDirPath);
    const QString taskDir = QDir(cleanSessionDir).filePath(QStringLiteral("geo_correct"));
    if (!QDir().mkpath(taskDir)) {
        if (error) {
            *error = QStringLiteral("无法创建几何矫正结果目录: %1").arg(taskDir);
        }
        return false;
    }

    m_mhaSessionDir = cleanSessionDir;
    m_sourceProjectionCount = mhaFiles.size();
    m_mhaDirEdit->setText(cleanSessionDir);
    m_modeEdit->setText(QStringLiteral("raw"));
    m_rawPatternEdit->setText(QStringLiteral("%04d_average.raw"));
    m_resultJsonEdit->setText(QDir(taskDir).filePath(QStringLiteral("geo.json")));
    m_pointsCsvEdit->setText(QDir(taskDir).filePath(QStringLiteral("point.csv")));
    setSpinValue(m_rowsSpin, referenceHeader.height);
    setSpinValue(m_colsSpin, referenceHeader.width);
    setSpinValue(m_projectionCountSpin, m_sourceProjectionCount);
    updateDerivedAcquisitionFields();
    updateConfigPathDisplay();

    QString manifestMessage;
    summarizeLinkedManifest(cleanSessionDir, m_sourceProjectionCount, &manifestMessage);
    if (!manifestMessage.isEmpty()) {
        appendLog(manifestMessage);
    }

    refreshResultJsonPreview();
    appendLog(QStringLiteral("已导入 MHA 目录（尚未转换 RAW）: %1").arg(cleanSessionDir));
    appendLog(QStringLiteral("发现 %1 张 MHA，尺寸 %2 x %3，ElementType=%4；任务目录=%5。")
                  .arg(m_sourceProjectionCount)
                  .arg(referenceHeader.width)
                  .arg(referenceHeader.height)
                  .arg(referenceHeader.elementType)
                  .arg(taskDir));
    setStatus(QStringLiteral("MHA 已导入，请确认参数后点击“转换 RAW”"));
    return true;
}

bool SystemCorrectWidget::preparedRawMatchesCurrentConfig(QString* reason) const
{
    QFile configFile(configFilePath());
    if (!configFile.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (reason) {
            *reason = QStringLiteral("尚无可复用的 geo_config.json");
        }
        return false;
    }

    QJsonParseError parseError{};
    const QJsonDocument document = QJsonDocument::fromJson(configFile.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        if (reason) {
            *reason = QStringLiteral("现有 geo_config.json 无法解析");
        }
        return false;
    }

    const QJsonObject root = document.object();
    const QJsonObject input = nestedObject(root, "input");
    const QJsonObject detector = nestedObject(root, "detector");
    const QJsonObject acquisition = nestedObject(root, "acquisition");
    const QString configuredRawDir = QDir::cleanPath(jsonString(input, "data_dir"));
    const QString currentRawDir = QDir::cleanPath(resolveTaskPath(m_inputDirEdit->text()));
    const bool parametersMatch =
        configuredRawDir.compare(currentRawDir, Qt::CaseInsensitive) == 0 &&
        jsonInt(detector, "rows") == m_rowsSpin->value() &&
        jsonInt(detector, "cols") == m_colsSpin->value() &&
        jsonInt(acquisition, "projection_count") == m_projectionCountSpin->value() &&
        qAbs(jsonDouble(acquisition, "angle_step_deg") - m_angleStepSpin->value()) < 1e-6;
    if (!parametersMatch) {
        if (reason) {
            *reason = QStringLiteral("现有配置的 RAW 路径、探测器尺寸或采集参数与当前页面不一致");
        }
        return false;
    }

    QString rawError;
    if (!validateRawInputs(&rawError)) {
        if (reason) {
            *reason = rawError;
        }
        return false;
    }

    if (reason) {
        *reason = QStringLiteral("现有 RAW 目录及 geo_config.json 与当前采集参数匹配");
    }
    return true;
}

bool SystemCorrectWidget::convertConfiguredMhaToRaw(QString* error)
{
    if (m_mhaSessionDir.isEmpty() || m_sourceProjectionCount <= 0) {
        if (error) {
            *error = QStringLiteral("请先导入包含 proj_*.mha 的目录。");
        }
        return false;
    }

    const QList<MhaProjectionFile> mhaFiles = collectMhaProjectionFiles(m_mhaSessionDir);
    if (mhaFiles.size() != m_sourceProjectionCount) {
        if (error) {
            *error = QStringLiteral("MHA 文件数量已从 %1 变为 %2，请重新导入目录后再转换。")
                         .arg(m_sourceProjectionCount)
                         .arg(mhaFiles.size());
        }
        return false;
    }

    const int requestedCount = m_projectionCountSpin->value();
    if (requestedCount > m_sourceProjectionCount ||
        m_sourceProjectionCount % requestedCount != 0) {
        if (error) {
            *error = QStringLiteral(
                         "校正投影数必须能整除源 MHA 数量。当前源文件 %1 张，校正投影数 %2。")
                         .arg(m_sourceProjectionCount)
                         .arg(requestedCount);
        }
        return false;
    }

    QString validationError;
    if (!validateConfig(&validationError, false)) {
        if (error) {
            *error = validationError;
        }
        return false;
    }

    QString cacheReason;
    if (preparedRawMatchesCurrentConfig(&cacheReason)) {
        appendLog(QStringLiteral("跳过 RAW 转换：%1。").arg(cacheReason));
        if (!saveConfigFile(configFilePath(), error)) {
            return false;
        }
        setStatus(QStringLiteral("RAW 与当前参数匹配，已直接复用"));
        return true;
    }
    appendLog(QStringLiteral("需要转换 RAW：%1。").arg(cacheReason));

    MhaHeader referenceHeader;
    if (!readMhaHeader(mhaFiles.first().filePath, &referenceHeader, error)) {
        return false;
    }

    RawPatternInfo patternInfo;
    if (!parseRawPattern(m_rawPatternEdit->text().trimmed(), &patternInfo)) {
        if (error) {
            *error = QStringLiteral("RAW 文件模式无效。");
        }
        return false;
    }

    const QString rawOutputDirPath = resolveTaskPath(m_inputDirEdit->text());
    if (!QDir().mkpath(rawOutputDirPath)) {
        if (error) {
            *error = QStringLiteral("无法创建 RAW 目录: %1").arg(rawOutputDirPath);
        }
        return false;
    }

    const int samplingStride = m_sourceProjectionCount / requestedCount;
    const qint64 expectedRawBytes = static_cast<qint64>(referenceHeader.width) *
                                    static_cast<qint64>(referenceHeader.height) * 4;
    QDir rawOutputDir(rawOutputDirPath);
    int reusedCount = 0;
    int convertedCount = 0;
    appendLog(QStringLiteral("开始转换 RAW：源 %1 张，抽取 %2 张，间隔 %3，输出 %4。")
                  .arg(m_sourceProjectionCount)
                  .arg(requestedCount)
                  .arg(samplingStride)
                  .arg(rawOutputDirPath));

    for (int i = 0; i < requestedCount; ++i) {
        const QFileInfo sourceInfo(mhaFiles.at(i * samplingStride).filePath);
        const QString rawPath = rawOutputDir.filePath(formatRawFileName(patternInfo, i));
        const QFileInfo rawInfo(rawPath);
        const bool cacheIsValid = rawInfo.exists() && rawInfo.isFile() &&
                                  rawInfo.size() == expectedRawBytes &&
                                  rawInfo.lastModified() >= sourceInfo.lastModified();
        if (cacheIsValid) {
            ++reusedCount;
        } else {
            if (!convertMhaFileToRaw(sourceInfo.absoluteFilePath(), rawPath,
                                     referenceHeader, error)) {
                return false;
            }
            ++convertedCount;
        }

        setStatus(QStringLiteral("RAW 转换中: %1/%2").arg(i + 1).arg(requestedCount));
        if (i == 0 || (i + 1) % 10 == 0 || i + 1 == requestedCount) {
            appendLog(QStringLiteral("RAW 转换进度: %1/%2").arg(i + 1).arg(requestedCount));
        }
        QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    }

    QString rawValidationError;
    if (!validateRawInputs(&rawValidationError)) {
        if (error) {
            *error = QStringLiteral("RAW 转换后校验失败：%1").arg(rawValidationError);
        }
        return false;
    }

    if (!saveConfigFile(configFilePath(), error)) {
        return false;
    }
    appendLog(QStringLiteral("RAW 转换完成：复用 %1 张，新转换 %2 张；配置已写入 %3。")
                  .arg(reusedCount)
                  .arg(convertedCount)
                  .arg(configFilePath()));
    setStatus(QStringLiteral("RAW 转换完成，可以开始几何矫正"));
    return true;
}

void SystemCorrectWidget::convertRaw()
{
    QString error;
    setEnabled(false);
    QApplication::setOverrideCursor(Qt::WaitCursor);
    setStatus(QStringLiteral("正在检查并转换 RAW..."));
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);

    const bool ok = convertConfiguredMhaToRaw(&error);

    QApplication::restoreOverrideCursor();
    setEnabled(true);
    QCoreApplication::processEvents(QEventLoop::ExcludeUserInputEvents);
    if (!ok) {
        QMessageBox::warning(this, QStringLiteral("转换 RAW 失败"), error);
        appendLog(QStringLiteral("转换 RAW 失败: %1").arg(error));
        setStatus(QStringLiteral("转换 RAW 失败"), true);
    }
}

bool SystemCorrectWidget::summarizeLinkedManifest(const QString& sessionDirPath,
                                                  int projectionCount,
                                                  QString* error)
{
    const QString manifestPath =
        QDir(sessionDirPath).filePath(QStringLiteral("linked_acquisition_manifest.json"));
    QFile file(manifestPath);
    if (!file.exists()) {
        if (error) {
            *error = QStringLiteral("未找到 linked_acquisition_manifest.json，跳过电机角度预检。");
        }
        return true;
    }

    if (!file.open(QIODevice::ReadOnly)) {
        if (error) {
            *error = QStringLiteral("无法读取 manifest，跳过电机角度预检: %1").arg(file.errorString());
        }
        return true;
    }

    QJsonParseError parseError{};
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
        if (error) {
            *error = QStringLiteral("manifest 不是有效 JSON，跳过电机角度预检。");
        }
        return true;
    }

    const QJsonObject root = doc.object();
    const QJsonArray frames = root.value(QStringLiteral("frames")).toArray();
    QStringList messages;
    messages << QStringLiteral("manifest: completed=%1, projection_count=%2, saved_count=%3, frames=%4")
                    .arg(root.value(QStringLiteral("completed")).toBool() ? QStringLiteral("true")
                                                                          : QStringLiteral("false"))
                    .arg(root.value(QStringLiteral("projection_count")).toInt())
                    .arg(root.value(QStringLiteral("saved_count")).toInt())
                    .arg(frames.size());

    const double scanAngleDeg = root.value(QStringLiteral("scan_angle_deg")).toDouble(0.0);
    const double angleStepDeg = root.value(QStringLiteral("angle_step_deg")).toDouble(0.0);
    if (scanAngleDeg > 0.0 || angleStepDeg > 0.0) {
        messages << QStringLiteral("manifest: scan_angle_deg=%1, angle_step_deg=%2")
                        .arg(QString::number(scanAngleDeg, 'f', 4))
                        .arg(QString::number(angleStepDeg, 'f', 4));
    }

    if (frames.size() != projectionCount) {
        messages << QStringLiteral("警告: manifest 帧数与 MHA 数量不一致。");
    }

    bool hasActual = false;
    double minActual = 0.0;
    double maxActual = 0.0;
    for (const QJsonValue& value : frames) {
        const QJsonObject frame = value.toObject();
        if (!frame.contains(QStringLiteral("motor_actual"))) {
            continue;
        }
        const double actual = frame.value(QStringLiteral("motor_actual")).toDouble();
        if (!hasActual) {
            minActual = actual;
            maxActual = actual;
            hasActual = true;
        } else {
            minActual = qMin(minActual, actual);
            maxActual = qMax(maxActual, actual);
        }
    }

    if (hasActual) {
        messages << QStringLiteral("manifest: motor_actual 范围 [%1, %2]")
                        .arg(QString::number(minActual, 'f', 3))
                        .arg(QString::number(maxActual, 'f', 3));
        if (projectionCount > 1 && qAbs(maxActual - minActual) < 0.001) {
            messages << QStringLiteral("警告: motor_actual 几乎不变，请确认电机实际完成旋转。");
        }
    }

    if (error) {
        *error = messages.join(QLatin1Char('\n'));
    }
    return true;
}

bool SystemCorrectWidget::readCurrentResultJson(QJsonObject* result, QString* error) const
{
    const QString resultPath = resolveTaskPath(m_resultJsonEdit->text().trimmed());
    if (resultPath.isEmpty()) {
        if (error) {
            *error = QStringLiteral("结果 JSON 路径为空。");
        }
        return false;
    }

    QFile file(resultPath);
    if (!file.open(QIODevice::ReadOnly)) {
        if (error) {
            *error = QStringLiteral("无法读取结果 JSON: %1").arg(resultPath);
        }
        return false;
    }

    QJsonParseError parseError{};
    const QJsonDocument doc = QJsonDocument::fromJson(file.readAll(), &parseError);
    if (parseError.error != QJsonParseError::NoError || !doc.isObject()) {
        if (error) {
            *error = QStringLiteral("结果 JSON 解析失败: %1").arg(parseError.errorString());
        }
        return false;
    }

    if (result) {
        *result = doc.object();
    }
    return true;
}

bool SystemCorrectWidget::loadConfigFile(const QString& path, QString* error)
{
    QFile file(path);
    if (!file.exists()) {
        if (error) {
            *error = QStringLiteral("配置文件不存在: %1").arg(path);
        }
        return false;
    }

    if (!file.open(QIODevice::ReadOnly | QIODevice::Text)) {
        if (error) {
            *error = QStringLiteral("无法打开配置文件: %1").arg(file.errorString());
        }
        return false;
    }

    const QByteArray content = file.readAll();
    QJsonParseError parseError{};
    const QJsonDocument document = QJsonDocument::fromJson(content, &parseError);
    if (parseError.error != QJsonParseError::NoError || !document.isObject()) {
        if (error) {
            *error = QStringLiteral("JSON 解析失败: %1").arg(parseError.errorString());
        }
        return false;
    }

    applyJson(document.object(), error);
    return !error || error->isEmpty();
}

bool SystemCorrectWidget::saveConfigFile(const QString& path, QString* error) const
{
    const QString validationMessage = [this]() {
        QString message;
        return validateConfig(&message, false) ? QString() : message;
    }();

    if (!validationMessage.isEmpty()) {
        if (error) {
            *error = validationMessage;
        }
        return false;
    }

    const QJsonDocument document(buildJson());
    const QDir dir = QFileInfo(path).dir();
    if (!dir.exists() && !QDir().mkpath(dir.absolutePath())) {
        if (error) {
            *error = QStringLiteral("无法创建配置目录: %1").arg(dir.absolutePath());
        }
        return false;
    }

    QSaveFile file(path);
    if (!file.open(QIODevice::WriteOnly | QIODevice::Text)) {
        if (error) {
            *error = QStringLiteral("无法写入配置文件: %1").arg(file.errorString());
        }
        return false;
    }

    const QByteArray json = document.toJson(QJsonDocument::Indented);
    if (file.write(json) != json.size() || !file.commit()) {
        if (error) {
            *error = QStringLiteral("配置文件原子写入失败: %1").arg(file.errorString());
        }
        return false;
    }
    return true;
}

bool SystemCorrectWidget::validateConfig(QString* error, bool strictPaths) const
{
    const auto fail = [&](const QString& message) {
        if (error) {
            *error = message;
        }
        return false;
    };

    if (m_modeEdit->text().trimmed().isEmpty()) {
        return fail(QStringLiteral("输入模式不能为空。"));
    }

    const QString inputDir = resolveTaskPath(m_inputDirEdit->text().trimmed());
    if (strictPaths) {
        if (inputDir.isEmpty() || !QFileInfo::exists(inputDir) || !QFileInfo(inputDir).isDir()) {
            return fail(QStringLiteral("输入数据目录不存在: %1").arg(m_inputDirEdit->text().trimmed()));
        }
    }

    if (m_rawPatternEdit->text().trimmed().isEmpty()) {
        return fail(QStringLiteral("RAW 文件模式不能为空。"));
    }

    if (m_resultJsonEdit->text().trimmed().isEmpty()) {
        return fail(QStringLiteral("结果 JSON 路径不能为空。"));
    }

    if (m_pointsCsvEdit->text().trimmed().isEmpty()) {
        return fail(QStringLiteral("特征点 CSV 路径不能为空。"));
    }

    if (!m_resultJsonEdit->text().trimmed().endsWith(QStringLiteral(".json"), Qt::CaseInsensitive)) {
        return fail(QStringLiteral("结果文件必须使用 .json 扩展名。"));
    }
    if (!m_pointsCsvEdit->text().trimmed().endsWith(QStringLiteral(".csv"), Qt::CaseInsensitive)) {
        return fail(QStringLiteral("特征点文件必须使用 .csv 扩展名。"));
    }

    const QString resultDir = QFileInfo(resolveTaskPath(m_resultJsonEdit->text())).absolutePath();
    const QString pointsDir = QFileInfo(resolveTaskPath(m_pointsCsvEdit->text())).absolutePath();
    if (resultDir.compare(pointsDir, Qt::CaseInsensitive) != 0) {
        return fail(QStringLiteral("结果 JSON、特征点 CSV 和配置文件必须位于同一任务目录。\n结果目录: %1\n特征点目录: %2")
                        .arg(resultDir, pointsDir));
    }
    if (QFileInfo(resolveTaskPath(m_resultJsonEdit->text())).absoluteFilePath().compare(
            QFileInfo(configFilePath()).absoluteFilePath(), Qt::CaseInsensitive) == 0) {
        return fail(QStringLiteral("结果 JSON 不能命名为 geo_config.json，以免覆盖本次运行配置。"));
    }

    if (m_rowsSpin->value() <= 0 || m_colsSpin->value() <= 0) {
        return fail(QStringLiteral("探测器尺寸必须大于零。"));
    }

    if (m_duSpin->value() <= 0.0 || m_dvSpin->value() <= 0.0) {
        return fail(QStringLiteral("探测器像素尺寸必须大于零。"));
    }

    if (m_projectionCountSpin->value() <= 0) {
        return fail(QStringLiteral("投影数量必须大于零。"));
    }

    if (m_projectionCountSpin->value() % 4 != 0) {
        return fail(QStringLiteral("系统矫正工具要求投影数量必须是 4 的倍数。当前为 %1。")
                        .arg(m_projectionCountSpin->value()));
    }

    if (m_angleStepSpin->value() <= 0.0) {
        return fail(QStringLiteral("角度步长必须大于零。"));
    }

    if (m_ballCountSpin->value() <= 0 || m_ballSpacingSpin->value() <= 0.0) {
        return fail(QStringLiteral("Phantom 参数必须大于零。"));
    }

    if (m_thresholdSpin->value() < 0.0 || m_thresholdSpin->value() > 1.0) {
        return fail(QStringLiteral("阈值必须在 [0, 1] 之间。"));
    }

    if (m_medianPreSizeSpin->value() <= 0 || m_medianBinarySizeSpin->value() <= 0) {
        return fail(QStringLiteral("中值核大小必须大于零。"));
    }

    if (m_minComponentAreaSpin->value() > 0 && m_maxComponentAreaSpin->value() > 0 &&
        m_minComponentAreaSpin->value() > m_maxComponentAreaSpin->value()) {
        return fail(QStringLiteral("最小连通域面积不能大于最大连通域面积。"));
    }

    if (strictPaths && !validateRawInputs(error)) {
        return false;
    }

    return true;
}

void SystemCorrectWidget::updateDerivedAcquisitionFields()
{
    if (m_mhaSessionDir.isEmpty() || m_sourceProjectionCount <= 0) {
        return;
    }

    const int projectionCount = qMax(1, m_projectionCountSpin->value());
    setDoubleValue(m_angleStepSpin,
                   static_cast<double>(m_sourceProjectionCount) /
                       static_cast<double>(projectionCount));

    const QString taskDir = QDir(m_mhaSessionDir).filePath(QStringLiteral("geo_correct"));
    const QString rawDirName = projectionCount == m_sourceProjectionCount
        ? QStringLiteral("raw")
        : QStringLiteral("raw_%1_to_%2")
              .arg(m_sourceProjectionCount)
              .arg(projectionCount);
    m_inputDirEdit->setText(QDir(taskDir).filePath(rawDirName));
}

bool SystemCorrectWidget::selectPreparedRawDirectory(QString* error)
{
    if (m_modeEdit->text().trimmed().compare(QStringLiteral("raw"), Qt::CaseInsensitive) != 0) {
        return true;
    }

    RawPatternInfo patternInfo;
    const QString rawPattern = m_rawPatternEdit->text().trimmed();
    if (!parseRawPattern(rawPattern, &patternInfo)) {
        return true; // 由 validateRawInputs 给出具体的模式错误。
    }

    const qint64 pixelCount = static_cast<qint64>(m_rowsSpin->value()) *
                              static_cast<qint64>(m_colsSpin->value());
    if (pixelCount <= 0 || pixelCount > std::numeric_limits<qint64>::max() / 4) {
        return true;
    }

    const int projectionCount = m_projectionCountSpin->value();
    const qint64 expectedBytes = pixelCount * 4;
    const QString wildcard = patternInfo.prefix + QStringLiteral("*") + patternInfo.suffix;
    const auto isCompleteRawDirectory = [&](const QString& path) {
        const QDir dir(path);
        if (!dir.exists()) {
            return false;
        }

        const QFileInfoList matchingFiles = dir.entryInfoList(
            QStringList{wildcard}, QDir::Files | QDir::NoSymLinks, QDir::Name);
        if (matchingFiles.size() != projectionCount) {
            return false;
        }

        for (int i = 0; i < projectionCount; ++i) {
            const QFileInfo fileInfo(dir.filePath(formatRawFileName(patternInfo, i)));
            if (!fileInfo.exists() || !fileInfo.isFile() || fileInfo.size() != expectedBytes) {
                return false;
            }
        }
        return true;
    };

    const QString currentPath = resolveTaskPath(m_inputDirEdit->text().trimmed());
    if (isCompleteRawDirectory(currentPath)) {
        return true;
    }

    const QDir currentDir(currentPath);
    if (!currentDir.exists()) {
        return true;
    }

    QStringList candidates;
    const QFileInfoList childDirs = currentDir.entryInfoList(
        QStringList{QStringLiteral("geo_correct_raw*")},
        QDir::Dirs | QDir::NoDotAndDotDot | QDir::NoSymLinks,
        QDir::Name);
    for (const QFileInfo& childDir : childDirs) {
        if (isCompleteRawDirectory(childDir.absoluteFilePath())) {
            candidates.append(QDir::cleanPath(childDir.absoluteFilePath()));
        }
    }

    if (candidates.size() == 1) {
        m_inputDirEdit->setText(candidates.constFirst());
        appendLog(QStringLiteral("当前目录未直接包含 RAW；已识别并使用现有预处理目录: %1")
                      .arg(candidates.constFirst()));
        return true;
    }

    if (candidates.size() > 1) {
        if (error) {
            *error = QStringLiteral(
                         "当前目录下找到多个符合参数的预处理 RAW 目录，无法自动判断。请在“原始数据目录”中选择其中一个：\n%1")
                         .arg(candidates.join(QLatin1Char('\n')));
        }
        return false;
    }

    return true; // 未发现可复用子目录，后续校验将报告缺失文件及当前查找位置。
}

bool SystemCorrectWidget::validateRawInputs(QString* error) const
{
    const auto fail = [&](const QString& message) {
        if (error) {
            *error = message;
        }
        return false;
    };

    if (m_modeEdit->text().trimmed().compare(QStringLiteral("raw"), Qt::CaseInsensitive) != 0) {
        return true;
    }

    RawPatternInfo patternInfo;
    const QString rawPattern = m_rawPatternEdit->text().trimmed();
    if (!parseRawPattern(rawPattern, &patternInfo)) {
        return fail(QStringLiteral("RAW 文件模式必须且只能包含一个 %%d 占位符，例如 %04d_average.raw。"));
    }

    const QString inputDir = resolveTaskPath(m_inputDirEdit->text().trimmed());
    const QDir dir(inputDir);
    const int projectionCount = m_projectionCountSpin->value();

    const qint64 pixelCount = static_cast<qint64>(m_rowsSpin->value()) *
                              static_cast<qint64>(m_colsSpin->value());
    if (pixelCount <= 0 || pixelCount > std::numeric_limits<qint64>::max() / 4) {
        return fail(QStringLiteral("探测器行列数过大，无法校验 RAW 文件大小。"));
    }

    const qint64 expectedBytes = pixelCount * 4;
    const qint64 ushortBytes = pixelCount * 2;
    QStringList missingFiles;
    QStringList wrongSizeFiles;
    QStringList ushortLikeFiles;

    for (int i = 0; i < projectionCount; ++i) {
        const QString fileName = formatRawFileName(patternInfo, i);
        const QFileInfo fileInfo(dir.filePath(fileName));
        if (!fileInfo.exists() || !fileInfo.isFile()) {
            missingFiles.append(fileName);
            continue;
        }

        const qint64 actualBytes = fileInfo.size();
        if (actualBytes != expectedBytes) {
            wrongSizeFiles.append(QStringLiteral("%1: %2 bytes").arg(fileName).arg(actualBytes));
            if (actualBytes == ushortBytes) {
                ushortLikeFiles.append(fileName);
            }
        }
    }

    if (!missingFiles.isEmpty()) {
        return fail(QStringLiteral("RAW 投影文件缺失。按当前投影数量 %1 和模式 %2，缺少: %3")
                        .arg(projectionCount)
                        .arg(rawPattern, joinPreview(missingFiles, 8)));
    }

    if (!wrongSizeFiles.isEmpty()) {
        QString message = QStringLiteral(
            "RAW 投影大小不匹配。系统矫正工具要求 float32 RAW，期望每张大小为 rows * cols * 4 = %1 bytes。"
            " 当前不匹配: %2")
                              .arg(expectedBytes)
                              .arg(joinPreview(wrongSizeFiles, 5));
        if (!ushortLikeFiles.isEmpty()) {
            message += QStringLiteral(
                "\n这些文件大小像是 uint16 RAW（rows * cols * 2）。请用 scripts/convert_mha_to_raw.py 重新从 .mha 转换，"
                "或确保输入目录中的 *_average.raw 已经是 float32。");
        }
        return fail(message);
    }

    const QString wildcard = patternInfo.prefix + QStringLiteral("*") + patternInfo.suffix;
    const QFileInfoList matchingFiles = dir.entryInfoList(
        QStringList{wildcard}, QDir::Files | QDir::NoSymLinks, QDir::Name);
    if (matchingFiles.size() != projectionCount) {
        return fail(QStringLiteral("RAW 文件数量与投影数量不一致。目录中匹配 %1 的文件有 %2 个，但 projection_count 为 %3。")
                        .arg(rawPattern)
                        .arg(matchingFiles.size())
                        .arg(projectionCount));
    }

    return true;
}

bool SystemCorrectWidget::ensureOutputDirectories(QString* error) const
{
    const auto ensureParentDir = [&](const QString& fieldText, const QString& label) -> bool {
        const QString absPath = resolveTaskPath(fieldText.trimmed());
        if (absPath.isEmpty()) {
            return true;
        }

        const QDir parentDir = QFileInfo(absPath).dir();
        if (parentDir.exists()) {
            return true;
        }

        if (!QDir().mkpath(parentDir.absolutePath())) {
            if (error) {
                *error = QStringLiteral("无法创建%1输出目录: %2")
                             .arg(label, parentDir.absolutePath());
            }
            return false;
        }

        return true;
    };

    if (!ensureParentDir(m_resultJsonEdit->text(), QStringLiteral("结果 JSON "))) {
        return false;
    }
    if (!ensureParentDir(m_pointsCsvEdit->text(), QStringLiteral("特征点 CSV "))) {
        return false;
    }

    return true;
}

QJsonObject SystemCorrectWidget::buildJson() const
{
    QJsonObject root;

    QJsonObject input;
    input.insert(QStringLiteral("mode"), m_modeEdit->text().trimmed());
    input.insert(QStringLiteral("data_dir"),
                 absolutePathWrittenToConfigJson(m_inputDirEdit->text()));
    input.insert(QStringLiteral("raw_pattern"), m_rawPatternEdit->text().trimmed());
    root.insert(QStringLiteral("input"), input);

    QJsonObject output;
    output.insert(QStringLiteral("result_json"),
                  absolutePathWrittenToConfigJson(m_resultJsonEdit->text()));
    output.insert(QStringLiteral("points_csv"),
                  absolutePathWrittenToConfigJson(m_pointsCsvEdit->text()));
    root.insert(QStringLiteral("output"), output);

    QJsonObject detector;
    detector.insert(QStringLiteral("rows"), m_rowsSpin->value());
    detector.insert(QStringLiteral("cols"), m_colsSpin->value());
    detector.insert(QStringLiteral("du"), m_duSpin->value());
    detector.insert(QStringLiteral("dv"), m_dvSpin->value());
    root.insert(QStringLiteral("detector"), detector);

    QJsonObject acquisition;
    acquisition.insert(QStringLiteral("projection_count"), m_projectionCountSpin->value());
    acquisition.insert(QStringLiteral("angle_step_deg"), m_angleStepSpin->value());
    acquisition.insert(QStringLiteral("direction"), m_directionCombo->currentData().toInt());
    root.insert(QStringLiteral("acquisition"), acquisition);

    QJsonObject phantom;
    phantom.insert(QStringLiteral("ball_count"), m_ballCountSpin->value());
    phantom.insert(QStringLiteral("ball_spacing_mm"), m_ballSpacingSpin->value());
    root.insert(QStringLiteral("phantom"), phantom);

    QJsonObject feature;
    feature.insert(QStringLiteral("threshold"), m_thresholdSpin->value());
    feature.insert(QStringLiteral("median_pre_size"), m_medianPreSizeSpin->value());
    feature.insert(QStringLiteral("median_binary_size"), m_medianBinarySizeSpin->value());
    feature.insert(QStringLiteral("top_mask_rows"), m_topMaskRowsSpin->value());
    feature.insert(QStringLiteral("bottom_mask_rows"), m_bottomMaskRowsSpin->value());
    feature.insert(QStringLiteral("min_component_area"), m_minComponentAreaSpin->value());
    feature.insert(QStringLiteral("max_component_area"), m_maxComponentAreaSpin->value());
    feature.insert(QStringLiteral("column_outlier_tolerance"), m_columnOutlierToleranceSpin->value());
    root.insert(QStringLiteral("feature"), feature);

    return root;
}

void SystemCorrectWidget::applyJson(const QJsonObject& root, QString* error)
{
    Q_UNUSED(error);

    // 读取时尽量宽容：缺失字段就保留当前界面值，便于兼容旧版本 JSON。
    const QJsonObject input = nestedObject(root, "input");
    const QJsonObject output = nestedObject(root, "output");
    const QJsonObject detector = nestedObject(root, "detector");
    const QJsonObject acquisition = nestedObject(root, "acquisition");
    const QJsonObject phantom = nestedObject(root, "phantom");
    const QJsonObject feature = nestedObject(root, "feature");

    if (!input.isEmpty()) {
        if (input.contains(QStringLiteral("mode"))) {
            m_modeEdit->setText(jsonString(input, "mode", m_modeEdit->text()));
        }
        if (input.contains(QStringLiteral("data_dir"))) {
            m_inputDirEdit->setText(displayPathFromLoadedConfig(
                jsonString(input, "data_dir", m_inputDirEdit->text())));
        }
        if (input.contains(QStringLiteral("raw_pattern"))) {
            m_rawPatternEdit->setText(jsonString(input, "raw_pattern", m_rawPatternEdit->text()));
        }
    }

    if (!output.isEmpty()) {
        if (output.contains(QStringLiteral("result_json"))) {
            m_resultJsonEdit->setText(displayPathFromLoadedConfig(
                jsonString(output, "result_json", m_resultJsonEdit->text())));
        }
        if (output.contains(QStringLiteral("points_csv"))) {
            m_pointsCsvEdit->setText(displayPathFromLoadedConfig(
                jsonString(output, "points_csv", m_pointsCsvEdit->text())));
        }
    }

    if (!detector.isEmpty()) {
        if (detector.contains(QStringLiteral("rows"))) {
            setSpinValue(m_rowsSpin, jsonInt(detector, "rows", m_rowsSpin->value()));
        }
        if (detector.contains(QStringLiteral("cols"))) {
            setSpinValue(m_colsSpin, jsonInt(detector, "cols", m_colsSpin->value()));
        }
        if (detector.contains(QStringLiteral("du"))) {
            setDoubleValue(m_duSpin, jsonDouble(detector, "du", m_duSpin->value()));
        }
        if (detector.contains(QStringLiteral("dv"))) {
            setDoubleValue(m_dvSpin, jsonDouble(detector, "dv", m_dvSpin->value()));
        }
    }

    if (!acquisition.isEmpty()) {
        if (acquisition.contains(QStringLiteral("projection_count"))) {
            setSpinValue(m_projectionCountSpin, jsonInt(acquisition, "projection_count", m_projectionCountSpin->value()));
        }
        if (acquisition.contains(QStringLiteral("angle_step_deg"))) {
            setDoubleValue(m_angleStepSpin, jsonDouble(acquisition, "angle_step_deg", m_angleStepSpin->value()));
        }
        if (acquisition.contains(QStringLiteral("direction"))) {
            const int direction = jsonInt(acquisition, "direction", 1);
            const int index = direction < 0 ? 1 : 0;
            m_directionCombo->setCurrentIndex(index);
        }
    }

    if (!phantom.isEmpty()) {
        if (phantom.contains(QStringLiteral("ball_count"))) {
            setSpinValue(m_ballCountSpin, jsonInt(phantom, "ball_count", m_ballCountSpin->value()));
        }
        if (phantom.contains(QStringLiteral("ball_spacing_mm"))) {
            setDoubleValue(m_ballSpacingSpin, jsonDouble(phantom, "ball_spacing_mm", m_ballSpacingSpin->value()));
        }
    }

    if (!feature.isEmpty()) {
        if (feature.contains(QStringLiteral("threshold"))) {
            setDoubleValue(m_thresholdSpin, jsonDouble(feature, "threshold", m_thresholdSpin->value()));
        }
        if (feature.contains(QStringLiteral("median_pre_size"))) {
            setSpinValue(m_medianPreSizeSpin, jsonInt(feature, "median_pre_size", m_medianPreSizeSpin->value()));
        }
        if (feature.contains(QStringLiteral("median_binary_size"))) {
            setSpinValue(m_medianBinarySizeSpin, jsonInt(feature, "median_binary_size", m_medianBinarySizeSpin->value()));
        }
        if (feature.contains(QStringLiteral("top_mask_rows"))) {
            setSpinValue(m_topMaskRowsSpin, jsonInt(feature, "top_mask_rows", m_topMaskRowsSpin->value()));
        }
        if (feature.contains(QStringLiteral("bottom_mask_rows"))) {
            setSpinValue(m_bottomMaskRowsSpin, jsonInt(feature, "bottom_mask_rows", m_bottomMaskRowsSpin->value()));
        }
        if (feature.contains(QStringLiteral("min_component_area"))) {
            setSpinValue(m_minComponentAreaSpin, jsonInt(feature, "min_component_area", m_minComponentAreaSpin->value()));
        }
        if (feature.contains(QStringLiteral("max_component_area"))) {
            setSpinValue(m_maxComponentAreaSpin, jsonInt(feature, "max_component_area", m_maxComponentAreaSpin->value()));
        }
        if (feature.contains(QStringLiteral("column_outlier_tolerance"))) {
            setSpinValue(m_columnOutlierToleranceSpin, jsonInt(feature, "column_outlier_tolerance", m_columnOutlierToleranceSpin->value()));
        }
    }
}

void SystemCorrectWidget::startProcess()
{
    if (m_process && m_process->state() != QProcess::NotRunning) {
        appendLog(QStringLiteral("已有系统矫正进程在运行，忽略重复启动。"));
        setStatus(QStringLiteral("系统矫正正在运行"), true);
        return;
    }

    QString error;
    if (!validateConfig(&error, true)) {
        QMessageBox::warning(this, QStringLiteral("启动失败"), error);
        appendLog(QStringLiteral("启动前校验失败: %1").arg(error));
        setStatus(QStringLiteral("启动前校验失败"), true);
        return;
    }

    if (!ensureOutputDirectories(&error)) {
        QMessageBox::warning(this, QStringLiteral("启动失败"), error);
        appendLog(QStringLiteral("创建输出目录失败: %1").arg(error));
        setStatus(QStringLiteral("创建输出目录失败"), true);
        return;
    }

    stopProcess();

    const QString exe = exePath();
    if (!QFileInfo::exists(exe)) {
        appendLog(QStringLiteral("找不到系统矫正 EXE: %1").arg(exe));
        setStatus(QStringLiteral("系统矫正 EXE 不存在"), true);
        return;
    }
    const QString dll = QDir(applicationDirPath()).filePath(
        QStringLiteral("hdcbct_geometry_correction.dll"));
    if (!QFileInfo::exists(dll)) {
        appendLog(QStringLiteral("找不到系统矫正 DLL: %1").arg(dll));
        setStatus(QStringLiteral("系统矫正 DLL 不存在"), true);
        return;
    }

    m_process = new QProcess(this);
    m_process->setWorkingDirectory(taskDirPath());
    m_process->setProcessChannelMode(QProcess::SeparateChannels);

    connect(m_process, &QProcess::readyReadStandardOutput,
            this, &SystemCorrectWidget::onProcessReadyReadStdOut);
    connect(m_process, &QProcess::readyReadStandardError,
            this, &SystemCorrectWidget::onProcessReadyReadStdErr);
    connect(m_process, qOverload<int, QProcess::ExitStatus>(&QProcess::finished),
            this, &SystemCorrectWidget::onProcessFinished);
    connect(m_process, &QProcess::errorOccurred,
            this, &SystemCorrectWidget::onProcessError);

    const QString configPath = QFileInfo(configFilePath()).absoluteFilePath();

    appendLog(QStringLiteral("启动 EXE: %1 \"%2\"").arg(exe, configPath));
    setStatus(QStringLiteral("系统矫正运行中..."));
    m_processResultPath = resolveTaskPath(m_resultJsonEdit->text().trimmed());
    m_processPointsPath = resolveTaskPath(m_pointsCsvEdit->text().trimmed());
    const QFileInfo resultBeforeRun(m_processResultPath);
    const QFileInfo pointsBeforeRun(m_processPointsPath);
    m_resultModifiedBeforeRun = resultBeforeRun.exists() ? resultBeforeRun.lastModified() : QDateTime();
    m_pointsModifiedBeforeRun = pointsBeforeRun.exists() ? pointsBeforeRun.lastModified() : QDateTime();
    m_resultSizeBeforeRun = resultBeforeRun.exists() ? resultBeforeRun.size() : -1;
    m_pointsSizeBeforeRun = pointsBeforeRun.exists() ? pointsBeforeRun.size() : -1;
    m_processStartedAt = QDateTime::currentDateTime();
    m_process->start(exe, QStringList{ configPath });
}

void SystemCorrectWidget::stopProcess()
{
    if (!m_process) {
        return;
    }

    if (m_process->state() != QProcess::NotRunning) {
        m_process->terminate();
        if (!m_process->waitForFinished(1000)) {
            m_process->kill();
            m_process->waitForFinished(1000);
        }
    }

    m_process->deleteLater();
    m_process = nullptr;
}

void SystemCorrectWidget::setSpinValue(QSpinBox* spinBox, int value)
{
    if (spinBox) {
        spinBox->setValue(value);
    }
}

void SystemCorrectWidget::setDoubleValue(QDoubleSpinBox* spinBox, double value)
{
    if (spinBox) {
        spinBox->setValue(value);
    }
}

void SystemCorrectWidget::saveAndRun()
{
    const QString path = configFilePath();
    updateConfigPathDisplay();

    if (path.isEmpty() || m_mhaSessionDir.isEmpty()) {
        QMessageBox::warning(this, QStringLiteral("启动失败"), QStringLiteral("请先导入 MHA 目录。"));
        return;
    }

    QString error;
    QString cacheReason;
    if (!preparedRawMatchesCurrentConfig(&cacheReason)) {
        error = QStringLiteral("当前 RAW 尚未按页面参数准备完成，请先点击“转换 RAW”。\n%1")
                    .arg(cacheReason);
        QMessageBox::warning(this, QStringLiteral("启动失败"), error);
        setStatus(QStringLiteral("请先转换 RAW"), true);
        appendLog(QStringLiteral("启动前 RAW 校验失败: %1").arg(cacheReason));
        return;
    }

    if (!saveConfigFile(path, &error)) {
        QMessageBox::warning(this, QStringLiteral("保存失败"), error);
        setStatus(QStringLiteral("保存失败"), true);
        appendLog(QStringLiteral("保存配置失败: %1").arg(error));
        return;
    }

    appendLog(QStringLiteral("当前参数已写入 %1，准备启动几何矫正。").arg(path));
    startProcess();
}

void SystemCorrectWidget::onBrowseInputDir()
{
    const QString initialDir = QFileInfo(resolveTaskPath(m_inputDirEdit->text())).absoluteFilePath();
    const QString dir = QFileDialog::getExistingDirectory(
        this,
        QStringLiteral("选择原始数据目录"),
        initialDir.isEmpty() ? applicationDirPath() : initialDir);
    if (dir.isEmpty()) {
        return;
    }

    m_inputDirEdit->setText(QDir::cleanPath(dir));
}

void SystemCorrectWidget::onBrowseResultJson()
{
    const QString initialPath = resolveTaskPath(m_resultJsonEdit->text());
    QString filePath = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("选择结果 JSON 保存位置"),
        initialPath.isEmpty() ? applicationDirPath() : initialPath,
        QStringLiteral("JSON (*.json)"));
    if (filePath.isEmpty()) {
        return;
    }

    if (!filePath.endsWith(".json", Qt::CaseInsensitive)) {
        filePath += ".json";
    }

    m_resultJsonEdit->setText(QDir::cleanPath(filePath));
    const QString pointsName = QFileInfo(m_pointsCsvEdit->text()).fileName().isEmpty()
                                   ? QStringLiteral("points_raw.csv")
                                   : QFileInfo(m_pointsCsvEdit->text()).fileName();
    m_pointsCsvEdit->setText(QDir(QFileInfo(filePath).absolutePath()).filePath(pointsName));
    updateConfigPathDisplay();
    refreshResultJsonPreview();
}

void SystemCorrectWidget::onBrowsePointsCsv()
{
    const QString initialPath = resolveTaskPath(m_pointsCsvEdit->text());
    QString filePath = QFileDialog::getSaveFileName(
        this,
        QStringLiteral("选择特征点 CSV 保存位置"),
        initialPath.isEmpty() ? taskDirPath() : initialPath,
        QStringLiteral("CSV (*.csv)"));
    if (filePath.isEmpty()) {
        return;
    }

    if (!filePath.endsWith(".csv", Qt::CaseInsensitive)) {
        filePath += ".csv";
    }

    m_pointsCsvEdit->setText(QDir::cleanPath(filePath));
    updateConfigPathDisplay();
}

void SystemCorrectWidget::onOpenToolDir()
{
    const QString dir = taskDirPath();
    if (!QFileInfo::exists(dir)) {
        QMessageBox::warning(this, QStringLiteral("提示"),
                             QStringLiteral("任务目录尚未设置或不存在：\n%1").arg(dir));
        return;
    }

    QDesktopServices::openUrl(QUrl::fromLocalFile(dir));
}

void SystemCorrectWidget::onProcessReadyReadStdOut()
{
    if (!m_process) {
        return;
    }

    const QByteArray data = m_process->readAllStandardOutput();
    if (!data.isEmpty()) {
        appendLog(QString::fromLocal8Bit(data).trimmed());
    }
}

void SystemCorrectWidget::onProcessReadyReadStdErr()
{
    if (!m_process) {
        return;
    }

    const QByteArray data = m_process->readAllStandardError();
    if (!data.isEmpty()) {
        appendLog(QStringLiteral("stderr: %1").arg(QString::fromLocal8Bit(data).trimmed()));
    }
}

void SystemCorrectWidget::onProcessFinished(int exitCode, QProcess::ExitStatus exitStatus)
{
    const QString resultPath = m_processResultPath;
    const QString pointsPath = m_processPointsPath;
    const QFileInfo resultInfo(resultPath);
    const QFileInfo pointsInfo(pointsPath);
    const QDateTime earliestValidTime = m_processStartedAt.addSecs(-1);
    const bool resultChanged = m_resultSizeBeforeRun < 0 ||
                               resultInfo.size() != m_resultSizeBeforeRun ||
                               resultInfo.lastModified() != m_resultModifiedBeforeRun;
    const bool pointsChanged = m_pointsSizeBeforeRun < 0 ||
                               pointsInfo.size() != m_pointsSizeBeforeRun ||
                               pointsInfo.lastModified() != m_pointsModifiedBeforeRun;
    const bool resultValid = resultInfo.exists() && resultInfo.isFile() && resultInfo.size() > 0 &&
                             resultInfo.lastModified() >= earliestValidTime && resultChanged;
    const bool pointsValid = pointsInfo.exists() && pointsInfo.isFile() && pointsInfo.size() > 0 &&
                             pointsInfo.lastModified() >= earliestValidTime && pointsChanged;
    const bool processSucceeded = exitStatus == QProcess::NormalExit && exitCode == 0;
    const bool outputsSucceeded = resultValid && pointsValid;

    appendLog(QStringLiteral("系统矫正进程结束，exitCode=%1").arg(exitCode));
    if (processSucceeded && outputsSucceeded) {
        appendLog(QStringLiteral("本次结果已生成: %1").arg(resultPath));
        appendLog(QStringLiteral("本次特征点已生成: %1").arg(pointsPath));
        setStatus(QStringLiteral("系统矫正完成，JSON/CSV 已核验"));
        refreshResultJsonPreview();
    } else {
        QStringList reasons;
        if (!processSucceeded) {
            reasons.append(QStringLiteral("进程异常或返回非零退出码"));
        }
        if (!resultValid) {
            reasons.append(QStringLiteral("本次结果 JSON 未生成或未更新: %1").arg(resultPath));
        }
        if (!pointsValid) {
            reasons.append(QStringLiteral("本次特征点 CSV 未生成或未更新: %1").arg(pointsPath));
        }
        appendLog(QStringLiteral("系统矫正失败: %1").arg(reasons.join(QStringLiteral("；"))));
        setStatus(QStringLiteral("系统矫正失败，结果文件不完整"), true);
    }

    if (m_process) {
        m_process->deleteLater();
        m_process = nullptr;
    }
}

void SystemCorrectWidget::onProcessError(QProcess::ProcessError error)
{
    QString message;
    switch (error) {
    case QProcess::FailedToStart:
        message = QStringLiteral("EXE 启动失败");
        break;
    case QProcess::Crashed:
        message = QStringLiteral("EXE 运行崩溃");
        break;
    case QProcess::Timedout:
        message = QStringLiteral("EXE 等待超时");
        break;
    case QProcess::ReadError:
        message = QStringLiteral("EXE 读取错误");
        break;
    case QProcess::WriteError:
        message = QStringLiteral("EXE 写入错误");
        break;
    case QProcess::UnknownError:
    default:
        message = QStringLiteral("EXE 未知错误");
        break;
    }

    appendLog(QStringLiteral("进程错误: %1").arg(message));
    setStatus(message, true);
}
