#include "histogramwidget.h"

#include <QBrush>
#include <QLinearGradient>
#include <QMouseEvent>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QToolTip>
#include <QtGlobal>

#include <vtkDataArray.h>
#include <vtkExtractVOI.h>
#include <vtkPointData.h>

#include <algorithm>
#include <cmath>

namespace
{
constexpr int kHistogramBins = 256;
constexpr int kPaddingLeft = 40;
constexpr int kPaddingRight = 14;
constexpr int kPaddingTop = 18;
constexpr int kPaddingBottom = 28;

QRectF histogramPlotRect(const QSize& size)
{
    return QRectF(kPaddingLeft,
                  kPaddingTop,
                  qMax(1, size.width() - kPaddingLeft - kPaddingRight),
                  qMax(1, size.height() - kPaddingTop - kPaddingBottom));
}

QString formatValue(double value)
{
    if (!std::isfinite(value)) {
        return QStringLiteral("-");
    }
    if (std::abs(value) >= 1000.0) {
        return QString::number(value, 'f', 0);
    }
    if (std::abs(value) >= 10.0) {
        return QString::number(value, 'f', 1);
    }
    if (std::abs(value) >= 1.0) {
        return QString::number(value, 'f', 2);
    }
    if (std::abs(value) >= 0.01) {
        return QString::number(value, 'f', 4);
    }
    if (std::abs(value) >= 0.0001) {
        return QString::number(value, 'f', 6);
    }
    return qFuzzyIsNull(value) ? QStringLiteral("0") : QString::number(value, 'g', 4);
}

double minimumWindowWidth(double valueRange)
{
    return std::max(std::abs(valueRange) * 1e-6, 1e-12);
}
}

HistogramWidget::HistogramWidget(QWidget* parent)
    : QWidget(parent)
{
    setMouseTracking(true);
}

void HistogramWidget::setImageData(vtkSmartPointer<vtkImageData> imageData)
{
    m_imageData = imageData;
    calculateHistogram();
    update();
}

void HistogramWidget::setCurrentSlice(int slice)
{
    m_currentSlice = slice;
    calculateHistogram();
    update();
}

void HistogramWidget::setSliceOrientation(SliceOrientation orientation)
{
    m_sliceOrientation = orientation;
    calculateHistogram();
    update();
}

void HistogramWidget::setScaleMode(ScaleMode mode)
{
    m_scaleMode = mode;
    update();
}

void HistogramWidget::setWindowLevel(double level, double width)
{
    m_windowLevel = level;
    m_windowWidth = std::max(width, minimumWindowWidth(m_maxValue - m_minValue));
    update();
}

void HistogramWidget::calculateHistogram()
{
    /*
     * 直方图只统计当前切片，而不是整个体数据。
     * 这样窗宽窗位调整更贴近用户正在看的切面，也能减少刷新开销。
     */
    m_histogram.clear();
    m_minValue = 0.0;
    m_maxValue = 255.0;

    if (!m_imageData || !m_imageData->GetPointData()) {
        return;
    }

    vtkSmartPointer<vtkImageData> sliceData = m_imageData;
    const int* dimensions = m_imageData->GetDimensions();

    auto extractVOI = vtkSmartPointer<vtkExtractVOI>::New();
    extractVOI->SetInputData(m_imageData);

    switch (m_sliceOrientation) {
    case SliceOrientation::Axial: {
        const int safeSlice = qBound(0, m_currentSlice, qMax(0, dimensions[2] - 1));
        extractVOI->SetVOI(0, qMax(0, dimensions[0] - 1),
                           0, qMax(0, dimensions[1] - 1),
                           safeSlice, safeSlice);
        break;
    }
    case SliceOrientation::Coronal: {
        const int safeSlice = qBound(0, m_currentSlice, qMax(0, dimensions[1] - 1));
        extractVOI->SetVOI(0, qMax(0, dimensions[0] - 1),
                           safeSlice, safeSlice,
                           0, qMax(0, dimensions[2] - 1));
        break;
    }
    case SliceOrientation::Sagittal: {
        const int safeSlice = qBound(0, m_currentSlice, qMax(0, dimensions[0] - 1));
        extractVOI->SetVOI(safeSlice, safeSlice,
                           0, qMax(0, dimensions[1] - 1),
                           0, qMax(0, dimensions[2] - 1));
        break;
    }
    }

    extractVOI->Update();
    sliceData = extractVOI->GetOutput();

    vtkDataArray* scalars = sliceData->GetPointData() ? sliceData->GetPointData()->GetScalars() : nullptr;
    if (!scalars) {
        return;
    }

    double range[2] = {0.0, 0.0};
    scalars->GetRange(range);
    m_minValue = range[0];
    m_maxValue = range[1];

    if (!std::isfinite(m_minValue) || !std::isfinite(m_maxValue)) {
        m_minValue = 0.0;
        m_maxValue = 255.0;
        return;
    }

    if (m_maxValue <= m_minValue) {
        m_maxValue = m_minValue + 1.0;
    }

    m_histogram.fill(0, kHistogramBins);
    const vtkIdType tupleCount = scalars->GetNumberOfTuples();
    const double valueRange = m_maxValue - m_minValue;

    for (vtkIdType index = 0; index < tupleCount; ++index) {
        const double value = scalars->GetComponent(index, 0);
        if (!std::isfinite(value)) {
            continue;
        }

        const double normalized = (value - m_minValue) / valueRange;
        const int bin = qBound(0,
                               static_cast<int>(normalized * static_cast<double>(kHistogramBins - 1)),
                               kHistogramBins - 1);
        ++m_histogram[bin];
    }
}

void HistogramWidget::paintEvent(QPaintEvent* event)
{
    QWidget::paintEvent(event);

    QPainter painter(this);
    painter.setRenderHint(QPainter::Antialiasing);

    const QColor canvasColor("#f7f9fc");
    const QColor frameColor("#d5dbe5");
    const QColor emptyTextColor("#64748b");

    painter.fillRect(rect(), canvasColor);

    const QRectF plotRect = histogramPlotRect(size());
    painter.setPen(QPen(frameColor, 1.0));
    painter.setBrush(Qt::NoBrush);
    painter.drawRoundedRect(plotRect.adjusted(-6, -6, 6, 6), 8, 8);

    if (m_histogram.isEmpty()) {
        painter.setPen(emptyTextColor);
        painter.drawText(rect(), Qt::AlignCenter, tr("No histogram"));
        return;
    }

    drawHistogram(&painter);
    drawWindowLevelRange(&painter);
}

void HistogramWidget::drawHistogram(QPainter* painter)
{
    /*
     * 绘制直方图主体。
     * Linear 模式会对极端高柱做轻微裁剪，避免少数背景值压扁其它灰度分布；
     * Logarithmic 模式则用于观察跨度很大的计数分布。
     */
    const QRectF plotRect = histogramPlotRect(size());
    if (plotRect.width() <= 1.0 || plotRect.height() <= 1.0) {
        return;
    }

    int maxCount = 0;
    QVector<int> nonZeroCounts;
    nonZeroCounts.reserve(m_histogram.size());
    for (int count : m_histogram) {
        maxCount = qMax(maxCount, count);
        if (count > 0) {
            nonZeroCounts.push_back(count);
        }
    }

    if (maxCount <= 0) {
        return;
    }

    std::sort(nonZeroCounts.begin(), nonZeroCounts.end());
    int displayMaxCount = maxCount;
    if (m_scaleMode == ScaleMode::Linear && nonZeroCounts.size() > 1) {
        const int secondLargest = nonZeroCounts.at(nonZeroCounts.size() - 2);
        const int p90Index = qBound(0,
                                    static_cast<int>(std::floor((nonZeroCounts.size() - 1) * 0.9)),
                                    nonZeroCounts.size() - 1);
        const int p90 = nonZeroCounts.at(p90Index);
        displayMaxCount = qMax(1, qMin(maxCount, qMax(secondLargest, p90) * 3));
    }

    painter->save();

    const QColor gridColor("#e2e8f0");
    const QColor fillTopColor(37, 99, 235, 180);
    const QColor fillBottomColor(96, 165, 250, 40);
    const QColor curveColor("#1d4ed8");
    const QColor axisColor("#475569");
    const QColor textColor("#334155");

    painter->setPen(QPen(gridColor, 1.0));
    for (int line = 0; line <= 4; ++line) {
        const qreal y = plotRect.bottom() - (plotRect.height() * line / 4.0);
        painter->drawLine(QPointF(plotRect.left(), y), QPointF(plotRect.right(), y));
    }

    QPainterPath areaPath;
    areaPath.moveTo(plotRect.bottomLeft());

    for (int index = 0; index < m_histogram.size(); ++index) {
        const int count = m_histogram.at(index);
        double heightRatio = 0.0;

        if (m_scaleMode == ScaleMode::Logarithmic) {
            heightRatio = std::log10(static_cast<double>(count) + 1.0) /
                          std::log10(static_cast<double>(maxCount) + 1.0);
        } else {
            const int clippedCount = qMin(count, displayMaxCount);
            heightRatio = static_cast<double>(clippedCount) / static_cast<double>(displayMaxCount);
        }

        const qreal x = plotRect.left() +
                        (static_cast<qreal>(index) / qMax(1, m_histogram.size() - 1)) * plotRect.width();
        const qreal y = plotRect.bottom() - heightRatio * plotRect.height();
        areaPath.lineTo(QPointF(x, y));
    }

    areaPath.lineTo(plotRect.bottomRight());
    areaPath.closeSubpath();

    QLinearGradient gradient(plotRect.topLeft(), plotRect.bottomLeft());
    gradient.setColorAt(0.0, fillTopColor);
    gradient.setColorAt(1.0, fillBottomColor);

    painter->fillPath(areaPath, gradient);
    painter->setPen(QPen(curveColor, 1.4));
    painter->drawPath(areaPath);

    painter->setPen(QPen(axisColor, 1.2));
    painter->drawLine(plotRect.bottomLeft(), plotRect.bottomRight());
    painter->drawLine(plotRect.bottomLeft(), plotRect.topLeft());

    painter->setPen(textColor);
    painter->drawText(QRectF(plotRect.left(), plotRect.bottom() + 4.0, 80.0, 18.0),
                      Qt::AlignLeft | Qt::AlignTop,
                      formatValue(m_minValue));
    painter->drawText(QRectF(plotRect.right() - 80.0, plotRect.bottom() + 4.0, 80.0, 18.0),
                      Qt::AlignRight | Qt::AlignTop,
                      formatValue(m_maxValue));

    painter->restore();
}

void HistogramWidget::drawWindowLevelRange(QPainter* painter)
{
    /*
     * 在直方图上覆盖当前窗宽窗位范围。
     * 用户拖动这个范围时，会通过 windowLevelChanged 信号反向驱动 ImageViewer。
     */
    const QRectF plotRect = histogramPlotRect(size());
    const double valueRange = m_maxValue - m_minValue;
    if (valueRange <= 0.0) {
        return;
    }

    const double windowMin = m_windowLevel - m_windowWidth * 0.5;
    const double windowMax = m_windowLevel + m_windowWidth * 0.5;

    const double minRatio = std::clamp((windowMin - m_minValue) / valueRange, 0.0, 1.0);
    const double maxRatio = std::clamp((windowMax - m_minValue) / valueRange, 0.0, 1.0);
    const double centerRatio = std::clamp((m_windowLevel - m_minValue) / valueRange, 0.0, 1.0);

    const qreal x1 = plotRect.left() + minRatio * plotRect.width();
    const qreal x2 = plotRect.left() + maxRatio * plotRect.width();
    const qreal centerX = plotRect.left() + centerRatio * plotRect.width();

    painter->save();

    const QColor rangeFillColor(59, 130, 246, 36);
    const QColor boundaryColor("#2563eb");
    const QColor centerLineColor("#0f172a");
    const QColor labelColor("#0f172a");

    painter->setBrush(rangeFillColor);
    painter->setPen(Qt::NoPen);
    painter->drawRect(QRectF(QPointF(x1, plotRect.top()), QPointF(x2, plotRect.bottom())));

    painter->setPen(QPen(boundaryColor, 1.2));
    painter->drawLine(QPointF(x1, plotRect.top()), QPointF(x1, plotRect.bottom()));
    painter->drawLine(QPointF(x2, plotRect.top()), QPointF(x2, plotRect.bottom()));

    painter->setPen(QPen(centerLineColor, 1.0, Qt::DashLine));
    painter->drawLine(QPointF(centerX, plotRect.top()), QPointF(centerX, plotRect.bottom()));

    painter->setPen(labelColor);
    painter->drawText(QRectF(plotRect.left(), 2.0, plotRect.width(), 14.0),
                      Qt::AlignRight | Qt::AlignVCenter,
                      QStringLiteral("WL %1  WW %2")
                          .arg(formatValue(m_windowLevel), formatValue(m_windowWidth)));

    painter->restore();
}

void HistogramWidget::mousePressEvent(QMouseEvent* event)
{
    /*
     * 鼠标按下时判断用户要拖动窗口中心、左边界还是右边界。
     * 点击范围外时会新建一个较窄窗口，便于快速聚焦某段灰度。
     */
    if (event->button() != Qt::LeftButton || m_histogram.isEmpty()) {
        QWidget::mousePressEvent(event);
        return;
    }

    const QRectF plotRect = histogramPlotRect(size());
    if (!plotRect.adjusted(-8, -8, 8, 8).contains(event->pos())) {
        QWidget::mousePressEvent(event);
        return;
    }

    m_mousePressed = true;
    m_lastMousePos = event->pos();

    const double valueRange = m_maxValue - m_minValue;
    const double windowMin = m_windowLevel - m_windowWidth * 0.5;
    const double windowMax = m_windowLevel + m_windowWidth * 0.5;
    const double x1 = plotRect.left() + std::clamp((windowMin - m_minValue) / valueRange, 0.0, 1.0) * plotRect.width();
    const double x2 = plotRect.left() + std::clamp((windowMax - m_minValue) / valueRange, 0.0, 1.0) * plotRect.width();

    if (std::abs(event->pos().x() - x1) <= 6.0) {
        m_draggingMode = DraggingMode::WindowMin;
    } else if (std::abs(event->pos().x() - x2) <= 6.0) {
        m_draggingMode = DraggingMode::WindowMax;
    } else if (event->pos().x() >= x1 && event->pos().x() <= x2) {
        m_draggingMode = DraggingMode::WindowLevel;
    } else {
        m_draggingMode = DraggingMode::WindowLevel;
        const double clickRatio = std::clamp((event->pos().x() - plotRect.left()) / plotRect.width(), 0.0, 1.0);
        m_windowLevel = m_minValue + clickRatio * valueRange;
        m_windowWidth = std::max(minimumWindowWidth(valueRange), valueRange * 0.15);
        emit windowLevelChanged(m_windowLevel, m_windowWidth);
        update();
    }
}

void HistogramWidget::mouseMoveEvent(QMouseEvent* event)
{
    /*
     * 拖动时实时计算灰度值变化并发出 windowLevelChanged。
     * MainWindow 会同步滑块/SpinBox，ImageViewer 会立即刷新切片显示。
     */
    const QRectF plotRect = histogramPlotRect(size());
    const double valueRange = m_maxValue - m_minValue;

    if (m_mousePressed && m_draggingMode != DraggingMode::None && valueRange > 0.0) {
        const int deltaX = event->pos().x() - m_lastMousePos.x();
        m_lastMousePos = event->pos();

        const double deltaValue = (static_cast<double>(deltaX) / plotRect.width()) * valueRange;
        const double currentWindowMin = m_windowLevel - m_windowWidth * 0.5;
        const double currentWindowMax = m_windowLevel + m_windowWidth * 0.5;

        if (m_draggingMode == DraggingMode::WindowLevel) {
            m_windowLevel += deltaValue;
        } else if (m_draggingMode == DraggingMode::WindowMin) {
            const double newWindowMin = currentWindowMin + deltaValue;
            const double newWindowWidth = currentWindowMax - newWindowMin;
            if (newWindowWidth > minimumWindowWidth(valueRange)) {
                m_windowWidth = newWindowWidth;
                m_windowLevel = (newWindowMin + currentWindowMax) * 0.5;
            }
        } else if (m_draggingMode == DraggingMode::WindowMax) {
            const double newWindowMax = currentWindowMax + deltaValue;
            const double newWindowWidth = newWindowMax - currentWindowMin;
            if (newWindowWidth > minimumWindowWidth(valueRange)) {
                m_windowWidth = newWindowWidth;
                m_windowLevel = (currentWindowMin + newWindowMax) * 0.5;
            }
        }

        m_windowLevel = std::clamp(m_windowLevel, m_minValue, m_maxValue);
        m_windowWidth = std::clamp(m_windowWidth,
                                   minimumWindowWidth(valueRange),
                                   valueRange);

        emit windowLevelChanged(m_windowLevel, m_windowWidth);
        update();
    }

    if (!m_histogram.isEmpty() && plotRect.contains(event->pos()) && plotRect.width() > 0.0) {
        const double ratio = std::clamp((event->pos().x() - plotRect.left()) / plotRect.width(), 0.0, 1.0);
        const int bin = qBound(0,
                               static_cast<int>(std::floor(ratio * static_cast<double>(m_histogram.size()))),
                               m_histogram.size() - 1);
        const double value = m_minValue +
                             ((static_cast<double>(bin) + 0.5) / static_cast<double>(m_histogram.size())) *
                                 (m_maxValue - m_minValue);
        QToolTip::showText(event->globalPos(),
                           QString("Value: %1\nCount: %2")
                               .arg(formatValue(value))
                               .arg(m_histogram.at(bin)));
    } else {
        QToolTip::hideText();
    }
}

void HistogramWidget::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton) {
        m_mousePressed = false;
        m_draggingMode = DraggingMode::None;
    }

    QWidget::mouseReleaseEvent(event);
}
