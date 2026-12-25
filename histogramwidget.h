#ifndef HISTOGRAMWIDGET_H
#define HISTOGRAMWIDGET_H

#include <QMouseEvent>
#include <QVector>
#include <QWidget>

#include <vtkImageData.h>
#include <vtkSmartPointer.h>

#include "visualizationtypes.h"

class QPainter;

/*
 * HistogramWidget 显示当前体数据或当前切片的灰度直方图，
 * 并提供窗口/窗位的可视化拖拽调整。
 *
 * 与 ImageViewer 的关系：
 * - ImageViewer 负责图像显示和切片状态；
 * - HistogramWidget 负责强度分布显示；
 * - 两者通过 windowLevelChanged 和 MainWindow 的同步逻辑联动。
 */
class HistogramWidget : public QWidget
{
    Q_OBJECT

public:
    enum class ScaleMode
    {
        // 线性显示，适合灰度分布比较均匀的图像。
        Linear,
        // 对数显示，适合大多数像素集中在少量灰度桶的医学图像。
        Logarithmic
    };

    explicit HistogramWidget(QWidget* parent = nullptr);
    ~HistogramWidget() override = default;

    void setImageData(vtkSmartPointer<vtkImageData> imageData);
    void setCurrentSlice(int slice);
    void setSliceOrientation(SliceOrientation orientation);
    void setScaleMode(ScaleMode mode);
    void setWindowLevel(double level, double width);

signals:
    void windowLevelChanged(double level, double width);

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;

private:
    enum class DraggingMode
    {
        None,
        // 拖动整个窗宽范围，保持宽度不变，只改窗位。
        WindowLevel,
        // 只拖动左边界，改变窗口下限。
        WindowMin,
        // 只拖动右边界，改变窗口上限。
        WindowMax
    };

    void calculateHistogram();
    void drawHistogram(QPainter* painter);
    void drawWindowLevelRange(QPainter* painter);

private:
    vtkSmartPointer<vtkImageData> m_imageData;
    QVector<int> m_histogram;
    ScaleMode m_scaleMode = ScaleMode::Linear;
    SliceOrientation m_sliceOrientation = SliceOrientation::Axial;
    double m_windowLevel = 128.0;
    double m_windowWidth = 255.0;
    double m_minValue = 0.0;
    double m_maxValue = 255.0;
    int m_currentSlice = 0;
    bool m_mousePressed = false;
    QPoint m_lastMousePos;
    DraggingMode m_draggingMode = DraggingMode::None;
};

#endif // HISTOGRAMWIDGET_H
