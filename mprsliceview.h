#pragma once

#include <QColor>
#include <QImage>
#include <QPoint>
#include <QRect>
#include <QSizeF>
#include <QWidget>

#include <array>

#include <vtkSmartPointer.h>

class vtkImageData;

#include "visualizationtypes.h"

/*
 * MprSliceView 表示一个正交切面视图。
 *
 * 它不使用 QVTK 交互控件，而是直接从 vtkImageData 中按当前方向抽样，
 * 再用 QPainter 绘制到 QWidget 上。这样做的优点是：
 * - UI 依赖更少，发布时不需要 QVTK Qt 插件；
 * - 切片、窗宽窗位、十字光标、标签叠加都在 Qt 绘制层可控；
 * - 便于后续加入自定义画笔、标尺、文字叠加等功能。
 */
class MprSliceView : public QWidget
{
    Q_OBJECT

public:
    explicit MprSliceView(SliceOrientation orientation, QWidget* parent = nullptr);

    void setVolumes(vtkSmartPointer<vtkImageData> imageData,
                    vtkSmartPointer<vtkImageData> labelData);
    void setCrosshair(const std::array<int, 3>& crosshair);
    void setWindowLevelWidth(double level, double width);
    void setBackgroundColor(const QColor& color);
    void setZoomPercent(int zoomPercent);
    void setLabelVisible(bool visible);
    void setLabelOpacity(double opacity);
    void setBrushRadius(int radius);
    void setBrushEditingEnabled(bool enabled);
    void setEraseMode(bool eraseMode);
    void setActive(bool active);

    SliceOrientation orientation() const;
    int sliceIndex() const;
    int sliceCount() const;
    int zoomPercent() const;
    QImage snapshotImage() const;

signals:
    void activated(SliceOrientation orientation);
    void crosshairChanged(const std::array<int, 3>& crosshair);
    void labelModified();

protected:
    void paintEvent(QPaintEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    QSize minimumSizeHint() const override;

private:
    struct VolumeIndex
    {
        // 体数据坐标索引。valid=false 表示鼠标落在图像区域外。
        int x = 0;
        int y = 0;
        int z = 0;
        bool valid = false;
    };

    void invalidateView();
    void rebuildCache() const;
    QSize sourceSliceSize() const;
    QSizeF sourceSliceSpacing() const;
    QSizeF sourceSlicePhysicalSize() const;
    QRect targetImageRect(const QSize& canvasSize) const;
    QPointF crosshairDisplayPoint(const QRect& drawRect) const;
    VolumeIndex mapWidgetPointToVolume(const QPoint& pos) const;
    bool applyBrushStroke(const VolumeIndex& center);
    double scalarAt(vtkImageData* imageData, int x, int y, int z) const;
    unsigned char labelAt(int x, int y, int z) const;
    std::array<int, 3> clampedCrosshair(const std::array<int, 3>& crosshair) const;

private:
    SliceOrientation m_orientation;
    vtkSmartPointer<vtkImageData> m_imageData;
    vtkSmartPointer<vtkImageData> m_labelData;
    std::array<int, 3> m_crosshair{{0, 0, 0}};
    QColor m_backgroundColor{Qt::black};
    double m_windowLevel = 40.0;
    double m_windowWidth = 400.0;
    int m_zoomPercent = 100;
    int m_brushRadius = 6;
    double m_labelOpacity = 0.45;
    bool m_labelVisible = true;
    bool m_brushEditingEnabled = false;
    bool m_eraseMode = false;
    bool m_active = false;
    bool m_leftButtonPressed = false;

    // 视图内容缓存。只有参数变化时才重建，避免每次 paintEvent 都重新抽样整张切片。
    mutable bool m_cacheDirty = true;
    mutable QImage m_cachedCanvas;
    mutable QRect m_cachedImageRect;
};
