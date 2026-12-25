#pragma once

#include <QColor>
#include <QImage>
#include <QPoint>
#include <QWidget>

#include <array>

#include <vtkSmartPointer.h>

class vtkActor;
class vtkColorTransferFunction;
class vtkImageData;
class vtkMarchingCubes;
class vtkPiecewiseFunction;
class vtkPolyDataMapper;
class vtkRenderWindow;
class vtkRenderer;
class vtkSphereSource;
class vtkVolume;
class vtkVolumeMapper;
class vtkVolumeProperty;
class vtkWindowToImageFilter;

/*
 * MprVolumeView 是右下角 3D 体绘制窗口。
 *
 * 它同样不依赖 QVTKOpenGLNativeWidget，而是使用 VTK 离屏渲染：
 * volumeData 通过 GPU 光线投射显示，labelData 通过 MarchingCubes 作为可选表面叠加，
 * 最终由 vtkRenderWindow 离屏渲染为 QImage 后交给 QWidget 显示。
 * 这样可以在当前 Qt6 发布包中减少 VTK Qt GUI 模块依赖。
 *
 * 体数据与标签始终是两层独立对象，切换标签可见性不能隐藏原始 CT 体。
 */
class MprVolumeView : public QWidget
{
    Q_OBJECT

public:
    explicit MprVolumeView(QWidget* parent = nullptr);

    void setLabelData(vtkSmartPointer<vtkImageData> labelData);
    void setVolumeData(vtkSmartPointer<vtkImageData> volumeData);
    void setWindowLevelWidth(double level, double width);
    void setCrosshair(const std::array<int, 3>& crosshair);
    void setBackgroundColor(const QColor& color);
    void setLabelVisible(bool visible);
    void setLabelOpacity(double opacity);

protected:
    void paintEvent(QPaintEvent* event) override;
    void resizeEvent(QResizeEvent* event) override;
    void mousePressEvent(QMouseEvent* event) override;
    void mouseMoveEvent(QMouseEvent* event) override;
    void mouseReleaseEvent(QMouseEvent* event) override;
    void wheelEvent(QWheelEvent* event) override;
    QSize minimumSizeHint() const override;

private:
    void initializeScene();
    void rebuildSurface();
    void rebuildVolume();
    void updateVolumeTransferFunctions();
    void resetCameraForVolume();
    void updateMarker();
    void renderToCache();

private:
    // VTK 离屏渲染管线 — label 表面。
    vtkSmartPointer<vtkImageData> m_labelData;
    vtkSmartPointer<vtkRenderer> m_renderer;
    vtkSmartPointer<vtkRenderWindow> m_renderWindow;
    vtkSmartPointer<vtkWindowToImageFilter> m_windowToImage;
    vtkSmartPointer<vtkMarchingCubes> m_surfaceExtractor;
    vtkSmartPointer<vtkPolyDataMapper> m_surfaceMapper;
    vtkSmartPointer<vtkActor> m_surfaceActor;
    vtkSmartPointer<vtkSphereSource> m_markerSource;
    vtkSmartPointer<vtkPolyDataMapper> m_markerMapper;
    vtkSmartPointer<vtkActor> m_markerActor;

    // VTK 离屏渲染管线 — GPU 体绘制。
    vtkSmartPointer<vtkImageData> m_volumeData;
    vtkSmartPointer<vtkVolumeMapper> m_volumeMapper;
    vtkSmartPointer<vtkVolumeProperty> m_volumeProperty;
    vtkSmartPointer<vtkColorTransferFunction> m_colorTransfer;
    vtkSmartPointer<vtkPiecewiseFunction> m_opacityTransfer;
    vtkSmartPointer<vtkVolume> m_volumeActor;
    bool m_hasVolumeData = false;

    // 交互状态：鼠标拖动旋转相机，滚轮缩放。
    std::array<int, 3> m_crosshair{{0, 0, 0}};
    QColor m_backgroundColor{QColor("#0f172a")};
    QPoint m_lastMousePos;
    bool m_leftButtonPressed = false;
    bool m_labelVisible = true;
    double m_labelOpacity = 0.9;
    bool m_hasVisibleSurface = false;
    bool m_initialized = false;
    double m_windowLevel = 128.0;
    double m_windowWidth = 255.0;
    bool m_resetCameraOnNextData = true;
    QImage m_cachedImage;
};
