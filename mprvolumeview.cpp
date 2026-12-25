#include "mprvolumeview.h"

#include <QMouseEvent>
#include <QPainter>
#include <QResizeEvent>
#include <QWheelEvent>
#include <QtGlobal>

#include <algorithm>
#include <array>
#include <cmath>

#include <vtkActor.h>
#include <vtkCamera.h>
#include <vtkColorTransferFunction.h>
#include <vtkGPUVolumeRayCastMapper.h>
#include <vtkImageData.h>
#include <vtkMarchingCubes.h>
#include <vtkPiecewiseFunction.h>
#include <vtkPolyData.h>
#include <vtkPolyDataMapper.h>
#include <vtkProperty.h>
#include <vtkRenderWindow.h>
#include <vtkRenderer.h>
#include <vtkSphereSource.h>
#include <vtkVolume.h>
#include <vtkVolumeProperty.h>
#include <vtkWindowToImageFilter.h>

namespace
{
QImage vtkRgbaImageToQImage(vtkImageData* imageData)
{
    if (!imageData) {
        return {};
    }

    const int* dims = imageData->GetDimensions();
    const int width = dims[0];
    const int height = dims[1];
    const int components = imageData->GetNumberOfScalarComponents();
    auto* pixels = static_cast<unsigned char*>(imageData->GetScalarPointer());
    if (!pixels || width <= 0 || height <= 0 || components <= 0) {
        return {};
    }

    QImage image(width, height, QImage::Format_ARGB32);
    const int stride = width * components;

    // VTK 的窗口抓图原点在左下角，Qt 图像原点在左上角，这里做一次垂直翻转。
    for (int y = 0; y < height; ++y) {
        const unsigned char* sourceLine = pixels + (height - 1 - y) * stride;
        QRgb* targetLine = reinterpret_cast<QRgb*>(image.scanLine(y));

        for (int x = 0; x < width; ++x) {
            const unsigned char* source = sourceLine + x * components;
            const unsigned char r = source[0];
            const unsigned char g = components > 1 ? source[1] : source[0];
            const unsigned char b = components > 2 ? source[2] : source[0];
            const unsigned char a = components > 3 ? source[3] : 255;
            targetLine[x] = qRgba(r, g, b, a);
        }
    }

    return image;
}
}

MprVolumeView::MprVolumeView(QWidget* parent)
    : QWidget(parent)
{
    setMouseTracking(true);
    setAutoFillBackground(false);
}

void MprVolumeView::setLabelData(vtkSmartPointer<vtkImageData> labelData)
{
    m_labelData = labelData;

    rebuildSurface();
}

void MprVolumeView::setVolumeData(vtkSmartPointer<vtkImageData> volumeData)
{
    if (m_volumeData == volumeData) {
        return;
    }

    m_volumeData = volumeData;
    m_resetCameraOnNextData = true;
    rebuildVolume();
}

void MprVolumeView::setWindowLevelWidth(double level, double width)
{
    const double normalizedWidth = std::max(width, 1e-12);
    if (m_windowLevel == level && m_windowWidth == normalizedWidth) {
        return;
    }

    m_windowLevel = level;
    m_windowWidth = normalizedWidth;
    updateVolumeTransferFunctions();

    renderToCache();
    update();
}

void MprVolumeView::setCrosshair(const std::array<int, 3>& crosshair)
{
    if (m_crosshair == crosshair) {
        return;
    }

    m_crosshair = crosshair;
    updateMarker();
    renderToCache();
    update();
}

void MprVolumeView::setBackgroundColor(const QColor& color)
{
    if (m_backgroundColor == color) {
        return;
    }

    m_backgroundColor = color;
    if (m_renderer) {
        m_renderer->SetBackground(color.redF(), color.greenF(), color.blueF());
    }

    renderToCache();
    update();
}

void MprVolumeView::setLabelVisible(bool visible)
{
    if (m_labelVisible == visible) {
        return;
    }

    m_labelVisible = visible;

    if (m_surfaceActor) {
        m_surfaceActor->SetVisibility(m_hasVisibleSurface && m_labelVisible);
    }

    updateMarker();
    renderToCache();
    update();
}

void MprVolumeView::setLabelOpacity(double opacity)
{
    const double clampedOpacity = qBound(0.0, opacity, 1.0);
    if (qFuzzyCompare(m_labelOpacity, clampedOpacity)) {
        return;
    }

    m_labelOpacity = clampedOpacity;

    if (m_surfaceActor) {
        m_surfaceActor->GetProperty()->SetOpacity(m_labelOpacity);
    }

    renderToCache();
    update();
}

void MprVolumeView::paintEvent(QPaintEvent* event)
{
    Q_UNUSED(event);

    if (m_cachedImage.size() != size()) {
        renderToCache();
    }

    QPainter painter(this);
    painter.fillRect(rect(), m_backgroundColor);

    if (!m_cachedImage.isNull()) {
        painter.drawImage(rect(), m_cachedImage);
    }

    painter.setPen(QPen(QColor("#334155"), 1.5));
    painter.setBrush(Qt::NoBrush);
    painter.drawRect(rect().adjusted(1, 1, -2, -2));

    painter.setPen(QColor("#e2e8f0"));
    painter.drawText(QRect(10, 8, width() - 20, 20),
                     Qt::AlignLeft | Qt::AlignVCenter,
                     QStringLiteral("3D 体绘制"));

    if (!m_hasVolumeData && !m_hasVisibleSurface) {
        painter.setPen(QColor("#94a3b8"));
        painter.drawText(rect(), Qt::AlignCenter, QStringLiteral("未加载体数据"));
    }
}

void MprVolumeView::resizeEvent(QResizeEvent* event)
{
    QWidget::resizeEvent(event);

    if (m_renderWindow) {
        m_renderWindow->SetSize(qMax(1, width()), qMax(1, height()));
    }

    renderToCache();
}

void MprVolumeView::mousePressEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton) {
        m_leftButtonPressed = true;
        m_lastMousePos = event->pos();
        event->accept();
        return;
    }

    QWidget::mousePressEvent(event);
}

void MprVolumeView::mouseMoveEvent(QMouseEvent* event)
{
    if (!m_leftButtonPressed || !m_renderer) {
        QWidget::mouseMoveEvent(event);
        return;
    }

    const QPoint delta = event->pos() - m_lastMousePos;
    m_lastMousePos = event->pos();

    vtkCamera* camera = m_renderer->GetActiveCamera();
    if (!camera) {
        return;
    }

    camera->Azimuth(-delta.x() * 0.6);
    camera->Elevation(-delta.y() * 0.6);
    camera->OrthogonalizeViewUp();
    m_renderer->ResetCameraClippingRange();

    renderToCache();
    update();
}

void MprVolumeView::mouseReleaseEvent(QMouseEvent* event)
{
    if (event->button() == Qt::LeftButton) {
        m_leftButtonPressed = false;
        event->accept();
        return;
    }

    QWidget::mouseReleaseEvent(event);
}

void MprVolumeView::wheelEvent(QWheelEvent* event)
{
    if (!m_renderer || event->angleDelta().y() == 0) {
        QWidget::wheelEvent(event);
        return;
    }

    vtkCamera* camera = m_renderer->GetActiveCamera();
    if (!camera) {
        return;
    }

    const double factor = event->angleDelta().y() > 0 ? 1.15 : (1.0 / 1.15);
    camera->Dolly(factor);
    m_renderer->ResetCameraClippingRange();

    renderToCache();
    update();
    event->accept();
}

QSize MprVolumeView::minimumSizeHint() const
{
    return QSize(220, 220);
}

void MprVolumeView::initializeScene()
{
    /*
     * 3D 体绘制使用离屏 VTK 渲染。
     * QWidget 只负责显示渲染结果的 QImage，这样不用在 Qt 布局里嵌入原生 VTK 窗口。
     */
    if (m_initialized) {
        return;
    }

    m_renderer = vtkSmartPointer<vtkRenderer>::New();
    m_renderer->SetBackground(m_backgroundColor.redF(),
                              m_backgroundColor.greenF(),
                              m_backgroundColor.blueF());

    m_renderWindow = vtkSmartPointer<vtkRenderWindow>::New();
    m_renderWindow->SetOffScreenRendering(true);
    m_renderWindow->AddRenderer(m_renderer);
    m_renderWindow->SetSize(qMax(1, width()), qMax(1, height()));

    m_surfaceExtractor = vtkSmartPointer<vtkMarchingCubes>::New();
    m_surfaceExtractor->ComputeNormalsOn();
    m_surfaceExtractor->ComputeGradientsOff();
    m_surfaceExtractor->SetValue(0, 0.5);

    m_surfaceMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    m_surfaceMapper->SetInputConnection(m_surfaceExtractor->GetOutputPort());
    m_surfaceMapper->ScalarVisibilityOff();

    m_surfaceActor = vtkSmartPointer<vtkActor>::New();
    m_surfaceActor->SetMapper(m_surfaceMapper);
    m_surfaceActor->GetProperty()->SetColor(0.956, 0.447, 0.713);
    m_surfaceActor->GetProperty()->SetOpacity(m_labelOpacity);
    m_surfaceActor->GetProperty()->SetSpecular(0.15);
    m_surfaceActor->GetProperty()->SetSpecularPower(18.0);
    m_surfaceActor->VisibilityOff();
    m_renderer->AddActor(m_surfaceActor);

    m_markerSource = vtkSmartPointer<vtkSphereSource>::New();
    m_markerSource->SetThetaResolution(18);
    m_markerSource->SetPhiResolution(18);

    m_markerMapper = vtkSmartPointer<vtkPolyDataMapper>::New();
    m_markerMapper->SetInputConnection(m_markerSource->GetOutputPort());

    m_markerActor = vtkSmartPointer<vtkActor>::New();
    m_markerActor->SetMapper(m_markerMapper);
    m_markerActor->GetProperty()->SetColor(0.980, 0.792, 0.082);
    m_markerActor->GetProperty()->SetOpacity(0.95);
    m_markerActor->VisibilityOff();
    m_renderer->AddActor(m_markerActor);

    // GPU volume rendering pipeline.
    m_colorTransfer = vtkSmartPointer<vtkColorTransferFunction>::New();
    m_opacityTransfer = vtkSmartPointer<vtkPiecewiseFunction>::New();

    m_volumeProperty = vtkSmartPointer<vtkVolumeProperty>::New();
    m_volumeProperty->SetColor(m_colorTransfer);
    m_volumeProperty->SetScalarOpacity(m_opacityTransfer);
    m_volumeProperty->ShadeOn();
    m_volumeProperty->SetInterpolationTypeToLinear();
    m_volumeProperty->SetAmbient(0.2);
    m_volumeProperty->SetDiffuse(0.8);
    m_volumeProperty->SetSpecular(0.2);
    m_volumeProperty->SetSpecularPower(12.0);

    auto gpuVolumeMapper = vtkSmartPointer<vtkGPUVolumeRayCastMapper>::New();
    gpuVolumeMapper->SetBlendModeToComposite();
    gpuVolumeMapper->AutoAdjustSampleDistancesOn();
    gpuVolumeMapper->UseJitteringOn();
    m_volumeMapper = gpuVolumeMapper;

    m_volumeActor = vtkSmartPointer<vtkVolume>::New();
    m_volumeActor->SetMapper(m_volumeMapper);
    m_volumeActor->SetProperty(m_volumeProperty);
    m_volumeActor->VisibilityOff();
    m_renderer->AddViewProp(m_volumeActor);

    m_windowToImage = vtkSmartPointer<vtkWindowToImageFilter>::New();
    m_windowToImage->SetInput(m_renderWindow);
    m_windowToImage->SetInputBufferTypeToRGBA();
    m_windowToImage->ReadFrontBufferOff();

    m_initialized = true;
}

void MprVolumeView::rebuildSurface()
{
    /*
     * 使用 MarchingCubes 从标签体提取等值面。
     * 标签值大于 0 的区域会形成 3D 表面，用于快速检查标注的大致空间形状。
     */
    initializeScene();

    if (!m_labelData || m_labelData->GetNumberOfPoints() == 0) {
        m_hasVisibleSurface = false;
        if (m_surfaceActor) {
            m_surfaceActor->VisibilityOff();
        }
        updateMarker();
        renderToCache();
        update();
        return;
    }

    m_surfaceExtractor->SetInputData(m_labelData);
    m_surfaceExtractor->Update();

    vtkPolyData* polyData = m_surfaceExtractor->GetOutput();
    const bool hasGeometry = polyData && polyData->GetNumberOfPoints() > 0;
    m_hasVisibleSurface = hasGeometry;

    m_surfaceActor->GetProperty()->SetOpacity(m_labelOpacity);
    m_surfaceActor->SetVisibility(hasGeometry && m_labelVisible);

    if (hasGeometry && !m_hasVolumeData && m_resetCameraOnNextData) {
        resetCameraForVolume();
        m_resetCameraOnNextData = false;
    }

    updateMarker();
    renderToCache();
    update();
}

void MprVolumeView::rebuildVolume()
{
    initializeScene();

    if (!m_volumeData || m_volumeData->GetNumberOfPoints() == 0) {
        m_hasVolumeData = false;
        if (m_volumeActor) m_volumeActor->VisibilityOff();
        renderToCache();
        update();
        return;
    }

    m_volumeMapper->SetInputData(m_volumeData);
    m_hasVolumeData = true;
    m_volumeActor->VisibilityOn();
    updateVolumeTransferFunctions();

    if (m_resetCameraOnNextData) {
        resetCameraForVolume();
        m_resetCameraOnNextData = false;
    }

    renderToCache();
    update();
}

void MprVolumeView::updateVolumeTransferFunctions()
{
    if (!m_volumeData || !m_colorTransfer || !m_opacityTransfer) {
        return;
    }

    double scalarRange[2] = {0.0, 0.0};
    m_volumeData->GetScalarRange(scalarRange);
    const double scalarSpan = std::max(scalarRange[1] - scalarRange[0], 1e-12);
    const double minimumWidth = std::max(scalarSpan * 1e-6, 1e-12);
    const double width = std::clamp(m_windowWidth, minimumWidth, scalarSpan);
    const double level = std::clamp(m_windowLevel, scalarRange[0], scalarRange[1]);
    const double windowLow = level - width * 0.5;
    const double windowHigh = level + width * 0.5;

    /*
     * 颜色沿窗宽做线性灰阶；透明度在窗口低端保留一段全透明区。
     * 对重建衰减系数这种“0 背景 + 小数前景”的数据，必须保证 0 不会被赋予
     * 非零透明度，否则体数据的长方体边界会被误画成灰色实心盒子。
     */
    const double transferLow = std::min(scalarRange[0], windowLow);
    m_colorTransfer->RemoveAllPoints();
    m_colorTransfer->AddRGBPoint(transferLow, 0.0, 0.0, 0.0);
    m_colorTransfer->AddRGBPoint(windowLow + width * 0.25, 0.22, 0.22, 0.22);
    m_colorTransfer->AddRGBPoint(level, 0.55, 0.55, 0.55);
    m_colorTransfer->AddRGBPoint(windowLow + width * 0.80, 0.84, 0.84, 0.84);
    m_colorTransfer->AddRGBPoint(windowHigh, 1.0, 1.0, 1.0);
    if (scalarRange[1] > windowHigh) {
        m_colorTransfer->AddRGBPoint(scalarRange[1], 1.0, 1.0, 1.0);
    }

    /*
     * 用户手动把窗位拉到零附近时，windowLow 可能小于 0。若仍直接按
     * windowLow 布置透明度节点，标量 0 会落在两个节点之间并被插值得到
     * 非零透明度，零背景就会重新显示成灰盒。因此对“最小值约为 0”的体，
     * 显式把实际背景值锚定为全透明，并从背景值之后才开始提高不透明度。
     */
    const double zeroTolerance = std::max(scalarSpan * 1e-6, 1e-12);
    const bool hasNearZeroBackground = std::abs(scalarRange[0]) <= zeroTolerance &&
                                       scalarRange[1] > zeroTolerance;
    const double opacityWindowLow = hasNearZeroBackground
        ? std::max(windowLow, scalarRange[0])
        : windowLow;
    const double opacityWindowHigh = std::max(windowHigh, opacityWindowLow + minimumWidth);
    const double opacityWindowSpan = opacityWindowHigh - opacityWindowLow;

    m_opacityTransfer->RemoveAllPoints();
    m_opacityTransfer->AddPoint(transferLow, 0.0);
    if (hasNearZeroBackground && scalarRange[0] > transferLow) {
        m_opacityTransfer->AddPoint(scalarRange[0], 0.0);
    }
    m_opacityTransfer->AddPoint(opacityWindowLow + opacityWindowSpan * 0.08, 0.0);
    m_opacityTransfer->AddPoint(opacityWindowLow + opacityWindowSpan * 0.25, 0.03);
    m_opacityTransfer->AddPoint(opacityWindowLow + opacityWindowSpan * 0.55, 0.18);
    m_opacityTransfer->AddPoint(opacityWindowLow + opacityWindowSpan * 0.80, 0.50);
    m_opacityTransfer->AddPoint(opacityWindowHigh, 0.85);
    if (scalarRange[1] > opacityWindowHigh) {
        m_opacityTransfer->AddPoint(scalarRange[1], 0.95);
    }

    double spacing[3] = {1.0, 1.0, 1.0};
    m_volumeData->GetSpacing(spacing);
    const double unitDistance = std::sqrt(spacing[0] * spacing[0] +
                                          spacing[1] * spacing[1] +
                                          spacing[2] * spacing[2]);
    m_volumeProperty->SetScalarOpacityUnitDistance(std::max(unitDistance, 1e-6));
    m_volumeProperty->Modified();
}

void MprVolumeView::resetCameraForVolume()
{
    if (!m_renderer) {
        return;
    }

    m_renderer->ResetCamera();
    vtkCamera* camera = m_renderer->GetActiveCamera();
    if (camera) {
        // ResetCamera 默认沿 Z 轴观察；此时 ViewUp 不能也取 Z 轴，否则相机基向量退化。
        camera->SetViewUp(0.0, 1.0, 0.0);
        camera->Azimuth(-35.0);
        camera->Elevation(25.0);
        // 让主体在初始视图中占据约一半高度，接近 Slicer 的默认观察尺度，
        // 同时保留旋转时所需的边缘余量。
        camera->Dolly(1.50);
        camera->OrthogonalizeViewUp();
    }
    m_renderer->ResetCameraClippingRange();
}

void MprVolumeView::updateMarker()
{
    /*
     * 黄色小球表示三视图十字光标在三维空间中的当前位置。
     * 位置根据 labelData 的 origin/spacing 从体素索引转换到物理坐标。
     */
    if (!m_markerActor) {
        return;
    }

    if (!m_labelData || !m_hasVisibleSurface || !m_labelVisible) {
        m_markerActor->VisibilityOff();
        return;
    }

    const int* dims = m_labelData->GetDimensions();
    const std::array<int, 3> clamped = {{
        qBound(0, m_crosshair[0], qMax(0, dims[0] - 1)),
        qBound(0, m_crosshair[1], qMax(0, dims[1] - 1)),
        qBound(0, m_crosshair[2], qMax(0, dims[2] - 1))
    }};

    double origin[3] = {0.0, 0.0, 0.0};
    double spacing[3] = {1.0, 1.0, 1.0};
    m_labelData->GetOrigin(origin);
    m_labelData->GetSpacing(spacing);

    const double center[3] = {
        origin[0] + spacing[0] * static_cast<double>(clamped[0]),
        origin[1] + spacing[1] * static_cast<double>(clamped[1]),
        origin[2] + spacing[2] * static_cast<double>(clamped[2])
    };

    const double radius = std::max({std::abs(spacing[0]), std::abs(spacing[1]), std::abs(spacing[2]), 1.0}) * 1.5;

    m_markerSource->SetCenter(center);
    m_markerSource->SetRadius(radius);
    m_markerSource->Update();
    m_markerActor->VisibilityOn();
}

void MprVolumeView::renderToCache()
{
    /*
     * 把离屏 VTK render window 抓成 QImage 缓存。
     * paintEvent 只绘制缓存图，避免 Qt 绘制流程直接依赖 VTK 原生窗口。
     */
    if (!isVisible() && width() <= 0 && height() <= 0) {
        return;
    }

    initializeScene();

    if (!m_renderWindow || !m_windowToImage) {
        return;
    }

    const int targetWidth = qMax(1, width());
    const int targetHeight = qMax(1, height());
    m_renderWindow->SetSize(targetWidth, targetHeight);
    m_renderWindow->Render();

    m_windowToImage->Modified();
    m_windowToImage->Update();
    m_cachedImage = vtkRgbaImageToQImage(m_windowToImage->GetOutput());
}
