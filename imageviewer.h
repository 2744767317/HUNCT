#ifndef IMAGEVIEWER_H
#define IMAGEVIEWER_H

#include <QColor>
#include <QImage>
#include <QWidget>

#include <array>

#include <vtkSmartPointer.h>

#include "visualizationtypes.h"

class QCheckBox;
class QPushButton;
class QSlider;
class QSpinBox;
class QTimer;
class QWidget;

class MprSliceView;
class MprVolumeView;
class vtkImageData;
class vtkMetaImageReader;
class vtkNIFTIImageReader;

/*
 * ImageViewer 是可视化页的核心控件。
 *
 * 主要职责：
 * 1. 读取 MHD/MHA、NIfTI、NIfTI.GZ 等体数据；
 * 2. 管理窗宽窗位、缩放、当前切面方向和十字光标；
 * 3. 组织三个 MPR 切面视图和一个 3D 体绘制/标签叠加视图；
 * 4. 维护一份可编辑的 labelData，支持简单刷子/橡皮擦标注。
 *
 * 二次开发提示：
 * - 新增文件格式：优先改 loadImage()/saveImage()；
 * - 新增显示参数：优先改 applySlicePresentation()/applyVolumePresentation()；
 * - 新增标注工具：优先从 MprSliceView 的刷子逻辑扩展。
 */
class ImageViewer : public QWidget
{
    Q_OBJECT

public:
    explicit ImageViewer(QWidget* parent = nullptr);
    ~ImageViewer() override = default;

    bool loadImage(const QString& fileName);
    bool saveImage(const QString& fileName);
    void setWindowLevel(double level);
    void setWindowWidth(double width);
    void setWindowLevelWidth(double level, double width);
    void resetWindowLevel();
    void setBackgroundColor(const QString& color);
    void loadTestImage();
    void setZoomLevel(int level);
    int getZoomLevel() const;

    void setCurrentSlice(int slice);
    int getCurrentSlice() const;

    double getWindowLevel() const;
    double getWindowWidth() const;
    int getTotalSlices() const;
    double getScalarMinimum() const;
    double getScalarMaximum() const;
    vtkSmartPointer<vtkImageData> getImageData() const;
    SliceOrientation getCurrentOrientation() const;

signals:
    void imageLoaded();
    void windowLevelChanged(double level, double width);
    void viewStateChanged();

private slots:
    void onSliceActivated(SliceOrientation orientation);
    void onSliceCrosshairChanged(const std::array<int, 3>& crosshair);
    void onSliceLabelModified();
    void onBrushModeToggled(bool checked);
    void onEraseModeToggled(bool checked);
    void onLabelVisibleToggled(bool checked);
    void onLabelOpacityChanged(int value);
    void onBrushRadiusChanged(int value);
    void onClearLabelClicked();
    void flushPendingLabelUpdate();

private:
    void setupViewer();
    void setupToolbar();
    void setupViewGrid();
    void applyToolbarStyle();
    bool adoptVolume(vtkSmartPointer<vtkImageData> imageData, bool seedDemoLabel);
    void createEmptyLabelVolume();
    void createDemoLabelVolume();
    void applyWindowLevelInternal(double level, double width, bool notify);
    void applyBackgroundColor();
    void applySlicePresentation();
    void applyVolumePresentation();
    void rebuildVolumeSurface();
    void scheduleVolumeRebuild();
    void setActiveOrientation(SliceOrientation orientation, bool notify);
    std::array<int, 3> clampedCrosshair(const std::array<int, 3>& crosshair) const;
    void updateCrosshair(const std::array<int, 3>& crosshair, bool notify);
    QImage currentSliceSnapshot() const;

private:
    vtkSmartPointer<vtkImageData> m_imageData;
    vtkSmartPointer<vtkImageData> m_labelData;
    vtkSmartPointer<vtkMetaImageReader> m_mhdReader;
    vtkSmartPointer<vtkNIFTIImageReader> m_niiReader;

    // 三个正交切面 + 一个离屏 3D 预览组成 2x2 视图布局。
    MprSliceView* m_axialView = nullptr;
    MprSliceView* m_coronalView = nullptr;
    MprSliceView* m_sagittalView = nullptr;
    MprVolumeView* m_volumeView = nullptr;
    QWidget* m_toolbarContainer = nullptr;
    QWidget* m_viewGridContainer = nullptr;

    // 可视化工具条控件。它们由 ImageViewer 内部管理，不直接暴露给 MainWindow。
    QCheckBox* m_showLabelCheck = nullptr;
    QCheckBox* m_brushCheck = nullptr;
    QCheckBox* m_eraseCheck = nullptr;
    QSlider* m_labelOpacitySlider = nullptr;
    QSpinBox* m_brushRadiusSpin = nullptr;
    QPushButton* m_autoWindowButton = nullptr;
    QPushButton* m_clearLabelButton = nullptr;
    QTimer* m_labelRefreshTimer = nullptr;

    // 当前显示状态。注意 m_crosshair 始终使用体数据坐标系中的 x/y/z 索引。
    QColor m_backgroundColor{Qt::black};
    std::array<int, 3> m_crosshair{{0, 0, 0}};
    SliceOrientation m_currentOrientation = SliceOrientation::Axial;
    double m_scalarMinimum = 0.0;
    double m_scalarMaximum = 255.0;
    double m_windowLevel = 128.0;
    double m_windowWidth = 255.0;
    int m_zoomLevel = 100;
    int m_brushRadius = 6;
    bool m_labelVisible = true;
    bool m_brushEditingEnabled = false;
    bool m_eraseMode = false;
    double m_labelOpacity = 0.45;
};

#endif // IMAGEVIEWER_H
