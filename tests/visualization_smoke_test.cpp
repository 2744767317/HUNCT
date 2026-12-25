#include "imageviewer.h"
#include "mprvolumeview.h"

#include <QApplication>
#include <QDir>
#include <QFileInfo>
#include <QImage>
#include <QPixmap>
#include <QRect>
#include <QTemporaryFile>
#include <QTextStream>
#include <QTimer>

#include <algorithm>
#include <array>
#include <cmath>

#include <vtkImageData.h>
#include <vtkMatrix3x3.h>

namespace
{
bool nearlyEqual(double actual, double expected, double tolerance)
{
    return std::abs(actual - expected) <= tolerance;
}

struct RenderStats
{
    double brightFraction = 0.0;
    double darkFraction = 0.0;
    QRect brightBounds;
};

RenderStats analyzeVolumeRender(const QImage& source)
{
    const QImage image = source.convertToFormat(QImage::Format_RGB32);
    const QRect sampleRect = image.rect().adjusted(8, 32, -8, -8);

    qint64 brightPixels = 0;
    qint64 darkPixels = 0;
    qint64 sampledPixels = 0;
    int minX = sampleRect.right();
    int minY = sampleRect.bottom();
    int maxX = sampleRect.left();
    int maxY = sampleRect.top();

    for (int y = sampleRect.top(); y <= sampleRect.bottom(); ++y) {
        const QRgb* row = reinterpret_cast<const QRgb*>(image.constScanLine(y));
        for (int x = sampleRect.left(); x <= sampleRect.right(); ++x) {
            const int luminance = qGray(row[x]);
            ++sampledPixels;
            if (luminance <= 10) {
                ++darkPixels;
            }
            if (luminance >= 32) {
                ++brightPixels;
                minX = std::min(minX, x);
                minY = std::min(minY, y);
                maxX = std::max(maxX, x);
                maxY = std::max(maxY, y);
            }
        }
    }

    RenderStats stats;
    if (sampledPixels > 0) {
        stats.brightFraction = static_cast<double>(brightPixels) /
                               static_cast<double>(sampledPixels);
        stats.darkFraction = static_cast<double>(darkPixels) /
                             static_cast<double>(sampledPixels);
    }
    if (brightPixels > 0) {
        stats.brightBounds = QRect(QPoint(minX, minY), QPoint(maxX, maxY));
    }
    return stats;
}

bool validateHetaoVolumeRender(ImageViewer* viewer,
                               const char* phase,
                               QTextStream* errorStream)
{
    auto* volumeView = viewer ? viewer->findChild<MprVolumeView*>() : nullptr;
    if (!volumeView || volumeView->width() <= 0 || volumeView->height() <= 0) {
        *errorStream << "3D volume view is unavailable\n";
        return false;
    }

    const QImage rendered = volumeView->grab().toImage();
    const RenderStats stats = analyzeVolumeRender(rendered);
    QTextStream(stdout) << phase << "_volume_bright_fraction=" << stats.brightFraction << '\n'
                        << phase << "_volume_dark_fraction=" << stats.darkFraction << '\n'
                        << phase << "_volume_bright_bounds=" << stats.brightBounds.x() << ','
                        << stats.brightBounds.y() << ','
                        << stats.brightBounds.width() << ','
                        << stats.brightBounds.height() << '\n';

    const bool visibleObject = stats.brightFraction >= 0.01 &&
                               stats.brightBounds.width() >= volumeView->width() * 0.12 &&
                               stats.brightBounds.height() >= volumeView->height() * 0.20;
    const bool transparentBackground = stats.brightFraction <= 0.35 &&
                                       stats.darkFraction >= 0.55;
    const bool unclippedObject = stats.brightBounds.width() <= volumeView->width() * 0.80 &&
                                 stats.brightBounds.height() <= volumeView->height() * 0.85;
    if (!visibleObject || !transparentBackground || !unclippedObject) {
        *errorStream << "3D rendering is blank, opaque, boxed, too small, or clipped\n";
        return false;
    }
    return true;
}

bool validateSignedAxisPermutation(QTextStream* errorStream)
{
    QTemporaryFile file(QDir::tempPath() + QStringLiteral("/hnuct_direction_XXXXXX.mha"));
    file.setAutoRemove(true);
    if (!file.open()) {
        *errorStream << "failed to create direction test MHA\n";
        return false;
    }

    const QByteArray header(
        "ObjectType = Image\n"
        "NDims = 3\n"
        "BinaryData = True\n"
        "BinaryDataByteOrderMSB = False\n"
        "CompressedData = False\n"
        "TransformMatrix = 1 0 0 0 0 1 0 1 0\n"
        "Offset = 10 20 30\n"
        "ElementSpacing = 0.5 1 2\n"
        "DimSize = 2 3 4\n"
        "ElementType = MET_FLOAT\n"
        "ElementDataFile = LOCAL\n");
    std::array<float, 24> voxels{};
    voxels[13] = 99.0f; // Input index (x=1, y=0, z=2).

    const qint64 voxelBytes = static_cast<qint64>(voxels.size() * sizeof(float));
    if (file.write(header) != header.size() ||
        file.write(reinterpret_cast<const char*>(voxels.data()), voxelBytes) != voxelBytes ||
        !file.flush()) {
        *errorStream << "failed to write direction test MHA\n";
        return false;
    }
    const QString path = file.fileName();
    file.close();

    ImageViewer viewer;
    if (!viewer.loadImage(path)) {
        *errorStream << "failed to load direction test MHA\n";
        return false;
    }

    const auto image = viewer.getImageData();
    const int* dimensions = image ? image->GetDimensions() : nullptr;
    double spacing[3] = {0.0, 0.0, 0.0};
    double origin[3] = {0.0, 0.0, 0.0};
    if (!image || !dimensions) {
        *errorStream << "direction test returned no image\n";
        return false;
    }
    image->GetSpacing(spacing);
    image->GetOrigin(origin);
    auto* landmark = static_cast<float*>(image->GetScalarPointer(1, 2, 0));
    vtkMatrix3x3* direction = image->GetDirectionMatrix();

    const bool dimensionsOk = dimensions[0] == 2 && dimensions[1] == 4 && dimensions[2] == 3;
    const bool spacingOk = nearlyEqual(spacing[0], 0.5, 1e-9) &&
                           nearlyEqual(spacing[1], 2.0, 1e-9) &&
                           nearlyEqual(spacing[2], 1.0, 1e-9);
    const bool originOk = nearlyEqual(origin[0], 10.0, 1e-9) &&
                          nearlyEqual(origin[1], 20.0, 1e-9) &&
                          nearlyEqual(origin[2], 30.0, 1e-9);
    bool directionOk = direction != nullptr;
    for (int row = 0; directionOk && row < 3; ++row) {
        for (int column = 0; column < 3; ++column) {
            const double expected = row == column ? 1.0 : 0.0;
            directionOk = directionOk && nearlyEqual(direction->GetElement(row, column), expected, 1e-12);
        }
    }
    const bool landmarkOk = landmark && nearlyEqual(*landmark, 99.0, 1e-6);

    if (!dimensionsOk || !spacingOk || !originOk || !directionOk || !landmarkOk) {
        *errorStream << "signed-axis direction normalization failed\n";
        return false;
    }
    QTextStream(stdout) << "signed_axis_permutation=passed\n";
    return true;
}
}

int main(int argc, char* argv[])
{
    QApplication app(argc, argv);

    if (argc != 3) {
        QTextStream(stderr) << "usage: visualization_smoke_test <volume.mha> <screenshot.png>\n";
        return 2;
    }

    const QString volumePath = QString::fromLocal8Bit(argv[1]);
    const QString screenshotPath = QString::fromLocal8Bit(argv[2]);

    QTextStream errorStream(stderr);
    if (!validateSignedAxisPermutation(&errorStream)) {
        return 7;
    }

    ImageViewer viewer;
    viewer.resize(1400, 900);
    viewer.setWindowTitle(QStringLiteral("HNUCT 可视化冒烟测试"));

    if (!viewer.loadImage(volumePath)) {
        QTextStream(stderr) << "failed to load: " << volumePath << '\n';
        return 3;
    }

    const double level = viewer.getWindowLevel();
    const double width = viewer.getWindowWidth();
    QTextStream(stdout) << "scalar_range=[" << viewer.getScalarMinimum()
                        << ", " << viewer.getScalarMaximum() << "]\n"
                        << "window_level=" << level << '\n'
                        << "window_width=" << width << '\n';

    if (!(width > 0.0) || !std::isfinite(level) || !std::isfinite(width)) {
        QTextStream(stderr) << "invalid automatic window/level\n";
        return 4;
    }

    if (QFileInfo(volumePath).fileName().compare(QStringLiteral("hetao03_clean.mha"),
                                                 Qt::CaseInsensitive) == 0 &&
        (!nearlyEqual(level, 0.01604, 0.0015) ||
         !nearlyEqual(width, 0.03209, 0.0030))) {
        QTextStream(stderr) << "hetao03 automatic window does not match the Slicer baseline\n";
        return 5;
    }

    viewer.show();
    const bool isHetaoBaseline = QFileInfo(volumePath).fileName().compare(
        QStringLiteral("hetao03_clean.mha"), Qt::CaseInsensitive) == 0;

    QTimer::singleShot(2500, &app, [&app, &viewer, screenshotPath, isHetaoBaseline]() {
        const QPixmap screenshot = viewer.grab();
        if (screenshot.isNull() || !screenshot.save(screenshotPath, "PNG")) {
            QTextStream(stderr) << "failed to save screenshot: " << screenshotPath << '\n';
            app.exit(6);
            return;
        }
        QTextStream renderErrorStream(stderr);
        if (isHetaoBaseline) {
            if (!validateHetaoVolumeRender(&viewer, "auto", &renderErrorStream)) {
                app.exit(8);
                return;
            }

            // 回归曾经可复现的手动操作：窗位拉到背景值、窗宽拉满。
            // 标量 0 必须继续完全透明，不能重新形成灰色体积边界盒。
            viewer.setWindowLevelWidth(viewer.getScalarMinimum(),
                                       viewer.getScalarMaximum() - viewer.getScalarMinimum());
            if (!validateHetaoVolumeRender(&viewer, "zero_level", &renderErrorStream)) {
                app.exit(9);
                return;
            }
        }
        app.quit();
    });

    return app.exec();
}
