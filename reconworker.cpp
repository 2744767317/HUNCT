#include "reconworker.h"

#include "cudautils.h"
#include "itkioregistry.h"
#include "nativefilepath.h"
#include "reconlimits.h"

#include <stdexcept>
#include <string>
#include <vector>

#include <QByteArray>
#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QUuid>

#ifdef _WIN32
#  define NOMINMAX
#  include <windows.h>
#endif

#include <itkImageFileReader.h>
#include <itkImageFileWriter.h>
#include <itkMacro.h>
#include <itkPermuteAxesImageFilter.h>
#include <itkChangeInformationImageFilter.h>

ReconWorker::ReconWorker(const Task& task, QObject* parent)
    : QObject(parent), m_task(task)
{
    /*
     * Task 在构造时拷贝进 worker。
     * 之后 UI 参数即使被用户修改，也不会影响已经启动的这次重建。
     */
}

void ReconWorker::requestStop()
{
    m_stopRequested.storeRelease(1);
}

bool ReconWorker::stopRequested() const
{
    return m_stopRequested.loadAcquire() != 0;
}

void ReconWorker::validateTask() const
{
    /* 在真正进入 ITK / RTK 计算前先快速失败，
     * 这样可以尽早拦截空路径、空几何、非法体尺寸等明显问题。
     */
    if (m_task.projectionDirectory.trimmed().isEmpty())
        throw std::invalid_argument("Projection directory is empty.");

    if (m_task.outputFilePath.trimmed().isEmpty())
        throw std::invalid_argument("Output file path is empty.");

    QFileInfo dirInfo(m_task.projectionDirectory);
    if (!dirInfo.exists() || !dirInfo.isDir())
        throw std::runtime_error("Projection directory does not exist: " + m_task.projectionDirectory.toStdString());

    if (m_task.geometryParams.views.empty())
        throw std::invalid_argument("GeometryParams.views is empty.");

    const QDir projectionDir(m_task.projectionDirectory);
    const int projectionFileCount = projectionDir
                                      .entryList(QStringList() << QStringLiteral("*.mha")
                                                               << QStringLiteral("*.MHA"),
                                                 QDir::Files)
                                      .size();
    if (projectionFileCount == 0)
        throw std::runtime_error("No .mha projection files found in: " + m_task.projectionDirectory.toStdString());

    if (static_cast<int>(m_task.geometryParams.views.size()) != projectionFileCount)
    {
        throw std::runtime_error(
            "Geometry view count (" + std::to_string(m_task.geometryParams.views.size()) +
            ") does not match projection file count (" + std::to_string(projectionFileCount) + ").");
    }

    if (projectionFileCount < ReconLimits::MinFdkProjections)
    {
        throw std::runtime_error(
            "FDK requires at least " + std::to_string(ReconLimits::MinFdkProjections) +
            " projection files, but directory has " + std::to_string(projectionFileCount) + ".");
    }

#ifdef RTK_USE_CUDA
    if (m_task.useCuda && projectionFileCount < ReconLimits::MinCudaProjections)
    {
        throw std::runtime_error(
            "CUDA reconstruction requires at least " +
            std::to_string(ReconLimits::MinCudaProjections) +
            " projection files, but directory has " + std::to_string(projectionFileCount) +
            ". Use CPU reconstruction or acquire more projections.");
    }
#endif

    if (m_task.volumeParams.size[0] == 0 ||
        m_task.volumeParams.size[1] == 0 ||
        m_task.volumeParams.size[2] == 0)
    {
        throw std::invalid_argument("Volume size must be > 0 in all dimensions.");
    }

    if (m_task.algorithm == Algorithm::SART)
    {
        if (m_task.sartParams.numberOfIterations == 0)
            throw std::invalid_argument("SART numberOfIterations must be > 0.");

        if (m_task.sartParams.numberOfProjectionsPerSubset == 0)
            throw std::invalid_argument("SART numberOfProjectionsPerSubset must be > 0.");
    }
}

FdkPipeline::ProjectionFileParams ReconWorker::buildProjectionFileParams() const
{
    /* Worker 与 pipeline 的边界尽量保持简单：
     * Task 保留 Qt 类型，进入底层重建时再转换成 STL 类型。
     */
    FdkPipeline::ProjectionFileParams params;
    params.directory = QString(QDir::toNativeSeparators(m_task.projectionDirectory)).toUtf8().toStdString();

    for (const auto& ext : m_task.extensions)
        params.extensions.push_back(ext.toUtf8().toStdString());

    return params;
}

FdkPipeline::GeometryType::Pointer ReconWorker::buildGeometry() const
{
    // 几何构造统一交给 FdkPipeline，FDK/SART 共用同一套 view 参数。
    return FdkPipeline::BuildGeometry(m_task.geometryParams);
}

void ReconWorker::writeImage(ImageType::Pointer image, const QString& outputFilePath)
{
    /* 当前工程在 UI 侧按 X / Z / Y 的顺序组织重建参数，
     * 为了避免到处分散坐标修正逻辑，这里在落盘前统一做一次轴置换。
     */
    using PermuteType = itk::PermuteAxesImageFilter<ImageType>;
    auto permute = PermuteType::New();
    auto axes = PermuteType::PermuteOrderArrayType();
    axes.SetElement(0, 0);
    axes.SetElement(1, 2);
    axes.SetElement(2, 1);
    permute->SetOrder(axes);
    permute->SetInput(image);

    // 这里是从 RTK 内部 X/Z/Y 到产品 X/Y/Z 的坐标约定转换。
    // PermuteAxes 本身保持物理坐标不变，须同时转换原点并重置方向，
    // 否则非立方体的切面方向及 MD 指定的输出原点仍是内部坐标。
    using InfoType = itk::ChangeInformationImageFilter<ImageType>;
    auto outputInfoFilter = InfoType::New();
    outputInfoFilter->SetInput(permute->GetOutput());
    auto outputOrigin = image->GetOrigin();
    std::swap(outputOrigin[1], outputOrigin[2]);
    outputInfoFilter->SetOutputOrigin(outputOrigin);
    outputInfoFilter->ChangeOriginOn();
    ImageType::DirectionType outputDirection;
    outputDirection.SetIdentity();
    outputInfoFilter->SetOutputDirection(outputDirection);
    outputInfoFilter->ChangeDirectionOn();

    using WriterType = itk::ImageFileWriter<ImageType>;
    auto writer = WriterType::New();
    const QFileInfo outputInfo(outputFilePath);
    const QString suffix = outputInfo.suffix();
    const QString temporaryFileName =
        outputInfo.completeBaseName() + QStringLiteral(".hnuct-tmp-") +
        QUuid::createUuid().toString(QUuid::WithoutBraces) +
        (suffix.isEmpty() ? QString() : QStringLiteral(".") + suffix);
    const QString temporaryPath = outputInfo.dir().filePath(temporaryFileName);
    const QString temporaryPathNative = QDir::toNativeSeparators(temporaryPath);
    const QString outputPathNativeQString = QDir::toNativeSeparators(outputFilePath);
    const std::string temporaryPathForItk = NativeFilePath::forItk(
        temporaryPathNative.toUtf8().toStdString());
    writer->SetFileName(temporaryPathForItk.c_str());
    writer->SetInput(outputInfoFilter->GetOutput());
    // 轴置换后的完整输出体约 1.72 GiB（768³ float）。分块写盘避免
    // ImageFileWriter 再申请整幅输出缓存，降低重建完成阶段的 RAM 峰值。
    writer->SetNumberOfStreamDivisions(16);

    try
    {
        writer->Update();

#ifdef _WIN32
        const auto* temporaryWide = reinterpret_cast<const wchar_t*>(temporaryPathNative.utf16());
        const auto* outputWide = reinterpret_cast<const wchar_t*>(outputPathNativeQString.utf16());
        if (!MoveFileExW(
                temporaryWide,
                outputWide,
                MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
        {
            const DWORD errorCode = GetLastError();
            QFile::remove(temporaryPath);
            throw std::runtime_error(
                "Failed to replace reconstruction output atomically (Windows error " +
                std::to_string(static_cast<unsigned long>(errorCode)) + ").");
        }
#else
        if (QFile::exists(outputFilePath) && !QFile::remove(outputFilePath))
        {
            QFile::remove(temporaryPath);
            throw std::runtime_error("Failed to replace the existing reconstruction output.");
        }
        if (!QFile::rename(temporaryPath, outputFilePath))
            throw std::runtime_error("Failed to finalize the reconstruction output file.");
#endif
    }
    catch (...)
    {
        QFile::remove(temporaryPath);
        throw;
    }
}

void ReconWorker::process()
{
    /* 线程入口。
     * 一个 ReconWorker 只处理一份由 MainWindow 组装好的不可变 Task。
     */
    emit started();

    try
    {
        const auto shouldStop = [this]() { return stopRequested(); };
        m_task.projectionImageParams.shouldStop = shouldStop;
        m_task.projectionImageParams.i0Progress =
            [this](std::size_t current, std::size_t total) {
                emit progress(QStringLiteral("正在估计全局空气 I0：%1 / %2")
                                  .arg(current)
                                  .arg(total));
            };
        m_task.fdkParams.shouldStop = shouldStop;
        m_task.initParams.fdkParams.shouldStop = shouldStop;
        m_task.sartParams.shouldStop = shouldStop;
        m_task.tvParams.shouldStop = shouldStop;

        HnuctEnsureItkImageIORegistered();
        validateTask();

        if (m_task.projectionImageParams.computeLineIntegral &&
            m_task.projectionImageParams.estimateGlobalI0 &&
            !m_task.projectionImageParams.i0.has_value())
        {
            emit progress(QStringLiteral("正在用整批投影的固定空气区估计统一 I0..."));
            const double i0 = FdkPipeline::EstimateGlobalI0(
                buildProjectionFileParams(),
                m_task.projectionImageParams);
            m_task.projectionImageParams.i0 = i0;
            emit progress(QStringLiteral("全局 I0=%1，开始负对数与重建")
                              .arg(i0, 0, 'f', 6));
        }

#ifdef RTK_USE_CUDA
        /*
         * 如果本次任务使用 CUDA，在 process() 退出时强制重置 CUDA 设备上下文。
         * 这会把 RTK/ITK CudaImage 占用的显存（包括 CUDA 运行时的内存池缓存）全部释放，
         * 避免用户看到“上次重建的显存没释放”或多次重建后显存不断累积。
         */
        struct CudaResetGuard
        {
            bool useCuda = false;
            ~CudaResetGuard()
            {
                if (useCuda)
                    HnuctCudaResetDevice();
            }
        } cudaResetGuard;
        cudaResetGuard.useCuda = m_task.useCuda;

        if (m_task.useCuda)
        {
            QString cudaError;
            if (!HnuctCudaInitForCurrentThread(&cudaError))
                throw std::runtime_error(cudaError.toStdString());
        }
#endif

        if (stopRequested())
        {
            emit canceled("Reconstruction canceled before start.");
            return;
        }

        ImageType::Pointer recon;

        switch (m_task.algorithm)
        {
        case Algorithm::FDK:
            emit progress("Starting FDK reconstruction...");
#ifdef RTK_USE_CUDA
            if (m_task.useCuda)
                recon = runFdkCuda();
            else
                recon = runFdkCpu();
#else
            if (m_task.useCuda)
                throw std::runtime_error(
                    "CUDA FDK was selected, but this build has no CUDA support.");
            recon = runFdkCpu();
#endif
            break;

        case Algorithm::SART:
            emit progress("Starting SART reconstruction...");
            recon = runWithCudaFallback(
                [this]() { return runSartCpu(); },
                [this]() { return runSartCuda(); });
            break;

        default:
            throw std::runtime_error("Unknown reconstruction algorithm.");
        }

        if (stopRequested())
        {
            emit canceled("Reconstruction canceled.");
            return;
        }

        if (!recon)
            throw std::runtime_error("Reconstruction result is null.");

        emit progress("Writing reconstruction image...");
        writeImage(recon, m_task.outputFilePath);

        if (stopRequested())
        {
            emit canceled("Reconstruction canceled after reconstruction.");
            return;
        }

        emit finished(m_task.outputFilePath);
    }
    catch (const itk::ExceptionObject& e)
    {
        qCritical() << "[ReconWorker] Caught ITK/RTK exception:" << e.what();
        if (stopRequested())
        {
            emit canceled("Reconstruction canceled.");
            return;
        }
        emit failed(QString("ITK/RTK error: %1").arg(e.what()));
    }
    catch (const std::exception& e)
    {
        qCritical() << "[ReconWorker] Caught std::exception:" << e.what();
        if (stopRequested())
        {
            emit canceled("Reconstruction canceled.");
            return;
        }
        emit failed(QString("Reconstruction error: %1").arg(e.what()));
    }
    catch (...)
    {
        qCritical() << "[ReconWorker] Caught unknown exception.";
        if (stopRequested())
        {
            emit canceled("Reconstruction canceled.");
            return;
        }
        emit failed("Unknown reconstruction error.");
    }
}

ReconWorker::ImageType::Pointer ReconWorker::runWithCudaFallback(
    const std::function<ImageType::Pointer()>& cpuFn,
    const std::function<ImageType::Pointer()>& cudaFn)
{
#ifdef RTK_USE_CUDA
    if (m_task.useCuda)
    {
        try
        {
            return cudaFn();
        }
        catch (const itk::ExceptionObject& e)
        {
            qCritical() << "[ReconWorker] CUDA path threw ITK/RTK exception:" << e.what();
            if (stopRequested())
                return nullptr;

            emit progress(QStringLiteral("CUDA 重建失败，自动改用 CPU：%1")
                              .arg(QString::fromUtf8(e.what())));
            if (stopRequested())
                return nullptr;

            return cpuFn();
        }
        catch (const std::exception& e)
        {
            qCritical() << "[ReconWorker] CUDA path threw std::exception:" << e.what();
            if (stopRequested())
                return nullptr;

            emit progress(QStringLiteral("CUDA 重建失败，自动改用 CPU：%1").arg(e.what()));
            if (stopRequested())
                return nullptr;

            return cpuFn();
        }
    }
#endif
    return cpuFn();
}

ReconWorker::ImageType::Pointer ReconWorker::runFdkCpu()
{
    /*
     * CPU FDK 当前仍需把整套投影放进内存。对高分辨率大角度数据，
     * 先根据首张投影头信息估算原始 float 投影栈；若这一个数组就会
     * 吃掉大部分可用内存，提前给出明确提示，避免在 ITK 分配阶段失败。
     */
    const auto fileParams = buildProjectionFileParams();
    const auto projectionFiles = FdkPipeline::CollectProjectionFiles(fileParams);
    if (!projectionFiles.empty())
    {
        using HeaderReaderType = itk::ImageFileReader<ImageType>;
        auto headerReader = HeaderReaderType::New();
        headerReader->SetFileName(NativeFilePath::forItk(projectionFiles.front()));
        headerReader->UpdateOutputInformation();
        const auto imageSize = headerReader->GetOutput()->GetLargestPossibleRegion().GetSize();
        const long double projectionBytes = static_cast<long double>(imageSize[0]) *
            static_cast<long double>(imageSize[1]) *
            static_cast<long double>(projectionFiles.size()) * sizeof(ImageType::PixelType);

#ifdef _WIN32
        MEMORYSTATUSEX memoryStatus{};
        memoryStatus.dwLength = sizeof(memoryStatus);
        if (GlobalMemoryStatusEx(&memoryStatus))
        {
            const long double availableBytes = static_cast<long double>(memoryStatus.ullAvailPhys);
            // 给 FDK 滤波缓存、输出体和其它进程保留至少 35% 可用 RAM。
            if (projectionBytes > availableBytes * 0.65L)
            {
                const double stackGiB = static_cast<double>(projectionBytes / (1024.0L * 1024.0L * 1024.0L));
                const double availableGiB = static_cast<double>(availableBytes / (1024.0L * 1024.0L * 1024.0L));
                throw std::runtime_error(
                    "CPU FDK stopped before allocation: the projection stack alone is estimated at " +
                    std::to_string(stackGiB) + " GiB, while currently available physical memory is " +
                    std::to_string(availableGiB) + " GiB. This dataset needs the CUDA streaming FDK path; "
                    "select CUDA reconstruction and close other memory-intensive applications.");
            }
        }
#endif
    }

    // FDK CPU 路径：构造几何、读取投影、进入解析重建滤波器。
    auto geometry = buildGeometry();

    if (stopRequested())
        return nullptr;

    auto projections = FdkPipeline::ReadProjections(
        fileParams,
        m_task.projectionImageParams);

    if (stopRequested())
        return nullptr;

    /* 一旦进入 RTK 内部的 Update()，外部就很难再细粒度打断它。
     * 因此这里只能在进入重建主滤波器之前做一次停止检查。
     */
    return FdkPipeline::ReconstructCpu(
        projections,
        geometry,
        m_task.volumeParams,
        m_task.fdkParams);
}

#ifdef RTK_USE_CUDA
ReconWorker::ImageType::Pointer ReconWorker::runFdkCuda()
{
    auto geometry = buildGeometry();

    if (stopRequested())
        return nullptr;

    const auto fileParams = buildProjectionFileParams();

    m_task.fdkParams.slabProgress = [this](std::size_t current, std::size_t total) {
        emit progress(QStringLiteral("CUDA FDK 分块重建 %1 / %2")
                          .arg(current)
                          .arg(total));
    };

    /*
     * Parker 权重必须看到完整的角度序列，不能把投影拆成独立磁盘组后
     * 分别加权。流式入口为了控制内存会按组读取，因此明确不接收 Parker；
     * 短扫描改走 RunCuda，由内部选择全量或仅体积 slab 的路径，并只在
     * 完整投影序列上执行一次 Parker 加权。
     */
    if (m_task.fdkParams.useParkerShortScan)
    {
        return FdkPipeline::RunCuda(
            fileParams,
            m_task.projectionImageParams,
            geometry,
            m_task.volumeParams,
            m_task.fdkParams);
    }

    /*
     * 大体积 CUDA FDK 使用流式入口：只将有限数量投影读入内存，
     * 按投影组与体积 slab 重建并累加，避免在进入显存规划前先分配
     * 整批 720 张投影（2813x2340x720 的 float 栈约 18.7 GiB）。
     */
    return FdkPipeline::RunCudaStreaming(
        fileParams,
        m_task.projectionImageParams,
        geometry,
        m_task.volumeParams,
        m_task.fdkParams);
}
#endif

ReconWorker::ImageType::Pointer ReconWorker::runSartCpu()
{
    // SART CPU 路径：读取投影后逐轮迭代，便于进度汇报和取消。
    auto geometry = buildGeometry();

    if (stopRequested())
        return nullptr;

    emit progress("Reading projections...");
    auto projections = FdkPipeline::ReadProjections(
        buildProjectionFileParams(),
        m_task.projectionImageParams);

    if (stopRequested())
        return nullptr;

    emit progress("Building initial volume...");
    auto current = SartPipeline::BuildInitialVolumeCpu(
        projections, geometry, m_task.volumeParams, m_task.initParams);

    if (stopRequested())
        return nullptr;

    const bool useStepwiseTv =
        m_task.tvParams.enabled && m_task.tvParams.applyAfterEachOuterIteration;

    /* 改成逐轮 outer iteration 执行，
     * 这样界面可以持续刷新进度，也能在轮次之间响应停止请求。
     */
    for (unsigned int iter = 0; iter < m_task.sartParams.numberOfIterations; ++iter)
    {
        if (stopRequested())
            return nullptr;

        emit progress(QString("SART iteration %1 / %2")
                          .arg(iter + 1)
                          .arg(m_task.sartParams.numberOfIterations));

        current = SartPipeline::RunSingleOuterSartIterationCpu(
            current, projections, geometry, m_task.sartParams);

        if (stopRequested())
            return nullptr;

        if (useStepwiseTv)
        {
            emit progress(QString("Applying TV after iteration %1...").arg(iter + 1));
            current = SartPipeline::ApplyTvRegularizationCpu(current, m_task.tvParams);
        }
    }

    if (stopRequested())
        return nullptr;

    if (m_task.tvParams.enabled && !m_task.tvParams.applyAfterEachOuterIteration)
    {
        /* 如果用户只希望最后做一次 TV 去噪，
         * 就把 TV 放到主循环之后，避免每轮迭代都额外增加开销。
         */
        emit progress("Applying final TV regularization...");
        current = SartPipeline::ApplyTvRegularizationCpu(current, m_task.tvParams);
    }

    if (stopRequested())
        return nullptr;

    if (!m_task.sartParams.applyFieldOfViewMask)
        return current;

    /* FoV 掩膜单独放在这里做，
     * 这样 worker 可以把“进入 FoV 阶段”明确反馈给 UI。
     */
    emit progress("Applying field-of-view mask...");
    using FovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;
    auto fov = FovType::New();
    fov->SetInput(0, current);
    fov->SetProjectionsStack(projections);
    fov->SetGeometry(geometry);
    fov->SetOutsideValue(m_task.sartParams.fovOutsideValue);
    fov->SetMask(m_task.sartParams.fovMaskMode);
    fov->Update();

    return fov->GetOutput();
}

#ifdef RTK_USE_CUDA
ReconWorker::ImageType::Pointer ReconWorker::runSartCuda()
{
    auto geometry = buildGeometry();

    if (stopRequested())
        return nullptr;

    emit progress("Reading projections...");
    auto projections = FdkPipeline::ReadProjections(
        buildProjectionFileParams(),
        m_task.projectionImageParams);

    if (stopRequested())
        return nullptr;

    FdkPipeline::ValidateCudaReconstructionInputs(
        projections, geometry, m_task.volumeParams, 1);

    emit progress("Preparing CUDA projections...");
    auto cudaProjections = FdkPipeline::ToCudaImage(
        projections,
        m_task.projectionImageParams.shouldStop);

    if (stopRequested())
        return nullptr;

    emit progress("Building initial volume...");
    auto current = SartPipeline::BuildInitialVolumeCuda(
        projections, geometry, m_task.volumeParams, m_task.initParams);

    if (stopRequested())
        return nullptr;

    const bool useStepwiseTv =
        m_task.tvParams.enabled && m_task.tvParams.applyAfterEachOuterIteration;

    /* CUDA 路径与 CPU 路径保持相同的逐轮结构，
     * 区别只是当前估计体始终保留在 GPU 上。
     */
    for (unsigned int iter = 0; iter < m_task.sartParams.numberOfIterations; ++iter)
    {
        if (stopRequested())
            return nullptr;

        emit progress(QString("CUDA SART iteration %1 / %2")
                          .arg(iter + 1)
                          .arg(m_task.sartParams.numberOfIterations));

        current = SartPipeline::RunSingleOuterSartIterationCuda(
            current, cudaProjections, geometry, m_task.sartParams);

        if (stopRequested())
            return nullptr;

        if (useStepwiseTv)
        {
            current = SartPipeline::ApplyTvRegularizationCuda(current, m_task.tvParams);
        }
    }

    if (stopRequested())
        return nullptr;

    if (m_task.tvParams.enabled && !m_task.tvParams.applyAfterEachOuterIteration)
    {
        /* 如果没有启用“每轮 TV”，
         * 就把最终一次 TV 去噪放到循环外面统一执行。
         */
        current = SartPipeline::ApplyTvRegularizationCuda(current, m_task.tvParams);
    }

    if (stopRequested())
        return nullptr;

    auto cpuResult = FdkPipeline::ToCpuImage(
        current,
        m_task.sartParams.shouldStop);

    if (!m_task.sartParams.applyFieldOfViewMask)
        return cpuResult;

    /* 这里的 FoV 仍然走 CPU 版滤波器，
     * 所以先把结果从 GPU 拿回 CPU，再完成最后一步。
     */
    emit progress("Applying field-of-view mask...");
    using FovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;
    auto fov = FovType::New();
    fov->SetInput(0, cpuResult);
    fov->SetProjectionsStack(projections);
    fov->SetGeometry(geometry);
    fov->SetOutsideValue(m_task.sartParams.fovOutsideValue);
    fov->SetMask(m_task.sartParams.fovMaskMode);
    fov->Update();

    return fov->GetOutput();
}
#endif
