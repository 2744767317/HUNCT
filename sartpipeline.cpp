#include "sartpipeline.h"

#include <utility>

#include <itkCommand.h>
#include <itkProcessObject.h>

namespace
{

class AbortOnStopCommand final : public itk::Command
{
public:
    using Self = AbortOnStopCommand;
    using Superclass = itk::Command;
    using Pointer = itk::SmartPointer<Self>;

    itkNewMacro(Self);
    itkOverrideGetNameOfClassMacro(AbortOnStopCommand);

    void SetStopPredicate(FdkPipeline::StopPredicate shouldStop)
    {
        m_shouldStop = std::move(shouldStop);
    }

    void Execute(itk::Object* caller, const itk::EventObject& event) override
    {
        Execute(static_cast<const itk::Object*>(caller), event);
    }

    void Execute(const itk::Object* caller, const itk::EventObject& event) override
    {
        const itk::ProgressEvent progressEvent;
        const itk::IterationEvent iterationEvent;
        const itk::AbortCheckEvent abortCheckEvent;
        if (!progressEvent.CheckEvent(&event) &&
            !iterationEvent.CheckEvent(&event) &&
            !abortCheckEvent.CheckEvent(&event))
        {
            return;
        }

        if (!m_shouldStop || !m_shouldStop())
            return;

        auto* process = dynamic_cast<itk::ProcessObject*>(const_cast<itk::Object*>(caller));
        if (process)
            process->AbortGenerateDataOn();
    }

private:
    FdkPipeline::StopPredicate m_shouldStop;
};

void AttachAbortObserver(
    itk::ProcessObject* process,
    const FdkPipeline::StopPredicate& shouldStop)
{
    if (!process || !shouldStop)
        return;

    auto command = AbortOnStopCommand::New();
    command->SetStopPredicate(shouldStop);
    process->AddObserver(itk::ProgressEvent(), command);
    process->AddObserver(itk::IterationEvent(), command);
    process->AddObserver(itk::AbortCheckEvent(), command);
}

void ThrowIfStopRequested(const FdkPipeline::StopPredicate& shouldStop)
{
    if (shouldStop && shouldStop())
        throw std::runtime_error("Reconstruction canceled.");
}

}

SartPipeline::ImageType::Pointer
SartPipeline::BuildInitialVolumeCpu(
    ImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const InitializationParams& initParams)
{
    /*
     * SART 初始体有两种常见选择：
     * 1. ZERO：从全 0 体开始，最稳但迭代收敛较慢；
     * 2. FDK：先用解析重建给一个初值，通常能减少迭代次数。
     */
    switch (initParams.mode)
    {
    case InitializationMode::ZERO:
        return CreateInitialVolume(volumeParams);

    case InitializationMode::FDK_CPU:
        return BasePipeline::ReconstructCpu(
            projections, geometry, volumeParams, initParams.fdkParams);

    case InitializationMode::FDK_CUDA:
#ifdef RTK_USE_CUDA
        return BasePipeline::ReconstructCuda(
            projections, geometry, volumeParams, initParams.fdkParams);
#else
        throw std::runtime_error(
            "InitializationMode::FDK_CUDA requested but RTK_USE_CUDA is OFF.");
#endif

    default:
        throw std::runtime_error("Unknown InitializationMode in BuildInitialVolumeCpu.");
    }
}

SartPipeline::ImageType::Pointer
SartPipeline::ApplyTvRegularizationCpu(
    ImageType::Pointer input,
    const TvParams& tvParams)
{
    if (!input)
        throw std::invalid_argument("ApplyTvRegularizationCpu: input is null.");

    if (!tvParams.enabled)
        return input;

    /*
     * TV 正则是可选步骤。
     * 它能压噪声，但会增加运行时间，也可能带来平滑；因此是否启用交给 UI 参数控制。
     */
    auto tv = TvFilterType::New();
    tv->SetInput(input);
    tv->SetGamma(tvParams.gamma);
    tv->SetNumberOfIterations(tvParams.numberOfIterations);

    bool dims[Dimension];
    for (unsigned int i = 0; i < Dimension; ++i)
        dims[i] = tvParams.dimensionsProcessed[i];

    tv->SetDimensionsProcessed(dims);

    if (tvParams.boundaryConditionPeriodic)
        tv->SetBoundaryConditionToPeriodic();

    AttachAbortObserver(tv.GetPointer(), tvParams.shouldStop);
    ThrowIfStopRequested(tvParams.shouldStop);
    tv->Update();
    ThrowIfStopRequested(tvParams.shouldStop);
    return tv->GetOutput();
}

SartPipeline::ImageType::Pointer
SartPipeline::RunSingleOuterSartIterationCpu(
    ImageType::Pointer currentVolume,
    ImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const SartParams& sartParams)
{
    if (!currentVolume)
        throw std::invalid_argument("RunSingleOuterSartIterationCpu: currentVolume is null.");
    if (!projections)
        throw std::invalid_argument("RunSingleOuterSartIterationCpu: projections is null.");
    if (!geometry)
        throw std::invalid_argument("RunSingleOuterSartIterationCpu: geometry is null.");

    auto sart = SartFilterType::New();
    sart->SetInput(0, currentVolume);
    sart->SetInput(1, projections);
    sart->SetGeometry(geometry);

    /*
     * 这里有意只运行 1 个 outer iteration。
     * ReconWorker 会在外层循环中多次调用它，从而能在每轮之间汇报进度并响应取消。
     */
    sart->SetNumberOfIterations(1);
    sart->SetNumberOfProjectionsPerSubset(sartParams.numberOfProjectionsPerSubset);
    sart->SetLambda(sartParams.lambda);
    sart->SetEnforcePositivity(sartParams.enforcePositivity);
    sart->SetDisableDisplacedDetectorFilter(sartParams.disableDisplacedDetectorFilter);
    sart->SetDivisionThreshold(sartParams.divisionThreshold);

    if (sartParams.sigmaZero.has_value())
        sart->SetSigmaZero(*sartParams.sigmaZero);
    if (sartParams.alphaPSF.has_value())
        sart->SetAlphaPSF(*sartParams.alphaPSF);

    AttachAbortObserver(sart.GetPointer(), sartParams.shouldStop);
    ThrowIfStopRequested(sartParams.shouldStop);
    sart->Update();
    ThrowIfStopRequested(sartParams.shouldStop);
    return sart->GetOutput();
}

SartPipeline::ImageType::Pointer
SartPipeline::ReconstructCpu(
    ImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const InitializationParams& initParams,
    const SartParams& sartParams,
    const TvParams& tvParams)
{
    if (!projections)
        throw std::invalid_argument("ReconstructCpu: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCpu: geometry is null.");
    if (sartParams.numberOfIterations == 0)
        throw std::invalid_argument("ReconstructCpu: numberOfIterations must be > 0.");
    if (sartParams.numberOfProjectionsPerSubset == 0)
        throw std::invalid_argument("ReconstructCpu: numberOfProjectionsPerSubset must be > 0.");

    auto current = BuildInitialVolumeCpu(projections, geometry, volumeParams, initParams);

    if (tvParams.enabled && tvParams.applyAfterEachOuterIteration)
    {
        /*
         * 每轮 SART 后立刻做 TV。
         * 这种逐步结构会慢一些，但给上层留下进度更新和取消检查的机会。
         */
        for (unsigned int iter = 0; iter < sartParams.numberOfIterations; ++iter)
        {
            current = RunSingleOuterSartIterationCpu(current, projections, geometry, sartParams);
            current = ApplyTvRegularizationCpu(current, tvParams);
        }
        return current;
    }

    /*
     * 如果 TV 不穿插在每轮迭代中，就让 RTK 一次性跑完整个迭代栈。
     * 这样调用更短，通常也更接近 RTK 原生执行效率。
     */
    auto sart = SartFilterType::New();
    sart->SetInput(0, current);
    sart->SetInput(1, projections);
    sart->SetGeometry(geometry);

    sart->SetNumberOfIterations(sartParams.numberOfIterations);
    sart->SetNumberOfProjectionsPerSubset(sartParams.numberOfProjectionsPerSubset);
    sart->SetLambda(sartParams.lambda);
    sart->SetEnforcePositivity(sartParams.enforcePositivity);
    sart->SetDisableDisplacedDetectorFilter(sartParams.disableDisplacedDetectorFilter);
    sart->SetDivisionThreshold(sartParams.divisionThreshold);

    if (sartParams.sigmaZero.has_value())
        sart->SetSigmaZero(*sartParams.sigmaZero);
    if (sartParams.alphaPSF.has_value())
        sart->SetAlphaPSF(*sartParams.alphaPSF);

    AttachAbortObserver(sart.GetPointer(), sartParams.shouldStop);
    ThrowIfStopRequested(sartParams.shouldStop);
    sart->Update();
    ThrowIfStopRequested(sartParams.shouldStop);
    current = sart->GetOutput();

    if (tvParams.enabled)
        current = ApplyTvRegularizationCpu(current, tvParams);

    if (!sartParams.applyFieldOfViewMask)
        return current;

    // FoV 掩膜保持在迭代滤波器外部，便于独立开关和调试几何覆盖范围。
    using FovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;
    auto fov = FovType::New();
    fov->SetInput(0, current);
    fov->SetProjectionsStack(projections);
    fov->SetGeometry(geometry);
    fov->SetOutsideValue(sartParams.fovOutsideValue);
    fov->SetMask(sartParams.fovMaskMode);
    AttachAbortObserver(fov.GetPointer(), sartParams.shouldStop);
    ThrowIfStopRequested(sartParams.shouldStop);
    fov->Update();
    ThrowIfStopRequested(sartParams.shouldStop);

    return fov->GetOutput();
}

#ifdef RTK_USE_CUDA

SartPipeline::CudaImageType::Pointer
SartPipeline::BuildInitialVolumeCuda(
    ImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const InitializationParams& initParams)
{
    /*
     * CUDA SART 的初始体可以来自 CPU FDK。
     * 这种情况下先在 CPU 得到初值，再复制到 GPU 继续迭代。
     */
    switch (initParams.mode)
    {
    case InitializationMode::ZERO:
        return BasePipeline::CreateEmptyCudaVolume(volumeParams);

    case InitializationMode::FDK_CPU:
    {
        auto initCpu = BasePipeline::ReconstructCpu(
            projections, geometry, volumeParams, initParams.fdkParams);
        return BasePipeline::ToCudaImage(initCpu, initParams.fdkParams.shouldStop);
    }

    case InitializationMode::FDK_CUDA:
    {
        auto initCpu = BasePipeline::ReconstructCuda(
            projections, geometry, volumeParams, initParams.fdkParams);
        return BasePipeline::ToCudaImage(initCpu, initParams.fdkParams.shouldStop);
    }

    default:
        throw std::runtime_error("Unknown InitializationMode in BuildInitialVolumeCuda.");
    }
}

SartPipeline::CudaImageType::Pointer
SartPipeline::ApplyTvRegularizationCuda(
    CudaImageType::Pointer input,
    const TvParams& tvParams)
{
    if (!input)
        throw std::invalid_argument("ApplyTvRegularizationCuda: input is null.");

    if (!tvParams.enabled)
        return input;

    // CUDA TV 与 CPU 路径参数一致，但中间体保持在 GPU 上，避免反复拷贝。
    auto tv = CudaTvFilterType::New();
    tv->SetInput(input);
    tv->SetGamma(tvParams.gamma);
    tv->SetNumberOfIterations(tvParams.numberOfIterations);

    bool dims[Dimension];
    for (unsigned int i = 0; i < Dimension; ++i)
        dims[i] = tvParams.dimensionsProcessed[i];

    tv->SetDimensionsProcessed(dims);

    if (tvParams.boundaryConditionPeriodic)
        tv->SetBoundaryConditionToPeriodic();

    AttachAbortObserver(tv.GetPointer(), tvParams.shouldStop);
    ThrowIfStopRequested(tvParams.shouldStop);
    tv->Update();
    ThrowIfStopRequested(tvParams.shouldStop);
    return tv->GetOutput();
}

SartPipeline::CudaImageType::Pointer
SartPipeline::RunSingleOuterSartIterationCuda(
    CudaImageType::Pointer currentVolume,
    CudaImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const SartParams& sartParams)
{
    if (!currentVolume)
        throw std::invalid_argument("RunSingleOuterSartIterationCuda: currentVolume is null.");
    if (!projections)
        throw std::invalid_argument("RunSingleOuterSartIterationCuda: projections is null.");
    if (!geometry)
        throw std::invalid_argument("RunSingleOuterSartIterationCuda: geometry is null.");

    auto sart = CudaSartFilterType::New();
    sart->SetInput(0, currentVolume);
    sart->SetInput(1, projections);
    sart->SetGeometry(geometry);

    /*
     * 与 CPU 路径一样，这里也只执行 1 个 outer iteration。
     * CUDA 版额外显式选择前投影/反投影实现，便于在速度和结果之间切换。
     */
    sart->SetNumberOfIterations(1);
    sart->SetNumberOfProjectionsPerSubset(sartParams.numberOfProjectionsPerSubset);
    sart->SetLambda(sartParams.lambda);
    sart->SetEnforcePositivity(sartParams.enforcePositivity);
    sart->SetDisableDisplacedDetectorFilter(sartParams.disableDisplacedDetectorFilter);
    sart->SetDivisionThreshold(sartParams.divisionThreshold);

    if (sartParams.sigmaZero.has_value())
        sart->SetSigmaZero(*sartParams.sigmaZero);
    if (sartParams.alphaPSF.has_value())
        sart->SetAlphaPSF(*sartParams.alphaPSF);

    sart->SetForwardProjectionFilter(CudaSartFilterType::FP_CUDARAYCAST);
    sart->SetBackProjectionFilter(
        sartParams.useCudaRayCastBackProjection
            ? CudaSartFilterType::BP_CUDARAYCAST
            : CudaSartFilterType::BP_CUDAVOXELBASED);

    AttachAbortObserver(sart.GetPointer(), sartParams.shouldStop);
    ThrowIfStopRequested(sartParams.shouldStop);
    sart->Update();
    ThrowIfStopRequested(sartParams.shouldStop);
    return sart->GetOutput();
}

SartPipeline::ImageType::Pointer
SartPipeline::ReconstructCuda(
    ImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const InitializationParams& initParams,
    const SartParams& sartParams,
    const TvParams& tvParams)
{
    if (!projections)
        throw std::invalid_argument("ReconstructCuda: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCuda: geometry is null.");
    if (sartParams.numberOfIterations == 0)
        throw std::invalid_argument("ReconstructCuda: numberOfIterations must be > 0.");
    if (sartParams.numberOfProjectionsPerSubset == 0)
        throw std::invalid_argument("ReconstructCuda: numberOfProjectionsPerSubset must be > 0.");

    auto cudaProjections = BasePipeline::ToCudaImage(projections, sartParams.shouldStop);
    ThrowIfStopRequested(sartParams.shouldStop);
    auto current = BuildInitialVolumeCuda(projections, geometry, volumeParams, initParams);
    ThrowIfStopRequested(sartParams.shouldStop);

    if (tvParams.enabled && tvParams.applyAfterEachOuterIteration)
    {
        // 逐轮结构让 Worker 能在每轮 CUDA SART 之间刷新进度并响应取消。
        for (unsigned int iter = 0; iter < sartParams.numberOfIterations; ++iter)
        {
            current = RunSingleOuterSartIterationCuda(current, cudaProjections, geometry, sartParams);
            current = ApplyTvRegularizationCuda(current, tvParams);
        }
        return BasePipeline::ToCpuImage(current, sartParams.shouldStop);
    }

    // 不需要逐轮 TV 时，让 RTK 的 CUDA 滤波器一次性完成整个迭代栈。
    auto sart = CudaSartFilterType::New();
    sart->SetInput(0, current);
    sart->SetInput(1, cudaProjections);
    sart->SetGeometry(geometry);

    sart->SetNumberOfIterations(sartParams.numberOfIterations);
    sart->SetNumberOfProjectionsPerSubset(sartParams.numberOfProjectionsPerSubset);
    sart->SetLambda(sartParams.lambda);
    sart->SetEnforcePositivity(sartParams.enforcePositivity);
    sart->SetDisableDisplacedDetectorFilter(sartParams.disableDisplacedDetectorFilter);
    sart->SetDivisionThreshold(sartParams.divisionThreshold);

    if (sartParams.sigmaZero.has_value())
        sart->SetSigmaZero(*sartParams.sigmaZero);
    if (sartParams.alphaPSF.has_value())
        sart->SetAlphaPSF(*sartParams.alphaPSF);

    sart->SetForwardProjectionFilter(CudaSartFilterType::FP_CUDARAYCAST);
    sart->SetBackProjectionFilter(
        sartParams.useCudaRayCastBackProjection
            ? CudaSartFilterType::BP_CUDARAYCAST
            : CudaSartFilterType::BP_CUDAVOXELBASED);

    AttachAbortObserver(sart.GetPointer(), sartParams.shouldStop);
    ThrowIfStopRequested(sartParams.shouldStop);
    sart->Update();
    ThrowIfStopRequested(sartParams.shouldStop);
    current = sart->GetOutput();

    if (tvParams.enabled)
        current = ApplyTvRegularizationCuda(current, tvParams);


    if (!sartParams.applyFieldOfViewMask)
        return BasePipeline::ToCpuImage(current, sartParams.shouldStop);

    // FoV 掩膜仍使用 CPU 滤波器，因此最后需要把 CUDA 结果转回 CPU 图像。
    using FovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;
    auto fov = FovType::New();
    fov->SetInput(0, BasePipeline::ToCpuImage(current, sartParams.shouldStop));
    fov->SetProjectionsStack(projections);
    fov->SetGeometry(geometry);
    fov->SetOutsideValue(sartParams.fovOutsideValue);
    fov->SetMask(sartParams.fovMaskMode);
    AttachAbortObserver(fov.GetPointer(), sartParams.shouldStop);
    ThrowIfStopRequested(sartParams.shouldStop);
    fov->Update();
    ThrowIfStopRequested(sartParams.shouldStop);

    return fov->GetOutput();
}

#endif

SartPipeline::ImageType::Pointer
SartPipeline::RunCpu(
    const ProjectionFileParams& fileParams,
    const ProjectionImageParams& projectionImageParams,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const InitializationParams& initParams,
    const SartParams& sartParams,
    const TvParams& tvParams)
{
    auto projections = ReadProjections(fileParams, projectionImageParams);
    return ReconstructCpu(projections, geometry, volumeParams, initParams, sartParams, tvParams);
}

#ifdef RTK_USE_CUDA
SartPipeline::ImageType::Pointer
SartPipeline::RunCuda(
    const ProjectionFileParams& fileParams,
    const ProjectionImageParams& projectionImageParams,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const InitializationParams& initParams,
    const SartParams& sartParams,
    const TvParams& tvParams)
{
    auto projections = ReadProjections(fileParams, projectionImageParams);
    return ReconstructCuda(projections, geometry, volumeParams, initParams, sartParams, tvParams);
}
#endif
