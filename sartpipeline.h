#pragma once

#include "fdkpipeline.h"

#include <array>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <rtkSARTConeBeamReconstructionFilter.h>
#include <rtkTotalVariationDenoisingBPDQImageFilter.h>

#ifdef RTK_USE_CUDA
#  include <itkCudaImage.h>
#  include <rtkCudaTotalVariationDenoisingBPDQImageFilter.h>
#endif

/*
 * SartPipeline 是 SART / OS-SART 迭代重建流水线。
 *
 * 它复用 FdkPipeline 的投影读取、几何构建和空体创建逻辑，
 * 在此基础上加入：
 * 1. 初始体选择：全零、CPU FDK、CUDA FDK；
 * 2. SART 或 OS-SART 迭代；
 * 3. 可选 TV 正则化去噪；
 * 4. CPU / CUDA 两套执行入口。
 *
 * 二次开发提示：
 * - 想调迭代收敛行为，优先看 SartParams；
 * - 想调 TV 去噪强度和执行频率，优先看 TvParams；
 * - 想加新的初始化策略，扩展 InitializationMode 和 BuildInitialVolume*。
 */
class SartPipeline
{
public:
    using BasePipeline = FdkPipeline;
    using PixelType = BasePipeline::PixelType;
    static constexpr unsigned int Dimension = BasePipeline::Dimension;

    using ImageType = BasePipeline::ImageType;
    using GeometryType = BasePipeline::GeometryType;
    using PointType = BasePipeline::PointType;
    using SpacingType = BasePipeline::SpacingType;
    using SizeType = BasePipeline::SizeType;
    using DirectionType = BasePipeline::DirectionType;

    using ProjectionFileParams = BasePipeline::ProjectionFileParams;
    using ProjectionImageParams = BasePipeline::ProjectionImageParams;
    using ProjectionViewParam = BasePipeline::ProjectionViewParam;
    using GeometryParams = BasePipeline::GeometryParams;
    using VolumeParams = BasePipeline::VolumeParams;
    using FdkParams = BasePipeline::FdkParams;

#ifdef RTK_USE_CUDA
    using CudaImageType = BasePipeline::CudaImageType;
#endif

    using SartFilterType = rtk::SARTConeBeamReconstructionFilter<ImageType, ImageType>;
    using TvFilterType = rtk::TotalVariationDenoisingBPDQImageFilter<ImageType>;

#ifdef RTK_USE_CUDA
    using CudaSartFilterType = rtk::SARTConeBeamReconstructionFilter<CudaImageType, CudaImageType>;
    using CudaTvFilterType = rtk::CudaTotalVariationDenoisingBPDQImageFilter;
#endif

    enum class InitializationMode
    {
        ZERO,
        FDK_CPU,
        FDK_CUDA
    };

    // RTK SART / OS-SART 更新步参数。
    struct SartParams
    {
        unsigned int numberOfIterations = 5;
        unsigned int numberOfProjectionsPerSubset = 1; // 1=SART, >1=OS-SART
        double lambda = 0.3;
        bool enforcePositivity = false;
        bool disableDisplacedDetectorFilter = false;
        PixelType divisionThreshold = static_cast<PixelType>(0.0);

        // RTK 2.5.0 的 IterativeConeBeamReconstructionFilter 支持的可选调参入口。
        std::optional<double> sigmaZero;
        std::optional<double> alphaPSF;

        // CUDA 路径下选择 back projector：true 为 ray-cast，false 为 voxel-based。
        bool useCudaRayCastBackProjection = true;

        // 迭代结束后是否做 FoV 掩膜，避免圆形视野外的无效值干扰显示。
        bool applyFieldOfViewMask = true;
        double fovOutsideValue = 0.0;
        bool fovMaskMode = false;
        BasePipeline::StopPredicate shouldStop;
    };

    // 可选 TV 正则化去噪参数，可在每轮外层 SART 后执行，也可全部迭代结束后执行一次。
    struct TvParams
    {
        bool enabled = false;
        int numberOfIterations = 1;
        double gamma = 0.02;
        std::array<bool, 3> dimensionsProcessed{ true, true, true };
        bool boundaryConditionPeriodic = false;

        // true : 每一轮 outer SART 后做 TV，约束更强但更慢；
        // false: 全部 SART 后只做一次 TV，速度更快但正则化介入更晚。
        bool applyAfterEachOuterIteration = true;
        BasePipeline::StopPredicate shouldStop;
    };

    // 第一次迭代使用的初始体配置。
    struct InitializationParams
    {
        InitializationMode mode = InitializationMode::ZERO;
        FdkParams fdkParams{};
    };

public:
    static GeometryType::Pointer BuildGeometry(const GeometryParams& params)
    {
        return BasePipeline::BuildGeometry(params);
    }

    static GeometryType::Pointer LoadGeometryFromXml(const std::string& xmlPath)
    {
        return BasePipeline::LoadGeometryFromXml(xmlPath);
    }

    static ImageType::Pointer ReadProjections(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& imageParams)
    {
        return BasePipeline::ReadProjections(fileParams, imageParams);
    }

    static ImageType::Pointer CreateInitialVolume(const VolumeParams& params)
    {
        return BasePipeline::CreateEmptyVolume(params);
    }

    // 构造 CPU 迭代初始体：零值或先跑一次 FDK。
    static ImageType::Pointer BuildInitialVolumeCpu(
        ImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const InitializationParams& initParams);

    // 对当前估计体执行 TV 正则化去噪。
    static ImageType::Pointer ApplyTvRegularizationCpu(
        ImageType::Pointer input,
        const TvParams& tvParams);

    // 只跑一轮外层 SART，方便 ReconWorker 在轮次之间插入进度提示和取消检查。
    static ImageType::Pointer RunSingleOuterSartIterationCpu(
        ImageType::Pointer currentVolume,
        ImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const SartParams& sartParams);

    static ImageType::Pointer ReconstructCpu(
        ImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const InitializationParams& initParams,
        const SartParams& sartParams,
        const TvParams& tvParams);

#ifdef RTK_USE_CUDA
    // 以下是与 CPU helper 对应的 GPU 版本。
    static CudaImageType::Pointer BuildInitialVolumeCuda(
        ImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const InitializationParams& initParams);

    static CudaImageType::Pointer ApplyTvRegularizationCuda(
        CudaImageType::Pointer input,
        const TvParams& tvParams);

    static CudaImageType::Pointer RunSingleOuterSartIterationCuda(
        CudaImageType::Pointer currentVolume,
        CudaImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const SartParams& sartParams);

    static ImageType::Pointer ReconstructCuda(
        ImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const InitializationParams& initParams,
        const SartParams& sartParams,
        const TvParams& tvParams);
#endif

    static ImageType::Pointer RunCpu(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& projectionImageParams,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const InitializationParams& initParams,
        const SartParams& sartParams,
        const TvParams& tvParams);

#ifdef RTK_USE_CUDA
    static ImageType::Pointer RunCuda(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& projectionImageParams,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const InitializationParams& initParams,
        const SartParams& sartParams,
        const TvParams& tvParams);
#endif
};
