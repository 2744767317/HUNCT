#ifndef FDKPIPELINE_H
#define FDKPIPELINE_H

#include <array>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>
#include <algorithm>
#include <cstddef>
#include <stdexcept>

#include <itkImage.h>
#include <itkMatrix.h>

#include <rtkProjectionsReader.h>
#include <rtkConstantImageSource.h>
#include <rtkThreeDCircularProjectionGeometry.h>
#include <rtkThreeDCircularProjectionGeometryXMLFileReader.h>
#include <rtkFDKConeBeamReconstructionFilter.h>
#include <rtkParkerShortScanImageFilter.h>
#include <rtkFieldOfViewImageFilter.h>

namespace hnuct
{
    struct DlTruncationOptions;
} // namespace hnuct

#ifdef RTK_USE_CUDA
#  include <itkCudaImage.h>
#  include <itkCastImageFilter.h>
#  include <itkExtractImageFilter.h>
#  include <rtkCudaConstantVolumeSource.h>
#  include <rtkCudaFDKBackProjectionImageFilter.h>
#  include <rtkCudaFDKConeBeamReconstructionFilter.h>
#  include <rtkCudaFDKWeightProjectionFilter.h>
#  include <rtkCudaFFTRampImageFilter.h>
#  include <rtkCudaParkerShortScanImageFilter.h>
#endif

/*
 * FdkPipeline 是 FDK 解析重建的底层流水线封装。
 *
 * 设计目的：
 * 1. 把 UI 层传入的投影目录、几何参数、体素网格参数转换成 RTK/ITK 需要的对象；
 * 2. 统一 CPU 和 CUDA 两条 FDK 重建路径；
 * 3. 把 Parker 短扫描加权、视野掩膜等 FDK 后处理集中在一个地方维护。
 *
 * 二次开发提示：
 * - 如果要支持新的投影文件格式，优先改 CollectProjectionFiles()/ReadProjections()；
 * - 如果要改扫描几何模型，优先改 GeometryParams/BuildGeometry()；
 * - 如果要加新的 FDK 滤波或后处理，优先扩展 FdkParams 和 ReconstructCpu/ReconstructCuda。
 */
class FdkPipeline
{
public:
    using PixelType = float;
    static constexpr unsigned int Dimension = 3;

    using ImageType = itk::Image<PixelType, Dimension>;
    using GeometryType = rtk::ThreeDCircularProjectionGeometry;
    using DirectionType = ImageType::DirectionType;
    using PointType = ImageType::PointType;
    using SpacingType = ImageType::SpacingType;
    using SizeType = ImageType::SizeType;
    using StopPredicate = std::function<bool()>;

#ifdef RTK_USE_CUDA
    using CudaImageType = itk::CudaImage<PixelType, Dimension>;
#endif

    // 2D 投影文件堆叠为 RTK 3D 投影体时使用的元数据。
    // 注意这里描述的是“投影图像体”的 origin/spacing/direction，不是重建结果体数据。
    struct ProjectionImageParams
    {
        PointType origin{};
        SpacingType spacing{};
        DirectionType direction{};

        // 可选 Beer-Lambert 转换：把原始强度 I 转成线积分 -log((I-IDark)/(I0-IDark))。
        // 如果采集保存的已经是线积分数据，应保持 computeLineIntegral=false。
        bool computeLineIntegral = false;
        std::optional<double> i0;
        double iDark = 0.0;

        // 原始强度重建时，可在 worker 线程中用整批投影的同一空气 ROI 估计一个全局 I0。
        // ROI 为归一化半开区间 {x0, x1, y0, y1}，默认取右侧空气区并避开上下边缘。
        bool estimateGlobalI0 = false;
        std::array<double, 4> airRoiFractions{0.88, 0.98, 0.05, 0.95};
        std::function<void(std::size_t current, std::size_t total)> i0Progress;
        StopPredicate shouldStop;

        ProjectionImageParams()
        {
            origin.Fill(0.0);
            spacing.Fill(1.0);
            direction.SetIdentity();
        }
    };

    // 投影文件来源。可以直接给 fileNames，也可以给 directory + extensions 让流水线扫描目录。
    // 当前 UI 通常使用 directory + extensions，采集保存的文件名为 proj_000001.mha 这种格式。
    struct ProjectionFileParams
    {
        std::vector<std::string> fileNames;
        std::string directory;
        std::vector<std::string> extensions;
        bool recursive = false;
        bool sortLexicographically = true;
    };

    // 单个投影视角的几何参数。每一张投影图像应对应一个 ProjectionViewParam。
    struct ProjectionViewParam
    {
        double sid = 0.0;
        double sdd = 0.0;
        double gantryAngleDeg = 0.0;

        double projOffsetX = 0.0;
        double projOffsetY = 0.0;
        double outOfPlaneAngleDeg = 0.0;
        double inPlaneAngleDeg = 0.0;
        double sourceOffsetX = 0.0;
        double sourceOffsetY = 0.0;
    };

    // 显式扫描几何列表。它和磁盘文件如何存放解耦，但数量必须与投影文件数量一致。
    struct GeometryParams
    {
        std::vector<ProjectionViewParam> views;
    };

    // 重建输出体素网格定义：尺寸、间距、原点和初始填充值。
    // size 为 0 会导致后续重建无意义，因此 ReconWorker 会提前校验。
    struct VolumeParams
    {
        PointType origin{};
        SpacingType spacing{};
        SizeType size{};
        PixelType constantValue = 0.0f;

        VolumeParams()
        {
            origin.Fill(0.0);
            spacing.Fill(1.0);
            size.Fill(0);
        }
    };

    // FDK 主滤波器及可选后处理参数。
    struct FdkParams
    {
        unsigned int projectionSubsetSize = 16;
        double hannCutFrequency = 0.0;
        double truncationCorrection = 0.0;

        bool useParkerShortScan = false;
        double parkerAngularGapThresholdDeg = 20.0;

        bool applyFieldOfViewMask = true;
        double fovOutsideValue = 0.0;
        bool fovMaskMode = false;
        StopPredicate shouldStop;

        // 分块 CUDA FDK 的进度回调（可选），每完成一个 slab 调用一次。
        std::function<void(std::size_t current, std::size_t total)> slabProgress;

        // 可选：深度学习截断投影补全（专利 DL-DCC-FDK 核心）。
        // 非空时，投影读入后、Parker/滤波反投影之前，逐角度执行 ONNX 推理外推/补全，
        // 输出是补全后的同尺寸投影栈；为 nullptr 时行为与旧版本完全一致。
        std::shared_ptr<hnuct::DlTruncationOptions> dlTruncation;
    };

public:
    // 扫描投影文件，按扩展名过滤并提供稳定排序。
    static std::vector<std::string> CollectProjectionFiles(const ProjectionFileParams& params);

    // 在所有投影的同一空气 ROI 上求一个共享平均强度，供整批负对数转换使用。
    static double EstimateGlobalI0(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& imageParams);

    // 读取投影文件并堆叠成 RTK 使用的 3D 投影体。
    static ImageType::Pointer ReadProjections(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& imageParams);

    // 将应用层几何描述转换为 RTK 的圆轨迹几何对象。
    static GeometryType::Pointer BuildGeometry(const GeometryParams& params);

    static GeometryType::Pointer LoadGeometryFromXml(const std::string& xmlPath);

    static ImageType::Pointer CreateEmptyVolume(const VolumeParams& params);

    // CPU FDK 路径：投影、几何和输出体参数已经准备好后，实际执行重建。
    static ImageType::Pointer ReconstructCpu(
        ImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams);

#ifdef RTK_USE_CUDA
    // CUDA 重建前校验：几何数量、投影栈尺寸、GPU 可用显存。
    // projectionBufferCount：重建滤波器需要同时保留几份投影栈显存
    //（未启用 Parker 短扫描时通常为 1，启用时为 2）。
    static void ValidateCudaReconstructionInputs(
        ImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        std::size_t projectionBufferCount = 2);

    static CudaImageType::Pointer CreateEmptyCudaVolume(const VolumeParams& params);

    static CudaImageType::Pointer ToCudaImage(
        ImageType::Pointer image,
        StopPredicate shouldStop = {});

    static ImageType::Pointer ToCpuImage(
        CudaImageType::Pointer image,
        StopPredicate shouldStop = {});

    // CUDA FDK 路径：核心反投影在 GPU 上执行，当前 FoV 掩膜仍回到 CPU 执行。
    // projections 按引用传入，分块路径上传至 GPU 后会释放 CPU 副本以节省内存。
    // projectionFiles: 当非空且走投影分块时，用于按组从磁盘重读以降低 CPU 内存峰值。
    // projImgParams: 投影图像元数据（detector spacing/origin），分块重读时必须传递。
    static ImageType::Pointer ReconstructCuda(
        ImageType::Pointer& projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams,
        const std::vector<std::string>* projectionFiles = nullptr,
        const ProjectionImageParams* projImgParams = nullptr);
#endif

    static ImageType::Pointer RunCpu(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& projectionImageParams,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams);

#ifdef RTK_USE_CUDA
    static ImageType::Pointer RunCuda(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& projectionImageParams,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams);

    // 大投影集 CUDA FDK：只按投影组读盘，避免先将全扫描堆叠成超大 CPU 图像。
    // 当前 RTK 二进制的资源回收兼容路径在组末重置设备 0 主上下文。
    // 本入口须独占该设备；外部不能保留 CUDA 图像或并行运行其它 CUDA 任务。
    static ImageType::Pointer RunCudaStreaming(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& projectionImageParams,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams);

private:
    struct CudaFdkPlan
    {
        // Volume slab strategy (carried forward from CudaSlabPlan).
        bool useSlabs = false;
        std::size_t numSlabs = 1;
        std::size_t slabSizeDim1 = 0;
        std::size_t lastSlabSizeDim1 = 0;

        // Projection group strategy (new).
        bool useProjectionGroups = false;
        std::size_t numProjGroups = 1;
        // 仅表示均衡组的最大/最小大小；实际分界按 total*g/numGroups 计算。
        std::size_t projGroupSize = 0;
        std::size_t lastProjGroupSize = 0;
    };

    // 单次流式尝试；内存分配失败时由 RunCudaStreaming 退栈后缩小 slab 重试。
    static ImageType::Pointer RunCudaStreamingAttempt(
        const ProjectionFileParams& fileParams,
        const ProjectionImageParams& projectionImageParams,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams,
        std::size_t maxSlabSlices);

    static CudaFdkPlan PlanCudaFdk(
        ImageType::Pointer projections,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams,
        std::string* errorMessage = nullptr);

    static GeometryType::Pointer BuildGeometrySubset(
        GeometryType::Pointer fullGeometry,
        std::size_t startIdx,
        std::size_t endIdx);

    static ImageType::Pointer ReconstructCudaFullVolume(
        ImageType::Pointer projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams);

    static ImageType::Pointer ReconstructCudaFullVolume(
        CudaImageType::Pointer cudaProjections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams);

    static ImageType::Pointer ReconstructCudaChunked(
        ImageType::Pointer& projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams,
        const CudaFdkPlan& plan);

    static ImageType::Pointer ReconstructCudaChunkedProj(
        ImageType::Pointer& projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams,
        const CudaFdkPlan& plan,
        const std::vector<std::string>* projectionFiles = nullptr,
        const ProjectionImageParams* projImgParams = nullptr);

    static ImageType::Pointer ReconstructCudaChunkedBoth(
        ImageType::Pointer& projections,
        GeometryType::Pointer geometry,
        const VolumeParams& volumeParams,
        const FdkParams& fdkParams,
        const CudaFdkPlan& plan,
        const std::vector<std::string>* projectionFiles = nullptr,
        const ProjectionImageParams* projImgParams = nullptr);

    static VolumeParams BuildSlabVolumeParams(
        const VolumeParams& fullParams,
        std::size_t startDim1,
        std::size_t thicknessDim1);

    static void PasteSlabIntoFullVolume(
        ImageType::Pointer fullVolume,
        ImageType::Pointer slab,
        std::size_t startDim1);
#endif

private:
    // 在投影栈上执行可选的 DL 截断补全。
    // 未配置（dlTruncation == nullptr）时原样返回，不影响旧行为。
    static ImageType::Pointer ApplyDlTruncationCorrection(
        ImageType::Pointer projections,
        const FdkParams& fdkParams);

    static bool HasAnyExtension(
        const std::filesystem::path& path,
        const std::vector<std::string>& extensions);

    static std::string ToLower(std::string s);
};

#endif // FDKPIPELINE_H
