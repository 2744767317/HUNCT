#include "fdkpipeline.h"

#include "cudautils.h"
#include "dltruncationfilter.h"
#include "itkioregistry.h"
#include "nativefilepath.h"
#include "reconlimits.h"
#ifdef RTK_USE_CUDA
#include "cudaimagetransfer.h"
#endif

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <new>
#include <sstream>
#include <stdexcept>
#include <utility>

#include <itkCommand.h>
#include <itkImageFileReader.h>
#include <itkImageRegionConstIterator.h>
#include <itkImageRegionIterator.h>
#include <itkMath.h>
#include <itkProcessObject.h>

#ifdef _WIN32
#  define NOMINMAX
#  include <windows.h>
#endif

namespace
{
bool TryMultiplySize(const std::size_t left, const std::size_t right, std::size_t* result)
{
    if (!result)
        return false;
    if (left != 0 && right > (std::numeric_limits<std::size_t>::max)() / left)
        return false;
    *result = left * right;
    return true;
}

bool TryAddSize(const std::size_t left, const std::size_t right, std::size_t* result)
{
    if (!result)
        return false;
    if (right > (std::numeric_limits<std::size_t>::max)() - left)
        return false;
    *result = left + right;
    return true;
}

void LogCudaStreamingStage(const std::string& message)
{
    // 通过 stderr 输出到 Qt Creator“应用程序输出”，避免在核心管线中
    // 引入 Qt 日志头，保持 RTK/ITK 编译环境独立。
    std::cerr << message << std::endl;
}

#ifdef RTK_USE_CUDA
constexpr double kMaxCudaTruncationCorrection = 0.5;

class CudaMemoryBudgetExceeded final : public std::runtime_error
{
public:
    explicit CudaMemoryBudgetExceeded(const std::string& message)
        : std::runtime_error(message)
    {
    }
};

/*
 * 完整主机输出体的分配失败不能靠缩小 GPU slab 修复：无论 slab 多薄，
 * 当前 RunCudaStreaming 返回 ImageType::Pointer，最终体都必须完整驻留内存。
 * 单独的异常类型让外层只对 CUDA 临时缓冲不足自动重试，避免重复执行同一
 * 个必然失败的 1.69 GiB 主机分配。
 */
class CudaStreamingHostOutputAllocationError final : public std::runtime_error
{
public:
    explicit CudaStreamingHostOutputAllocationError(const std::string& message)
        : std::runtime_error(message)
    {
    }
};

void ValidateCudaFdkParameters(const FdkPipeline::FdkParams& fdkParams)
{
    /*
     * RTK's CUDA ramp padding can mirror outside the padded projection buffer
     * when the truncation correction extent exceeds half the detector width.
     * Reject it before any CUDA kernel runs, so the worker can fall back to CPU.
     */
    if (fdkParams.truncationCorrection > kMaxCudaTruncationCorrection)
    {
        throw std::runtime_error(
            "CUDA FDK truncationCorrection (" +
            std::to_string(fdkParams.truncationCorrection) +
            ") is above 0.5. Use CPU reconstruction or set truncationCorrection <= 0.5 for CUDA.");
    }
}
#endif

std::filesystem::path PathFromUtf8(const std::string& path)
{
    return std::filesystem::u8path(path);
}

std::string PathToUtf8String(const std::filesystem::path& path)
{
    return path.u8string();
}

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

std::string FdkPipeline::ToLower(std::string s)
{
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

bool FdkPipeline::HasAnyExtension(
    const std::filesystem::path& path,
    const std::vector<std::string>& extensions)
{
    if (extensions.empty())
        return true;

    const std::string ext = ToLower(path.extension().string());
    for (const auto& e : extensions)
    {
        if (ext == ToLower(e))
            return true;
    }
    return false;
}

std::vector<std::string> FdkPipeline::CollectProjectionFiles(const ProjectionFileParams& params)
{
    /*
     * 投影文件顺序必须稳定。
     * 重建几何里的第 N 个角度会对应这里的第 N 张投影，排序规则变化会直接导致伪影。
     */
    if (!params.fileNames.empty())
    {
        std::vector<std::string> files = params.fileNames;
        if (params.sortLexicographically)
            std::sort(files.begin(), files.end());
        return files;
    }

    if (params.directory.empty())
        throw std::invalid_argument("ProjectionFileParams: both fileNames and directory are empty.");

    const std::filesystem::path dir = PathFromUtf8(params.directory);
    if (!std::filesystem::exists(dir))
        throw std::runtime_error("Projection directory does not exist: " + params.directory);
    if (!std::filesystem::is_directory(dir))
        throw std::runtime_error("Projection path is not a directory: " + params.directory);

    std::vector<std::string> files;

    if (params.recursive)
    {
        for (const auto& entry : std::filesystem::recursive_directory_iterator(dir))
        {
            if (!entry.is_regular_file())
                continue;
            if (!HasAnyExtension(entry.path(), params.extensions))
                continue;
            files.push_back(PathToUtf8String(entry.path()));
        }
    }
    else
    {
        for (const auto& entry : std::filesystem::directory_iterator(dir))
        {
            if (!entry.is_regular_file())
                continue;
            if (!HasAnyExtension(entry.path(), params.extensions))
                continue;
            files.push_back(PathToUtf8String(entry.path()));
        }
    }

    if (params.sortLexicographically)
        std::sort(files.begin(), files.end());

    if (files.empty())
    {
        std::ostringstream oss;
        oss << "No projection files found in: " << params.directory;
        if (!params.extensions.empty())
        {
            oss << " with extensions: ";
            for (size_t i = 0; i < params.extensions.size(); ++i)
            {
                oss << params.extensions[i];
                if (i + 1 < params.extensions.size())
                    oss << ", ";
            }
        }
        throw std::runtime_error(oss.str());
    }

    return files;
}

double FdkPipeline::EstimateGlobalI0(
    const ProjectionFileParams& fileParams,
    const ProjectionImageParams& imageParams)
{
    using Projection2DType = itk::Image<float, 2>;
    using Reader2DType = itk::ImageFileReader<Projection2DType>;

    const auto& roi = imageParams.airRoiFractions;
    if (!(roi[0] >= 0.0 && roi[0] < roi[1] && roi[1] <= 1.0 &&
          roi[2] >= 0.0 && roi[2] < roi[3] && roi[3] <= 1.0))
    {
        throw std::invalid_argument("Air ROI fractions must satisfy 0 <= min < max <= 1.");
    }

    HnuctEnsureItkImageIORegistered();
    const auto files = CollectProjectionFiles(fileParams);
    long double sum = 0.0L;
    std::uint64_t count = 0;

    for (std::size_t fileIndex = 0; fileIndex < files.size(); ++fileIndex)
    {
        ThrowIfStopRequested(imageParams.shouldStop);

        auto reader = Reader2DType::New();
        reader->SetFileName(NativeFilePath::forItk(files[fileIndex]));
        reader->Update();

        const auto image = reader->GetOutput();
        const auto fullRegion = image->GetLargestPossibleRegion();
        const auto fullIndex = fullRegion.GetIndex();
        const auto fullSize = fullRegion.GetSize();

        Projection2DType::IndexType roiIndex;
        Projection2DType::SizeType roiSize;
        for (unsigned int axis = 0; axis < 2; ++axis)
        {
            const double lowerFraction = roi[axis * 2];
            const double upperFraction = roi[axis * 2 + 1];
            const auto lower = static_cast<Projection2DType::IndexValueType>(
                std::floor(lowerFraction * static_cast<double>(fullSize[axis])));
            const auto upper = static_cast<Projection2DType::IndexValueType>(
                std::ceil(upperFraction * static_cast<double>(fullSize[axis])));
            roiIndex[axis] = fullIndex[axis] + lower;
            roiSize[axis] = static_cast<Projection2DType::SizeValueType>(upper - lower);
        }

        Projection2DType::RegionType roiRegion;
        roiRegion.SetIndex(roiIndex);
        roiRegion.SetSize(roiSize);
        itk::ImageRegionConstIterator<Projection2DType> it(image, roiRegion);
        for (it.GoToBegin(); !it.IsAtEnd(); ++it)
        {
            const double value = static_cast<double>(it.Get());
            if (std::isfinite(value) && value > imageParams.iDark)
            {
                sum += value;
                ++count;
            }
        }

        if (imageParams.i0Progress)
            imageParams.i0Progress(fileIndex + 1, files.size());
    }

    ThrowIfStopRequested(imageParams.shouldStop);
    if (count == 0)
        throw std::runtime_error("Global I0 air ROI contains no valid pixels.");

    const double i0 = static_cast<double>(sum / static_cast<long double>(count));
    if (!std::isfinite(i0) || i0 <= imageParams.iDark)
        throw std::runtime_error("Estimated global I0 is not greater than IDark.");
    return i0;
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ReadProjections(
    const ProjectionFileParams& fileParams,
    const ProjectionImageParams& imageParams)
{
    /*
     * rtk::ProjectionsReader 会把多张二维投影堆成一个三维投影栈。
     * UI 或默认参数给出的 origin/spacing/direction 会在这里写入 ITK 图像元数据，
     * 后续几何计算会按这些物理尺寸解释探测器像素。
     */
    HnuctEnsureItkImageIORegistered();

    using ReaderType = rtk::ProjectionsReader<ImageType>;
    auto reader = ReaderType::New();

    const auto files = CollectProjectionFiles(fileParams);
    std::vector<std::string> itkFileNames;
    itkFileNames.reserve(files.size());
    for (const auto& file : files)
        itkFileNames.push_back(NativeFilePath::forItk(file));
    reader->SetFileNames(itkFileNames);
    reader->SetOrigin(imageParams.origin);
    reader->SetSpacing(imageParams.spacing);
    reader->SetDirection(imageParams.direction);
    reader->SetComputeLineIntegral(imageParams.computeLineIntegral);
    reader->SetIDark(imageParams.iDark);

    if (imageParams.i0.has_value())
        reader->SetI0(*imageParams.i0);

    AttachAbortObserver(reader.GetPointer(), imageParams.shouldStop);
    ThrowIfStopRequested(imageParams.shouldStop);
    reader->Update();
    ThrowIfStopRequested(imageParams.shouldStop);
    // 显式保存 SmartPointer，避免把 GetOutput() 的裸指针带出 reader 作用域。
    // DataObject 的 source 本身是弱引用，因此不需要再调用 DisconnectPipeline()
    // 去替换 reader 内部的输出对象。
    ImageType::Pointer output = reader->GetOutput();
    return output;
}

FdkPipeline::GeometryType::Pointer
FdkPipeline::BuildGeometry(const GeometryParams& params)
{
    if (params.views.empty())
        throw std::invalid_argument("GeometryParams.views is empty.");

    /*
     * 几何按 view 逐条加入 RTK。
     * 这样采集和 UI 层只需要维护普通结构体，不需要直接依赖 RTK 类。
     */
    auto geometry = GeometryType::New();

    for (const auto& view : params.views)
    {
        geometry->AddProjection(
            view.sid,
            view.sdd,
            view.gantryAngleDeg,
            view.projOffsetX,
            view.projOffsetY,
            view.outOfPlaneAngleDeg,
            view.inPlaneAngleDeg,
            view.sourceOffsetX,
            view.sourceOffsetY);
    }

    return geometry;
}

FdkPipeline::GeometryType::Pointer
FdkPipeline::LoadGeometryFromXml(const std::string& xmlPath)
{
    if (xmlPath.empty())
        throw std::invalid_argument("Geometry XML path is empty.");

    auto reader = rtk::ThreeDCircularProjectionGeometryXMLFileReader::New();
    reader->SetFilename(NativeFilePath::forItk(xmlPath).c_str());
    reader->GenerateOutputInformation();
    return reader->GetModifiableGeometry();
}

FdkPipeline::ImageType::Pointer
FdkPipeline::CreateEmptyVolume(const VolumeParams& params)
{
    /*
     * RTK FDK 需要一个输入体作为重建网格模板。
     * 这里的空体不代表真实初值，主要用于定义 size/spacing/origin。
     *
     * 这里故意直接创建 itk::Image，而不是通过 ConstantImageSource::Update()
     * 后再 DisconnectPipeline()。ITK 的 DisconnectPipeline() 会替换 source
     * 内部的输出对象；如果调用方只用裸指针接住 GetOutput()，大体积体数据
     * 在替换输出时可能变成悬空对象，最终表现为首个 slab 尚未开始就访问冲突。
     */
    auto output = ImageType::New();
    ImageType::IndexType index;
    index.Fill(0);
    ImageType::RegionType region;
    region.SetIndex(index);
    region.SetSize(params.size);
    output->SetRegions(region);
    output->SetOrigin(params.origin);
    output->SetSpacing(params.spacing);
    ImageType::DirectionType direction;
    direction.SetIdentity();
    output->SetDirection(direction);
    output->Allocate();
    output->FillBuffer(params.constantValue);
    return output;
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ReconstructCpu(
    ImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams)
{
    if (!projections)
        throw std::invalid_argument("ReconstructCpu: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCpu: geometry is null.");

    // 可选：DL 截断投影补全，在 Parker 加权之前执行。
    projections = ApplyDlTruncationCorrection(projections, fdkParams);

    using ParkerType = rtk::ParkerShortScanImageFilter<ImageType>;
    using FdkType = rtk::FDKConeBeamReconstructionFilter<ImageType, ImageType>;
    using FovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;

    VolumeParams fdkSeedParams = volumeParams;
    auto reconstructionSeed = CreateEmptyVolume(fdkSeedParams);

    ImageType::Pointer fdkInputProjections = projections;

    if (fdkParams.useParkerShortScan)
    {
        /*
         * Parker 加权用于短扫描。
         * 在解析反投影前补偿短扫描冗余，否则角度覆盖不足时容易出现强伪影。
         */
        auto parker = ParkerType::New();
        parker->SetInput(projections);
        parker->SetGeometry(geometry);
        parker->SetAngularGapThreshold(
            fdkParams.parkerAngularGapThresholdDeg * itk::Math::pi / 180.0);
        AttachAbortObserver(parker.GetPointer(), fdkParams.shouldStop);
        ThrowIfStopRequested(fdkParams.shouldStop);
        parker->Update();
        ThrowIfStopRequested(fdkParams.shouldStop);
        fdkInputProjections = parker->GetOutput();
    }

    const unsigned int numProjections =
        static_cast<unsigned int>(geometry->GetMatrices().size());
    const unsigned int subsetSize = std::max(
        1u,
        std::min(fdkParams.projectionSubsetSize, numProjections));

    auto fdk = FdkType::New();
    fdk->SetInput(0, reconstructionSeed);
    fdk->SetInput(1, fdkInputProjections);
    fdk->SetGeometry(geometry);
    fdk->SetProjectionSubsetSize(subsetSize);
    fdk->GetRampFilter()->SetTruncationCorrection(fdkParams.truncationCorrection);
    fdk->GetRampFilter()->SetHannCutFrequency(fdkParams.hannCutFrequency);
    AttachAbortObserver(fdk.GetPointer(), fdkParams.shouldStop);

    if (!fdkParams.applyFieldOfViewMask)
    {
        ThrowIfStopRequested(fdkParams.shouldStop);
        fdk->Update();
        ThrowIfStopRequested(fdkParams.shouldStop);
        ImageType::Pointer output = fdk->GetOutput();
        return output;
    }

    /*
     * FoV 掩膜放在 FDK 之后执行。
     * 这样是否保留视野外体素可以独立开关，也便于调试几何覆盖范围。
     */
    auto fov = FovType::New();
    fov->SetInput(0, fdk->GetOutput());
    fov->SetProjectionsStack(projections);
    fov->SetGeometry(geometry);
    fov->SetOutsideValue(fdkParams.fovOutsideValue);
    fov->SetMask(fdkParams.fovMaskMode);
    AttachAbortObserver(fov.GetPointer(), fdkParams.shouldStop);
    ThrowIfStopRequested(fdkParams.shouldStop);
    fov->Update();
    ThrowIfStopRequested(fdkParams.shouldStop);

    ImageType::Pointer output = fov->GetOutput();
    return output;
}

#ifdef RTK_USE_CUDA

void FdkPipeline::ValidateCudaReconstructionInputs(
    ImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    std::size_t projectionBufferCount)
{
    if (!projections)
        throw std::invalid_argument("ValidateCudaReconstructionInputs: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ValidateCudaReconstructionInputs: geometry is null.");

    const auto projSize = projections->GetLargestPossibleRegion().GetSize();
    for (unsigned int d = 0; d < ImageType::ImageDimension; ++d)
    {
        if (projSize[d] == 0)
        {
            throw std::runtime_error(
                "Projection stack has zero size along dimension " + std::to_string(d) + ".");
        }
    }

    const std::size_t geometryCount = geometry->GetMatrices().size();
    if (geometryCount == 0)
        throw std::invalid_argument("Geometry has no projection matrices.");

    if (static_cast<std::size_t>(projSize[2]) != geometryCount)
    {
        throw std::runtime_error(
            "Projection stack depth (" + std::to_string(projSize[2]) +
            ") does not match geometry view count (" + std::to_string(geometryCount) + ").");
    }

    if (geometryCount < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
    {
        throw std::runtime_error(
            "CUDA reconstruction requires at least " +
            std::to_string(ReconLimits::MinCudaProjections) +
            " projections, but only " + std::to_string(geometryCount) + " found.");
    }

    const std::size_t projectionBytes =
        static_cast<std::size_t>(projSize[0]) * static_cast<std::size_t>(projSize[1]) *
        static_cast<std::size_t>(projSize[2]) * sizeof(ImageType::PixelType);
    const std::size_t volumeBytes =
        static_cast<std::size_t>(volumeParams.size[0]) *
        static_cast<std::size_t>(volumeParams.size[1]) *
        static_cast<std::size_t>(volumeParams.size[2]) * sizeof(ImageType::PixelType);

    const std::size_t requiredGpuBytes =
        projectionBytes * projectionBufferCount + volumeBytes * 2 + 512ULL * 1024ULL * 1024ULL;

    std::string memoryError;
    if (!HnuctCudaHasSufficientMemory(requiredGpuBytes, &memoryError))
    {
        auto toGiB = [](std::size_t bytes) {
            return static_cast<double>(bytes) / (1024.0 * 1024.0 * 1024.0);
        };
        std::ostringstream oss;
        oss << memoryError
            << " (projections " << toGiB(projectionBytes) << " GiB x"
            << projectionBufferCount << ", volume " << toGiB(volumeBytes) << " GiB x2).";
        throw CudaMemoryBudgetExceeded(oss.str());
    }
}

FdkPipeline::GeometryType::Pointer
FdkPipeline::BuildGeometrySubset(
    GeometryType::Pointer fullGeometry,
    std::size_t startIdx,
    std::size_t endIdx)
{
    if (!fullGeometry)
        throw std::invalid_argument("BuildGeometrySubset: fullGeometry is null.");
    if (endIdx <= startIdx)
        throw std::invalid_argument("BuildGeometrySubset: endIdx must be > startIdx.");
    if (endIdx > fullGeometry->GetGantryAngles().size())
        throw std::invalid_argument("BuildGeometrySubset: endIdx exceeds geometry size.");

    const std::size_t geometryCount = fullGeometry->GetMatrices().size();
    if (geometryCount == 0 ||
        fullGeometry->GetGantryAngles().size() != geometryCount ||
        fullGeometry->GetSourceToIsocenterDistances().size() != geometryCount ||
        fullGeometry->GetSourceToDetectorDistances().size() != geometryCount ||
        fullGeometry->GetProjectionOffsetsX().size() != geometryCount ||
        fullGeometry->GetProjectionOffsetsY().size() != geometryCount ||
        fullGeometry->GetOutOfPlaneAngles().size() != geometryCount ||
        fullGeometry->GetInPlaneAngles().size() != geometryCount ||
        fullGeometry->GetSourceOffsetsX().size() != geometryCount ||
        fullGeometry->GetSourceOffsetsY().size() != geometryCount ||
        fullGeometry->GetCollimationUInf().size() != geometryCount ||
        fullGeometry->GetCollimationUSup().size() != geometryCount ||
        fullGeometry->GetCollimationVInf().size() != geometryCount ||
        fullGeometry->GetCollimationVSup().size() != geometryCount)
    {
        throw std::runtime_error(
            "BuildGeometrySubset: geometry vectors have inconsistent sizes.");
    }
    if (endIdx > geometryCount)
        throw std::invalid_argument("BuildGeometrySubset: endIdx exceeds geometry size.");

    auto subGeom = GeometryType::New();
    subGeom->SetRadiusCylindricalDetector(
        fullGeometry->GetRadiusCylindricalDetector());

    for (std::size_t i = startIdx; i < endIdx; ++i)
    {
        subGeom->AddProjectionInRadians(
            fullGeometry->GetSourceToIsocenterDistances()[i],
            fullGeometry->GetSourceToDetectorDistances()[i],
            fullGeometry->GetGantryAngles()[i],
            fullGeometry->GetProjectionOffsetsX()[i],
            fullGeometry->GetProjectionOffsetsY()[i],
            fullGeometry->GetOutOfPlaneAngles()[i],
            fullGeometry->GetInPlaneAngles()[i],
            fullGeometry->GetSourceOffsetsX()[i],
            fullGeometry->GetSourceOffsetsY()[i]);
        subGeom->SetCollimationOfLastProjection(
            fullGeometry->GetCollimationUInf()[i],
            fullGeometry->GetCollimationUSup()[i],
            fullGeometry->GetCollimationVInf()[i],
            fullGeometry->GetCollimationVSup()[i]);
    }

    return subGeom;
}

FdkPipeline::CudaImageType::Pointer
FdkPipeline::CreateEmptyCudaVolume(const VolumeParams& params)
{
    using CudaConstantVolumeSourceType = rtk::CudaConstantVolumeSource;
    auto source = CudaConstantVolumeSourceType::New();

    source->SetOrigin(params.origin);
    source->SetSpacing(params.spacing);
    source->SetSize(params.size);
    source->SetConstant(params.constantValue);
    source->Update();

    CudaImageType::Pointer output = source->GetOutput();
    if (!output)
        throw std::runtime_error("CreateEmptyCudaVolume: RTK returned a null CUDA volume.");
    // 不调用 DisconnectPipeline()。CudaConstantVolumeSource 的输出带有 CUDA
    // data manager；断开时 ITK 会替换 source 内部输出对象，旧版 Debug 运行时
    // 在大体积分配场景下可能留下失效的 metadata/source 引用。
    return output;
}

FdkPipeline::CudaImageType::Pointer
FdkPipeline::ToCudaImage(
    ImageType::Pointer image,
    StopPredicate shouldStop)
{
    ThrowIfStopRequested(shouldStop);
    return hnuct::ToDeviceImage(image);
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ToCpuImage(
    CudaImageType::Pointer image,
    StopPredicate shouldStop)
{
    ThrowIfStopRequested(shouldStop);
    auto output = hnuct::ToHostImage(image);
    ThrowIfStopRequested(shouldStop);
    return output;
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ReconstructCudaFullVolume(
    ImageType::Pointer projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams)
{
    if (!projections)
        throw std::invalid_argument("ReconstructCudaFullVolume: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCudaFullVolume: geometry is null.");

    ValidateCudaFdkParameters(fdkParams);
    ValidateCudaReconstructionInputs(
        projections, geometry, volumeParams,
        fdkParams.useParkerShortScan ? 2 : 1);

    /*
     * 完整路径：先把投影栈上传到 GPU，然后走 GPU 核心重建，
     * 最后回到 CPU 做 FoV 掩膜。FoV 需要原始 CPU 投影栈。
     */
    FdkParams noFovParams = fdkParams;
    noFovParams.applyFieldOfViewMask = false;

    ThrowIfStopRequested(fdkParams.shouldStop);
    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: uploading projection group to device.");
    auto cudaProjections = ToCudaImage(projections, fdkParams.shouldStop);
    ThrowIfStopRequested(fdkParams.shouldStop);
    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: projection upload complete.");

    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: allocating reconstruction slab on device.");
    auto cpuRecon = ReconstructCudaFullVolume(
        cudaProjections, geometry, volumeParams, noFovParams);
    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: slab copied back to host memory.");

    if (!fdkParams.applyFieldOfViewMask)
        return cpuRecon;

    using CpuFovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;
    auto fov = CpuFovType::New();
    fov->SetInput(0, cpuRecon);
    fov->SetProjectionsStack(projections);
    fov->SetGeometry(geometry);
    fov->SetOutsideValue(fdkParams.fovOutsideValue);
    fov->SetMask(fdkParams.fovMaskMode);
    AttachAbortObserver(fov.GetPointer(), fdkParams.shouldStop);
    ThrowIfStopRequested(fdkParams.shouldStop);
    fov->Update();
    ThrowIfStopRequested(fdkParams.shouldStop);

    ImageType::Pointer output = fov->GetOutput();
    return output;
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ReconstructCudaFullVolume(
    CudaImageType::Pointer cudaProjections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams)
{
    if (!cudaProjections)
        throw std::invalid_argument("ReconstructCudaFullVolume: cudaProjections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCudaFullVolume: geometry is null.");

    ValidateCudaFdkParameters(fdkParams);

    const auto projSize = cudaProjections->GetLargestPossibleRegion().GetSize();
    for (unsigned int axis = 0; axis < CudaImageType::ImageDimension; ++axis)
    {
        if (projSize[axis] == 0)
            throw std::invalid_argument("CUDA projection stack has a zero-sized dimension.");
        if (volumeParams.size[axis] == 0)
            throw std::invalid_argument("CUDA reconstruction volume has a zero-sized dimension.");
    }
    const std::size_t geometryCount = geometry->GetMatrices().size();
    if (geometryCount == 0)
        throw std::invalid_argument("Geometry has no projection matrices.");
    if (static_cast<std::size_t>(projSize[2]) != geometryCount)
    {
        throw std::runtime_error(
            "Projection stack depth (" + std::to_string(projSize[2]) +
            ") does not match geometry view count (" + std::to_string(geometryCount) + ").");
    }
    if (geometryCount < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
    {
        throw std::runtime_error(
            "CUDA reconstruction requires at least " +
            std::to_string(ReconLimits::MinCudaProjections) +
            " projections, but only " + std::to_string(geometryCount) + " found.");
    }

    std::size_t projectionPlaneElements = 0;
    std::size_t projectionElements = 0;
    std::size_t projectionBytes = 0;
    std::size_t volumeElements = 0;
    std::size_t volumeBytes = 0;
    if (!TryMultiplySize(
            static_cast<std::size_t>(projSize[0]),
            static_cast<std::size_t>(projSize[1]),
            &projectionPlaneElements) ||
        !TryMultiplySize(projectionPlaneElements, geometryCount, &projectionElements) ||
        !TryMultiplySize(projectionElements, sizeof(PixelType), &projectionBytes) ||
        !TryMultiplySize(
            static_cast<std::size_t>(volumeParams.size[0]),
            static_cast<std::size_t>(volumeParams.size[1]),
            &volumeElements) ||
        !TryMultiplySize(
            volumeElements, static_cast<std::size_t>(volumeParams.size[2]), &volumeElements) ||
        !TryMultiplySize(volumeElements, sizeof(PixelType), &volumeBytes))
    {
        throw std::overflow_error("CUDA FDK image dimensions overflow size_t.");
    }
    std::size_t requiredBytes = 0;
    const std::size_t projectionBufferCount = fdkParams.useParkerShortScan ? 2 : 1;
    std::size_t projectionBuffersBytes = 0;
    std::size_t volumeBuffersBytes = 0;
    constexpr std::size_t reserveBytes = 512ULL * 1024ULL * 1024ULL;
    if (!TryMultiplySize(projectionBytes, projectionBufferCount, &projectionBuffersBytes) ||
        !TryMultiplySize(volumeBytes, 2, &volumeBuffersBytes) ||
        !TryAddSize(projectionBuffersBytes, volumeBuffersBytes, &requiredBytes) ||
        !TryAddSize(requiredBytes, reserveBytes, &requiredBytes))
    {
        throw std::overflow_error("CUDA FDK memory estimate overflowed size_t.");
    }
    std::string memoryError;
    if (!HnuctCudaHasSufficientMemory(requiredBytes, &memoryError))
        throw CudaMemoryBudgetExceeded(memoryError);

    using CudaParkerType = rtk::CudaParkerShortScanImageFilter;
    using CudaFdkType = rtk::CudaFDKConeBeamReconstructionFilter;

    ThrowIfStopRequested(fdkParams.shouldStop);
    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: allocating CUDA volume seed.");
    auto cudaSeedParams = volumeParams;
    auto cudaVolumeSeed = CreateEmptyCudaVolume(cudaSeedParams);
    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: CUDA volume seed allocated.");

    CudaImageType::Pointer cudaFdkInputProjections = cudaProjections;

    if (fdkParams.useParkerShortScan)
    {
        auto parker = CudaParkerType::New();
        parker->SetInput(cudaProjections);
        parker->SetGeometry(geometry);
        parker->SetAngularGapThreshold(
            fdkParams.parkerAngularGapThresholdDeg * itk::Math::pi / 180.0);
        AttachAbortObserver(parker.GetPointer(), fdkParams.shouldStop);
        ThrowIfStopRequested(fdkParams.shouldStop);
        parker->Update();
        ThrowIfStopRequested(fdkParams.shouldStop);
        cudaFdkInputProjections = parker->GetOutput();
    }

    const unsigned int numProjections =
        static_cast<unsigned int>(geometry->GetMatrices().size());
    const unsigned int subsetSize = std::max(
        1u,
        std::min(fdkParams.projectionSubsetSize, numProjections));

    auto fdk = CudaFdkType::New();
    fdk->SetInput(0, cudaVolumeSeed);
    fdk->SetInput(1, cudaFdkInputProjections);
    fdk->SetGeometry(geometry);
    fdk->SetProjectionSubsetSize(subsetSize);
    fdk->GetRampFilter()->SetTruncationCorrection(fdkParams.truncationCorrection);
    fdk->GetRampFilter()->SetHannCutFrequency(fdkParams.hannCutFrequency);
    AttachAbortObserver(fdk.GetPointer(), fdkParams.shouldStop);
    ThrowIfStopRequested(fdkParams.shouldStop);
    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: running RTK backprojection/filter.");
    fdk->Update();
    ThrowIfStopRequested(fdkParams.shouldStop);
    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: RTK backprojection/filter complete.");

    LogCudaStreamingStage("[FdkPipeline] CUDA FDK stage: converting slab result to host float image.");
    auto hostResult = ToCpuImage(fdk->GetOutput(), fdkParams.shouldStop);
    return hostResult;
}

FdkPipeline::CudaFdkPlan
FdkPipeline::PlanCudaFdk(
    ImageType::Pointer projections,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams,
    std::string* errorMessage)
{
    CudaFdkPlan plan;

    if (!projections)
    {
        if (errorMessage)
            *errorMessage = "PlanCudaFdk: projections is null.";
        return plan;
    }

    const auto projSize = projections->GetLargestPossibleRegion().GetSize();
    for (unsigned int axis = 0; axis < ImageType::ImageDimension; ++axis)
    {
        if (projSize[axis] == 0)
        {
            if (errorMessage)
                *errorMessage =
                    "PlanCudaFdk: projection dimension " + std::to_string(axis) +
                    " is zero.";
            return plan;
        }
        if (volumeParams.size[axis] == 0)
        {
            if (errorMessage)
                *errorMessage =
                    "PlanCudaFdk: volume dimension " + std::to_string(axis) +
                    " is zero.";
            return plan;
        }
    }

    const std::size_t totalProjections = static_cast<std::size_t>(projSize[2]);
    if (totalProjections < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
    {
        if (errorMessage)
            *errorMessage =
                "PlanCudaFdk: at least " +
                std::to_string(ReconLimits::MinCudaProjections) +
                " projections are required, but only " +
                std::to_string(totalProjections) + " were provided.";
        return plan;
    }

    std::size_t projectionPlaneElements = 0;
    std::size_t projectionElements = 0;
    std::size_t projectionBytes = 0;
    std::size_t volumeElements = 0;
    std::size_t volumeBytes = 0;
    std::size_t projSingleSliceBytes = 0;
    if (!TryMultiplySize(
            static_cast<std::size_t>(projSize[0]),
            static_cast<std::size_t>(projSize[1]),
            &projectionPlaneElements) ||
        !TryMultiplySize(projectionPlaneElements, totalProjections, &projectionElements) ||
        !TryMultiplySize(projectionElements, sizeof(ImageType::PixelType), &projectionBytes) ||
        !TryMultiplySize(
            projectionPlaneElements, sizeof(ImageType::PixelType), &projSingleSliceBytes) ||
        !TryMultiplySize(
            static_cast<std::size_t>(volumeParams.size[0]),
            static_cast<std::size_t>(volumeParams.size[1]),
            &volumeElements) ||
        !TryMultiplySize(
            volumeElements, static_cast<std::size_t>(volumeParams.size[2]), &volumeElements) ||
        !TryMultiplySize(volumeElements, sizeof(ImageType::PixelType), &volumeBytes))
    {
        if (errorMessage)
            *errorMessage = "PlanCudaFdk: image dimensions overflow size_t.";
        return plan;
    }

    const std::size_t freeBytes = HnuctCudaFreeMemoryBytes();
    if (freeBytes == 0)
    {
        if (errorMessage)
            *errorMessage = "Failed to query GPU free memory for planning.";
        return plan;
    }

    auto toGiB = [](std::size_t bytes) {
        return static_cast<double>(bytes) / (1024.0 * 1024.0 * 1024.0);
    };

    /*
     * 给定单组显存容量，寻找一个既不超过容量、又保证每组至少 16 张
     * 投影的均衡分组。只保存最大/最小组大小，实际边界在执行循环中按
     * N*g/G 重新计算，避免把余数全部压到最后一组。
     */
    const auto configureProjectionGroups =
        [&](const std::size_t capacity, CudaFdkPlan* target) -> bool {
        if (!target || capacity < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
            return false;

        const std::size_t boundedCapacity = std::min(capacity, totalProjections);
        const std::size_t minGroups =
            (totalProjections - 1) / boundedCapacity + 1;
        const std::size_t maxGroups =
            totalProjections / static_cast<std::size_t>(ReconLimits::MinCudaProjections);
        if (minGroups == 0 || minGroups > maxGroups)
            return false;

        const std::size_t maxBalancedGroup =
            (totalProjections - 1) / minGroups + 1;
        const std::size_t minBalancedGroup = totalProjections / minGroups;
        if (maxBalancedGroup > boundedCapacity ||
            minBalancedGroup < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
            return false;

        target->useProjectionGroups = true;
        target->numProjGroups = minGroups;
        target->projGroupSize = maxBalancedGroup;
        target->lastProjGroupSize = minBalancedGroup;
        return true;
    };

    // --- Step 1: try full path (no chunking of any kind) at 85% ---
    // Full path uses the composite CudaFDKConeBeamReconstructionFilter.
    // Parker (if enabled) creates a second copy of the projection stack on GPU.
    const std::size_t fullProjBufCount = fdkParams.useParkerShortScan ? 2 : 1;
    const std::size_t fullRequired =
        projectionBytes * fullProjBufCount + volumeBytes * 2 + 512ULL * 1024ULL * 1024ULL;

    if (fullRequired <= static_cast<std::size_t>(freeBytes * 0.85))
        return plan; // useSlabs=false, useProjectionGroups=false — full path

    const std::size_t fullFree = freeBytes; // keep for error messages

    // --- Step 2: try projection-only chunking ---
    // Projection groups are safe only for a full 360-degree scan. Parker
    // weighting depends on the complete angular sequence; applying Parker to
    // each disk group separately would change the group boundary weights.
    // The low-memory streaming entry rejects Parker for the same reason.
    const std::size_t projGroupBufCount = 1; // One CUDA projection buffer per disk group.

    // Max projection bytes one group may occupy on GPU. Keep this disabled
    // when Parker is requested; volume-only slabs below still use the single
    // full projection stack and apply Parker once per slab.
    const std::size_t projGroupUsable = static_cast<std::size_t>(freeBytes * 0.90);
    const std::size_t maxGroupProjBytes = fdkParams.useParkerShortScan
        ? 0
        : ((projGroupUsable > volumeBytes * 2)
               ? (projGroupUsable - volumeBytes * 2) / projGroupBufCount
               : 0);

    if (!fdkParams.useParkerShortScan &&
        projSingleSliceBytes > 0 &&
        maxGroupProjBytes / projSingleSliceBytes >=
            static_cast<std::size_t>(ReconLimits::MinCudaProjections))
    {
        // How many projections fit per group?
        std::size_t maxPerGroup = maxGroupProjBytes / projSingleSliceBytes;
        if (configureProjectionGroups(maxPerGroup, &plan))
            return plan;
    }

    // --- Step 3: projection groups alone won't work, try volume slabs ---
    const std::size_t chunkUsable = static_cast<std::size_t>(freeBytes * 0.90);
    const std::size_t slabFixedOverhead = projectionBytes * fullProjBufCount;

    if (chunkUsable > slabFixedOverhead)
    {
        const std::size_t maxSlabBytes = (chunkUsable - slabFixedOverhead) / 2;
        const std::size_t slabPlaneBytes =
            static_cast<std::size_t>(volumeParams.size[0]) *
            static_cast<std::size_t>(volumeParams.size[2]) * sizeof(ImageType::PixelType);

        if (slabPlaneBytes > 0)
        {
            std::size_t maxSlabThickness = maxSlabBytes / slabPlaneBytes;
            if (maxSlabThickness > 0)
            {
                const std::size_t dim1Size = static_cast<std::size_t>(volumeParams.size[1]);
                std::size_t numSlabs =
                    (dim1Size + maxSlabThickness - 1) / maxSlabThickness;
                if (numSlabs < 1) numSlabs = 1;

                std::size_t slabSz = (dim1Size + numSlabs - 1) / numSlabs;
                if (slabSz < 1) slabSz = 1;

                std::size_t lastSz = dim1Size - slabSz * (numSlabs - 1);
                if (lastSz == 0)
                {
                    --numSlabs;
                    lastSz = dim1Size - slabSz * (numSlabs - 1);
                }

                const std::size_t maxChunkVolBytes = slabSz * slabPlaneBytes;
                const std::size_t chunkRequired =
                    slabFixedOverhead + 2 * maxChunkVolBytes;
                if (HnuctCudaHasSufficientMemory(chunkRequired, errorMessage))
                {
                    plan.useSlabs = true;
                    plan.numSlabs = numSlabs;
                    plan.slabSizeDim1 = slabSz;
                    plan.lastSlabSizeDim1 = lastSz;
                    return plan;
                }
            }
        }
    }

    // --- Step 4: try combined (projection groups + volume slabs) ---
    // Same restriction as projection-only chunking: Parker cannot be split
    // into independent disk groups without changing its endpoint weights.
    if (!fdkParams.useParkerShortScan)
    {
        const std::size_t slabPlaneBytes =
            static_cast<std::size_t>(volumeParams.size[0]) *
            static_cast<std::size_t>(volumeParams.size[2]) * sizeof(ImageType::PixelType);

        /*
         * 组合分块每次只保留当前 slab，而不是完整 volume。之前这里先扣掉
         * volumeBytes*2，导致大体积即使“投影组 + 一层 slab”实际能放下，
         * 规划器也会错误地判定无可用方案。先为一层 slab 留出双缓冲，
         * 剩余预算再决定投影组容量和最终 slab 厚度。
         */
        std::size_t minimumSlabDoubleBytes = 0;
        std::size_t maxGroupBytes = 0;
        if (slabPlaneBytes > 0 &&
            TryMultiplySize(slabPlaneBytes, 2, &minimumSlabDoubleBytes) &&
            projGroupUsable > minimumSlabDoubleBytes)
        {
            maxGroupBytes = projGroupUsable - minimumSlabDoubleBytes;
            if (projGroupBufCount > 1)
                maxGroupBytes /= projGroupBufCount;
        }

        if (maxGroupBytes > 0 && projSingleSliceBytes > 0 &&
            maxGroupBytes / projSingleSliceBytes >=
                static_cast<std::size_t>(ReconLimits::MinCudaProjections))
        {
            std::size_t maxPerGroup = maxGroupBytes / projSingleSliceBytes;
            CudaFdkPlan combinedPlan;
            if (configureProjectionGroups(maxPerGroup, &combinedPlan))
            {
                const std::size_t groupCapacity = combinedPlan.projGroupSize;
                std::size_t groupSlabOverhead = 0;
                if (!TryMultiplySize(
                        groupCapacity, projSingleSliceBytes, &groupSlabOverhead) ||
                    !TryMultiplySize(groupSlabOverhead, projGroupBufCount, &groupSlabOverhead))
                    groupSlabOverhead = 0;

                if (groupSlabOverhead > 0 && chunkUsable > groupSlabOverhead)
                {
                    const std::size_t maxSlabBytes =
                        (chunkUsable - groupSlabOverhead) / 2;
                    const std::size_t dim1Size =
                        static_cast<std::size_t>(volumeParams.size[1]);
                    std::size_t maxSlabThickness = maxSlabBytes / slabPlaneBytes;

                    if (maxSlabThickness > 0 && maxSlabThickness < dim1Size)
                    {
                        std::size_t numSlabs =
                            (dim1Size + maxSlabThickness - 1) / maxSlabThickness;
                        if (numSlabs < 1) numSlabs = 1;

                        std::size_t slabSz = (dim1Size + numSlabs - 1) / numSlabs;
                        if (slabSz < 1) slabSz = 1;

                        std::size_t lastSz = dim1Size - slabSz * (numSlabs - 1);
                        if (lastSz == 0)
                        {
                            --numSlabs;
                            lastSz = dim1Size - slabSz * (numSlabs - 1);
                        }

                        combinedPlan.useSlabs = true;
                        combinedPlan.numSlabs = numSlabs;
                        combinedPlan.slabSizeDim1 = slabSz;
                        combinedPlan.lastSlabSizeDim1 = lastSz;
                        return combinedPlan;
                    }
                }
            }
        }
    }

    // --- Step 5: nothing works, report why ---
    if (errorMessage)
    {
        std::ostringstream oss;
        if (chunkUsable <= slabFixedOverhead)
        {
            oss << "Projection stack alone exceeds available GPU memory. "
                << "Free " << toGiB(freeBytes) << " GiB, "
                << "projection stack needs " << toGiB(projectionBytes) << " GiB"
                << (fdkParams.useParkerShortScan ? " (Parker x2)" : "")
                << ".";
        }
        else
        {
            oss << "Cannot fit reconstruction in GPU memory. "
                << "Free " << toGiB(freeBytes) << " GiB, "
                << "projections " << toGiB(projectionBytes) << " GiB, "
                << "volume " << toGiB(volumeBytes) << " GiB.";
        }
        *errorMessage = oss.str();
    }
    return plan;
}

FdkPipeline::VolumeParams
FdkPipeline::BuildSlabVolumeParams(
    const VolumeParams& fullParams,
    std::size_t startDim1,
    std::size_t thicknessDim1)
{
    VolumeParams slab = fullParams;
    slab.size[1] = static_cast<SizeType::SizeValueType>(thicknessDim1);

    // slab 沿 dim1 方向平移，物理原点直接由 spacing 计算，无需分配完整 CPU 体。
    slab.origin[1] += static_cast<PointType::ValueType>(startDim1) * fullParams.spacing[1];

    return slab;
}

void
FdkPipeline::PasteSlabIntoFullVolume(
    ImageType::Pointer fullVolume,
    ImageType::Pointer slab,
    std::size_t startDim1)
{
    if (!fullVolume || !slab)
        return;

    const ImageType::RegionType slabRegion = slab->GetLargestPossibleRegion();

    ImageType::IndexType targetIndex = slabRegion.GetIndex();
    targetIndex[1] = static_cast<ImageType::IndexValueType>(startDim1);

    ImageType::RegionType targetRegion = slabRegion;
    targetRegion.SetIndex(targetIndex);

    itk::ImageRegionConstIterator<ImageType> srcIt(slab, slabRegion);
    itk::ImageRegionIterator<ImageType> dstIt(fullVolume, targetRegion);

    for (; !srcIt.IsAtEnd(); ++srcIt, ++dstIt)
        dstIt.Set(srcIt.Get());
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ReconstructCudaChunked(
    ImageType::Pointer& projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams,
    const CudaFdkPlan& plan)
{
    if (!projections)
        throw std::invalid_argument("ReconstructCudaChunked: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCudaChunked: geometry is null.");
    if (!plan.useSlabs)
        throw std::invalid_argument("ReconstructCudaChunked: plan does not use slabs.");

    ValidateCudaFdkParameters(fdkParams);

    /*
     * 分块路径下，先把 FoV 掩膜一次性算好，然后把投影栈上传到 GPU 并释放 CPU 副本。
     * 这样重建过程中系统内存里不再保留完整的 CPU 投影栈，能显著降低大投影数据下的峰值内存。
     */
    ImageType::Pointer fovMask;
    if (fdkParams.applyFieldOfViewMask)
    {
        try
        {
            using FovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;
            auto maskSeed = CreateEmptyVolume(volumeParams);
            auto fov = FovType::New();
            fov->SetInput(0, maskSeed);
            fov->SetProjectionsStack(projections);
            fov->SetGeometry(geometry);
            fov->SetOutsideValue(0.0f);
            fov->SetInsideValue(1.0f);
            fov->SetMask(true);
            AttachAbortObserver(fov.GetPointer(), fdkParams.shouldStop);
            ThrowIfStopRequested(fdkParams.shouldStop);
            fov->Update();
            ThrowIfStopRequested(fdkParams.shouldStop);
            fovMask = fov->GetOutput();
        }
        catch (const std::exception& e)
        {
            throw std::runtime_error(
                std::string("Failed to precompute FoV mask in chunked CUDA path: ") + e.what());
        }
    }

    try
    {
        ThrowIfStopRequested(fdkParams.shouldStop);
        auto cudaProjections = ToCudaImage(projections, fdkParams.shouldStop);
        projections = nullptr; // CPU 投影栈已上传到 GPU，释放其 CPU 内存
        ThrowIfStopRequested(fdkParams.shouldStop);

        auto fullOutput = CreateEmptyVolume(volumeParams);

        FdkParams slabParams = fdkParams;
        slabParams.applyFieldOfViewMask = false;

        std::size_t startDim1 = 0;
        for (std::size_t i = 0; i < plan.numSlabs; ++i)
        {
            ThrowIfStopRequested(fdkParams.shouldStop);

            const std::size_t thickness =
                (i == plan.numSlabs - 1) ? plan.lastSlabSizeDim1 : plan.slabSizeDim1;

            auto slabVolumeParams =
                BuildSlabVolumeParams(volumeParams, startDim1, thickness);

            ImageType::Pointer slabResult;
            try
            {
                slabResult = ReconstructCudaFullVolume(
                    cudaProjections, geometry, slabVolumeParams, slabParams);
            }
            catch (const std::exception& e)
            {
                throw std::runtime_error(
                    std::string("Slab ") + std::to_string(i + 1) + "/" +
                    std::to_string(plan.numSlabs) + " CUDA reconstruction failed: " + e.what());
            }

            if (!slabResult)
                throw std::runtime_error(
                    "ReconstructCudaChunked: slab reconstruction returned null.");

            PasteSlabIntoFullVolume(fullOutput, slabResult, startDim1);

            if (fdkParams.slabProgress)
                fdkParams.slabProgress(i + 1, plan.numSlabs);

            startDim1 += thickness;
        }

        if (!fdkParams.applyFieldOfViewMask)
            return fullOutput;

        // 如果用户只需要 FoV 掩膜本身，直接返回预计算的掩膜。
        if (fdkParams.fovMaskMode)
            return fovMask;

        // 否则把掩膜应用到重建结果上：掩膜内保留原值，掩膜外置为 fovOutsideValue。
        const PixelType outsideValue = static_cast<PixelType>(fdkParams.fovOutsideValue);
        itk::ImageRegionConstIterator<ImageType> maskIt(
            fovMask, fovMask->GetLargestPossibleRegion());
        itk::ImageRegionIterator<ImageType> volIt(
            fullOutput, fullOutput->GetLargestPossibleRegion());
        for (; !volIt.IsAtEnd(); ++volIt, ++maskIt)
        {
            if (maskIt.Get() == PixelType{0})
                volIt.Set(outsideValue);
        }

        return fullOutput;
    }
    catch (const std::exception& e)
    {
        throw;
    }
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ReconstructCudaChunkedProj(
    ImageType::Pointer& projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams,
    const CudaFdkPlan& plan,
    const std::vector<std::string>* projectionFiles,
    const ProjectionImageParams* projImgParams)
{
    if (!projections)
        throw std::invalid_argument("ReconstructCudaChunkedProj: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCudaChunkedProj: geometry is null.");
    if (!plan.useProjectionGroups)
        throw std::invalid_argument("ReconstructCudaChunkedProj: plan does not use projection groups.");
    if (projectionFiles == nullptr || projectionFiles->empty())
        throw std::invalid_argument("ReconstructCudaChunkedProj: projectionFiles required.");
    if (projectionFiles->size() != geometry->GetMatrices().size())
        throw std::invalid_argument(
            "ReconstructCudaChunkedProj: projection file count does not match geometry.");
    if (fdkParams.useParkerShortScan)
        throw std::runtime_error(
            "ReconstructCudaChunkedProj: Parker short-scan weighting cannot be combined "
            "with projection groups; use volume slabs or the full path.");

    ValidateCudaFdkParameters(fdkParams);

    // No Parker weighting here: the plan gate above keeps projection groups
    // limited to full-rotation scans whose angular weights are group-safe.
    ImageType::Pointer cpuSource = projections;

    // Pre-compute FoV mask from the full stack (needs geometry, not pixel values).
    ImageType::Pointer fovMask;
    if (fdkParams.applyFieldOfViewMask)
    {
        using FovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;
        auto maskSeed = CreateEmptyVolume(volumeParams);
        auto fov = FovType::New();
        fov->SetInput(0, maskSeed);
        fov->SetProjectionsStack(cpuSource);
        fov->SetGeometry(geometry);
        fov->SetOutsideValue(0.0f);
        fov->SetInsideValue(1.0f);
        fov->SetMask(true);
        AttachAbortObserver(fov.GetPointer(), fdkParams.shouldStop);
        ThrowIfStopRequested(fdkParams.shouldStop);
        fov->Update();
        ThrowIfStopRequested(fdkParams.shouldStop);
        fovMask = fov->GetOutput();
    }

    // Release the full CPU stack — each group re-reads its own files.
    cpuSource = nullptr;
    projections = nullptr;

    // Turn off per-group FoV; we apply it once at the end.
    FdkParams noFovParams = fdkParams;
    noFovParams.applyFieldOfViewMask = false;
    // Keep each group within the small FFT workspace budget. This does not
    // change the reconstruction formula; it only reduces CUDA batch size.
    noFovParams.projectionSubsetSize = 1;

    ImageType::Pointer accumulator;
    const auto fullAngularGaps = geometry->GetAngularGaps(geometry->GetSourceAngles());

    for (std::size_t g = 0; g < plan.numProjGroups; ++g)
    {
        ThrowIfStopRequested(fdkParams.shouldStop);

        const std::size_t groupStart = geometry->GetMatrices().size() * g / plan.numProjGroups;
        const std::size_t groupEnd =
            geometry->GetMatrices().size() * (g + 1) / plan.numProjGroups;
        const std::size_t groupSize = groupEnd - groupStart;
        if (groupSize < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
            throw std::runtime_error("ReconstructCudaChunkedProj: projection group is too small.");

        // Re-read this group's projection files from disk.
        std::vector<std::string> groupFileNames(
            projectionFiles->begin() + static_cast<std::ptrdiff_t>(groupStart),
            projectionFiles->begin() + static_cast<std::ptrdiff_t>(groupStart + groupSize));
        ProjectionFileParams groupFileParams;
        groupFileParams.fileNames = std::move(groupFileNames);
        groupFileParams.sortLexicographically = false;
        ProjectionImageParams imgParams;
        if (projImgParams) imgParams = *projImgParams;
        auto cpuGroupProj = ReadProjections(groupFileParams, imgParams);
        ThrowIfStopRequested(fdkParams.shouldStop);

        // 分组从磁盘重读时同样需要执行可选的 DL 截断补全，保证与全栈路径一致。
        cpuGroupProj = ApplyDlTruncationCorrection(cpuGroupProj, fdkParams);

        // Build sub-geometry for this group.
        auto subGeom = BuildGeometrySubset(geometry, groupStart, groupStart + groupSize);

        // RTK computes angular weights from the supplied geometry. A group
        // would otherwise treat its first/last view as scan endpoints and
        // over-weight them. Restore the full-scan gap for every local view.
        const auto groupAngularGaps =
            subGeom->GetAngularGaps(subGeom->GetSourceAngles());
        if (fullAngularGaps.size() != geometry->GetMatrices().size() ||
            groupAngularGaps.size() != groupSize)
        {
            throw std::runtime_error(
                "ReconstructCudaChunkedProj: invalid RTK angular-gap vector size.");
        }
        const auto projectionRegion = cpuGroupProj->GetLargestPossibleRegion();
        const auto projectionSize = projectionRegion.GetSize();
        for (std::size_t localView = 0; localView < groupSize; ++localView)
        {
            const double localGap = groupAngularGaps[localView];
            const double fullGap = fullAngularGaps[groupStart + localView];
            if (!std::isfinite(localGap) || !std::isfinite(fullGap) || localGap == 0.0)
                throw std::runtime_error(
                    "ReconstructCudaChunkedProj: invalid RTK angular gap.");
            const PixelType scale = static_cast<PixelType>(fullGap / localGap);
            ImageType::IndexType sliceIndex = projectionRegion.GetIndex();
            sliceIndex[2] += static_cast<ImageType::IndexType::IndexValueType>(localView);
            ImageType::SizeType sliceSize = projectionSize;
            sliceSize[2] = 1;
            ImageType::RegionType sliceRegion;
            sliceRegion.SetIndex(sliceIndex);
            sliceRegion.SetSize(sliceSize);
            itk::ImageRegionIterator<ImageType> pixelIt(cpuGroupProj, sliceRegion);
            for (pixelIt.GoToBegin(); !pixelIt.IsAtEnd(); ++pixelIt)
                pixelIt.Set(pixelIt.Get() * scale);
        }

        // Run the well-tested composite filter for this group.
        auto groupVolumeParams = volumeParams;
        groupVolumeParams.constantValue = 0.0f;
        auto groupResult = ReconstructCudaFullVolume(
            cpuGroupProj, subGeom, groupVolumeParams, noFovParams);
        if (!groupResult)
            throw std::runtime_error("ReconstructCudaChunkedProj: group reconstruction returned null.");

        // Accumulate: FDK backprojection is linear, so we ADD group results.
        if (!accumulator)
        {
            accumulator = groupResult;
        }
        else
        {
            itk::ImageRegionConstIterator<ImageType> srcIt(
                groupResult, groupResult->GetLargestPossibleRegion());
            itk::ImageRegionIterator<ImageType> dstIt(
                accumulator, accumulator->GetLargestPossibleRegion());
            for (; !dstIt.IsAtEnd(); ++dstIt, ++srcIt)
                dstIt.Set(dstIt.Get() + srcIt.Get());
        }

        if (fdkParams.slabProgress)
            fdkParams.slabProgress(g + 1, plan.numProjGroups);
    }

    if (volumeParams.constantValue != 0.0f)
    {
        for (itk::ImageRegionIterator<ImageType> it(
                 accumulator, accumulator->GetLargestPossibleRegion());
             !it.IsAtEnd(); ++it)
            it.Set(it.Get() + volumeParams.constantValue);
    }

    if (!fdkParams.applyFieldOfViewMask)
        return accumulator;

    if (fdkParams.fovMaskMode)
        return fovMask;

    const PixelType outsideValue = static_cast<PixelType>(fdkParams.fovOutsideValue);
    itk::ImageRegionConstIterator<ImageType> maskIt(
        fovMask, fovMask->GetLargestPossibleRegion());
    itk::ImageRegionIterator<ImageType> volIt(
        accumulator, accumulator->GetLargestPossibleRegion());
    for (; !volIt.IsAtEnd(); ++volIt, ++maskIt)
    {
        if (maskIt.Get() == PixelType{0})
            volIt.Set(outsideValue);
    }

    return accumulator;
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ReconstructCudaChunkedBoth(
    ImageType::Pointer& projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams,
    const CudaFdkPlan& plan,
    const std::vector<std::string>* projectionFiles,
    const ProjectionImageParams* projImgParams)
{
    if (!projections)
        throw std::invalid_argument("ReconstructCudaChunkedBoth: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCudaChunkedBoth: geometry is null.");
    if (!plan.useProjectionGroups || !plan.useSlabs)
        throw std::invalid_argument(
            "ReconstructCudaChunkedBoth: plan must use both projection groups and volume slabs.");
    if (projectionFiles == nullptr || projectionFiles->empty())
        throw std::invalid_argument("ReconstructCudaChunkedBoth: projectionFiles required.");
    if (projectionFiles->size() != geometry->GetMatrices().size())
        throw std::invalid_argument(
            "ReconstructCudaChunkedBoth: projection file count does not match geometry.");
    if (fdkParams.useParkerShortScan)
        throw std::runtime_error(
            "ReconstructCudaChunkedBoth: Parker short-scan weighting cannot be combined "
            "with projection groups; use volume slabs or the full path.");

    ValidateCudaFdkParameters(fdkParams);

    // No Parker weighting here; see the explicit guard above.
    ImageType::Pointer cpuSource = projections;

    // Pre-compute FoV mask.
    ImageType::Pointer fovMask;
    if (fdkParams.applyFieldOfViewMask)
    {
        using FovType = rtk::FieldOfViewImageFilter<ImageType, ImageType>;
        auto maskSeed = CreateEmptyVolume(volumeParams);
        auto fov = FovType::New();
        fov->SetInput(0, maskSeed);
        fov->SetProjectionsStack(cpuSource);
        fov->SetGeometry(geometry);
        fov->SetOutsideValue(0.0f);
        fov->SetInsideValue(1.0f);
        fov->SetMask(true);
        AttachAbortObserver(fov.GetPointer(), fdkParams.shouldStop);
        ThrowIfStopRequested(fdkParams.shouldStop);
        fov->Update();
        ThrowIfStopRequested(fdkParams.shouldStop);
        fovMask = fov->GetOutput();
    }

    cpuSource = nullptr;
    projections = nullptr;

    FdkParams noFovParams = fdkParams;
    noFovParams.applyFieldOfViewMask = false;
    noFovParams.projectionSubsetSize = 1;

    auto fullOutput = CreateEmptyVolume(volumeParams);
    const std::size_t totalSteps = plan.numSlabs * plan.numProjGroups;
    std::size_t step = 0;
    const auto fullAngularGaps = geometry->GetAngularGaps(geometry->GetSourceAngles());

    ProjectionImageParams imgParams;
    if (projImgParams) imgParams = *projImgParams;

    // Outer loop: volume slabs.
    std::size_t slabStartDim1 = 0;
    for (std::size_t s = 0; s < plan.numSlabs; ++s)
    {
        ThrowIfStopRequested(fdkParams.shouldStop);

        const std::size_t slabThickness =
            (s == plan.numSlabs - 1) ? plan.lastSlabSizeDim1 : plan.slabSizeDim1;
        auto slabVolParams = BuildSlabVolumeParams(volumeParams, slabStartDim1, slabThickness);

        ImageType::Pointer slabAccumulator;

        // Inner loop: projection groups — each uses the well-tested
        // composite filter, then we accumulate on CPU.
        for (std::size_t g = 0; g < plan.numProjGroups; ++g)
        {
            ThrowIfStopRequested(fdkParams.shouldStop);

            const std::size_t groupStart = geometry->GetMatrices().size() * g / plan.numProjGroups;
            const std::size_t groupEnd =
                geometry->GetMatrices().size() * (g + 1) / plan.numProjGroups;
            const std::size_t groupSize = groupEnd - groupStart;
            if (groupSize < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
                throw std::runtime_error("ReconstructCudaChunkedBoth: projection group is too small.");

            std::vector<std::string> groupFileNames(
                projectionFiles->begin() + static_cast<std::ptrdiff_t>(groupStart),
                projectionFiles->begin() + static_cast<std::ptrdiff_t>(groupStart + groupSize));
            ProjectionFileParams groupFileParams;
            groupFileParams.fileNames = std::move(groupFileNames);
            groupFileParams.sortLexicographically = false;
            auto cpuGroupProj = ReadProjections(groupFileParams, imgParams);
            ThrowIfStopRequested(fdkParams.shouldStop);

            // 组合分块路径下，每组重读后同样执行可选的 DL 截断补全。
            cpuGroupProj = ApplyDlTruncationCorrection(cpuGroupProj, fdkParams);

            auto subGeom = BuildGeometrySubset(geometry, groupStart, groupStart + groupSize);

            // Keep the same full-scan angular weights as the non-grouped FDK.
            const auto groupAngularGaps =
                subGeom->GetAngularGaps(subGeom->GetSourceAngles());
            if (fullAngularGaps.size() != geometry->GetMatrices().size() ||
                groupAngularGaps.size() != groupSize)
            {
                throw std::runtime_error(
                    "ReconstructCudaChunkedBoth: invalid RTK angular-gap vector size.");
            }
            const auto projectionRegion = cpuGroupProj->GetLargestPossibleRegion();
            const auto projectionSize = projectionRegion.GetSize();
            for (std::size_t localView = 0; localView < groupSize; ++localView)
            {
                const double localGap = groupAngularGaps[localView];
                const double fullGap = fullAngularGaps[groupStart + localView];
                if (!std::isfinite(localGap) || !std::isfinite(fullGap) || localGap == 0.0)
                    throw std::runtime_error(
                        "ReconstructCudaChunkedBoth: invalid RTK angular gap.");
                const PixelType scale = static_cast<PixelType>(fullGap / localGap);
                ImageType::IndexType sliceIndex = projectionRegion.GetIndex();
                sliceIndex[2] += static_cast<ImageType::IndexType::IndexValueType>(localView);
                ImageType::SizeType sliceSize = projectionSize;
                sliceSize[2] = 1;
                ImageType::RegionType sliceRegion;
                sliceRegion.SetIndex(sliceIndex);
                sliceRegion.SetSize(sliceSize);
                itk::ImageRegionIterator<ImageType> pixelIt(cpuGroupProj, sliceRegion);
                for (pixelIt.GoToBegin(); !pixelIt.IsAtEnd(); ++pixelIt)
                    pixelIt.Set(pixelIt.Get() * scale);
            }

            auto groupVolumeParams = slabVolParams;
            groupVolumeParams.constantValue = 0.0f;
            auto groupResult = ReconstructCudaFullVolume(
                cpuGroupProj, subGeom, groupVolumeParams, noFovParams);

            if (!slabAccumulator)
            {
                slabAccumulator = groupResult;
            }
            else
            {
                itk::ImageRegionConstIterator<ImageType> srcIt(
                    groupResult, groupResult->GetLargestPossibleRegion());
                itk::ImageRegionIterator<ImageType> dstIt(
                    slabAccumulator, slabAccumulator->GetLargestPossibleRegion());
                for (; !dstIt.IsAtEnd(); ++dstIt, ++srcIt)
                    dstIt.Set(dstIt.Get() + srcIt.Get());
            }

            if (fdkParams.slabProgress)
                fdkParams.slabProgress(++step, totalSteps);
        }

        if (volumeParams.constantValue != 0.0f)
        {
            for (itk::ImageRegionIterator<ImageType> it(
                     slabAccumulator, slabAccumulator->GetLargestPossibleRegion());
                 !it.IsAtEnd(); ++it)
                it.Set(it.Get() + volumeParams.constantValue);
        }
        PasteSlabIntoFullVolume(fullOutput, slabAccumulator, slabStartDim1);
        slabStartDim1 += slabThickness;
    }

    if (!fdkParams.applyFieldOfViewMask)
        return fullOutput;

    if (fdkParams.fovMaskMode)
        return fovMask;

    const PixelType outsideValue = static_cast<PixelType>(fdkParams.fovOutsideValue);
    itk::ImageRegionConstIterator<ImageType> maskIt(
        fovMask, fovMask->GetLargestPossibleRegion());
    itk::ImageRegionIterator<ImageType> volIt(
        fullOutput, fullOutput->GetLargestPossibleRegion());
    for (; !volIt.IsAtEnd(); ++volIt, ++maskIt)
    {
        if (maskIt.Get() == PixelType{0})
            volIt.Set(outsideValue);
    }

    return fullOutput;
}

FdkPipeline::ImageType::Pointer
FdkPipeline::ReconstructCuda(
    ImageType::Pointer& projections,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams,
    const std::vector<std::string>* projectionFiles,
    const ProjectionImageParams* projImgParams)
{
    if (!projections)
        throw std::invalid_argument("ReconstructCuda: projections is null.");
    if (!geometry)
        throw std::invalid_argument("ReconstructCuda: geometry is null.");

    // 可选：DL 截断投影补全，在规划/上传 GPU 之前执行。
    projections = ApplyDlTruncationCorrection(projections, fdkParams);

    ValidateCudaFdkParameters(fdkParams);

    std::string planError;
    const CudaFdkPlan plan = PlanCudaFdk(projections, volumeParams, fdkParams, &planError);

    // Full path: no chunking of any kind.
    // Also treat single-group projection chunking as full-path: extra overhead
    // (disk re-read, etc.) with no benefit when all projections fit in one group.
    if ((!plan.useSlabs && !plan.useProjectionGroups) ||
        (plan.useProjectionGroups && !plan.useSlabs && plan.numProjGroups <= 1))
    {
        if (!planError.empty())
            throw std::runtime_error(planError);
        std::cerr << "[FdkPipeline] CUDA FDK full-volume path." << std::endl;
        return ReconstructCudaFullVolume(projections, geometry, volumeParams, fdkParams);
    }

    // Projection chunking paths need the file list for disk re-reads.
    // If not available (e.g. called from SART init), fall back to the
    // full-volume path which keeps the CPU stack alive.
    const bool haveFileList = projectionFiles != nullptr && !projectionFiles->empty();

    // Projection-only chunking.
    if (plan.useProjectionGroups && !plan.useSlabs)
    {
        if (haveFileList)
        {
            std::cerr << "[FdkPipeline] CUDA FDK projection-chunked path: "
                      << plan.numProjGroups << " groups." << std::endl;
            return ReconstructCudaChunkedProj(
                projections, geometry, volumeParams, fdkParams, plan,
                projectionFiles, projImgParams);
        }
        return ReconstructCudaFullVolume(projections, geometry, volumeParams, fdkParams);
    }

    // Volume-only chunking (existing path).
    if (!plan.useProjectionGroups && plan.useSlabs)
    {
        std::cerr << "[FdkPipeline] CUDA FDK volume-slab path: "
                  << plan.numSlabs << " slabs." << std::endl;
        return ReconstructCudaChunked(
            projections, geometry, volumeParams, fdkParams, plan);
    }

    // Both chunking strategies.
    if (haveFileList)
    {
        std::cerr << "[FdkPipeline] CUDA FDK combined path: "
                  << plan.numSlabs << " slabs x "
                  << plan.numProjGroups << " projection groups." << std::endl;
        return ReconstructCudaChunkedBoth(
            projections, geometry, volumeParams, fdkParams, plan,
            projectionFiles, projImgParams);
    }
    return ReconstructCudaFullVolume(projections, geometry, volumeParams, fdkParams);
}

FdkPipeline::ImageType::Pointer
FdkPipeline::RunCudaStreaming(
    const ProjectionFileParams& fileParams,
    const ProjectionImageParams& projectionImageParams,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams)
{
    /*
     * GPU 空闲显存会被显示、驱动及 CUDA 内存池动态占用。若某一组在预检时
     * 发现预算不足，前一次尝试的局部对象已随栈展开释放；从头以更薄 slab
     * 重跑，避免留下不完整输出，也不对仍可能被 ITK/RTK 引用的上下文做 reset。
     */
    constexpr std::size_t initialSlabLimit = 32;
    constexpr std::size_t minimumRetrySlabLimit = 4;
    std::size_t slabLimit = initialSlabLimit;
    auto reduceSlabForMemory = [&](const std::string& error) {
        if (slabLimit <= minimumRetrySlabLimit)
            return false;

        const std::size_t nextLimit = std::max(minimumRetrySlabLimit, slabLimit / 2);
        LogCudaStreamingStage(
            "[FdkPipeline] Memory allocation failed during CUDA streaming: " + error +
            ". Restarting the entire reconstruction with slab limit " +
            std::to_string(nextLimit) + " (was " + std::to_string(slabLimit) +
            "). No partial output will be saved.");
        slabLimit = nextLimit;
        return true;
    };

    for (;;)
    {
        try
        {
            return RunCudaStreamingAttempt(
                fileParams, projectionImageParams, geometry,
                volumeParams, fdkParams, slabLimit);
        }
        catch (const CudaMemoryBudgetExceeded& e)
        {
            if (!reduceSlabForMemory(e.what()))
                throw CudaMemoryBudgetExceeded(
                    std::string(e.what()) +
                    " Automatic retries reached the minimum slab depth (4 slices). "
                    "Close GPU-intensive applications and retry; CPU fallback is intentionally disabled "
                    "for this large-volume task.");
        }
        catch (const itk::MemoryAllocationError& e)
        {
            if (!reduceSlabForMemory(e.what()))
                throw std::runtime_error(
                    std::string("CUDA streaming host-memory retries exhausted at 4 slices: ") + e.what() +
                    ". Free system memory and close memory-intensive applications before retrying.");
        }
        catch (const std::bad_alloc& e)
        {
            if (!reduceSlabForMemory(e.what()))
                throw std::runtime_error(
                    std::string("CUDA streaming host-memory retries exhausted at 4 slices: ") + e.what() +
                    ". Free system memory and close memory-intensive applications before retrying.");
        }
    }
}

FdkPipeline::ImageType::Pointer
FdkPipeline::RunCudaStreamingAttempt(
    const ProjectionFileParams& fileParams,
    const ProjectionImageParams& projectionImageParams,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams,
    std::size_t maxSlabSlices)
{
    if (!geometry)
        throw std::invalid_argument("RunCudaStreaming: geometry is null.");
    if (fdkParams.useParkerShortScan)
        throw std::runtime_error(
            "Low-memory CUDA FDK currently does not support Parker short-scan weighting. "
            "Disable Parker or use a full-memory reconstruction path.");
    ValidateCudaFdkParameters(fdkParams);

    const auto files = CollectProjectionFiles(fileParams);
    const std::size_t totalViews = files.size();
    if (totalViews != geometry->GetMatrices().size())
        throw std::runtime_error("RunCudaStreaming: projection count does not match geometry.");
    if (totalViews < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
        throw std::runtime_error("RunCudaStreaming: not enough projections for CUDA FDK.");

    // 只读取第一张图的头信息，提前知道单张投影大小，不创建全量投影栈。
    using ReaderType = itk::ImageFileReader<ImageType>;
    auto headerReader = ReaderType::New();
    headerReader->SetFileName(NativeFilePath::forItk(files.front()));
    headerReader->UpdateOutputInformation();
    const auto detectorSize = headerReader->GetOutput()->GetLargestPossibleRegion().GetSize();
    std::size_t oneViewElements = 0;
    std::size_t oneViewBytes = 0;
    if (!TryMultiplySize(
            static_cast<std::size_t>(detectorSize[0]),
            static_cast<std::size_t>(detectorSize[1]),
            &oneViewElements) ||
        !TryMultiplySize(oneViewElements, sizeof(PixelType), &oneViewBytes) ||
        oneViewBytes == 0)
        throw std::runtime_error("RunCudaStreaming: projection image has an empty dimension.");

    const std::size_t freeBytes = HnuctCudaFreeMemoryBytes();
    if (freeBytes == 0)
        throw std::runtime_error("RunCudaStreaming: failed to query free CUDA memory.");

    const std::size_t dimX = static_cast<std::size_t>(volumeParams.size[0]);
    const std::size_t dimY = static_cast<std::size_t>(volumeParams.size[1]);
    const std::size_t dimZ = static_cast<std::size_t>(volumeParams.size[2]);
    if (dimX == 0 || dimY == 0 || dimZ == 0)
        throw std::invalid_argument("RunCudaStreaming: volume dimensions must be greater than zero.");
    if (maxSlabSlices == 0)
        throw std::invalid_argument("RunCudaStreaming: maxSlabSlices must be greater than zero.");
    std::size_t planeElements = 0;
    std::size_t fullVolumeElements = 0;
    std::size_t planeBytes = 0;
    std::size_t fullVolumeBytes = 0;
    if (!TryMultiplySize(dimX, dimZ, &planeElements) ||
        !TryMultiplySize(planeElements, sizeof(PixelType), &planeBytes) ||
        !TryMultiplySize(planeElements, dimY, &fullVolumeElements) ||
        !TryMultiplySize(fullVolumeElements, sizeof(PixelType), &fullVolumeBytes))
    {
        throw std::overflow_error("RunCudaStreaming: volume dimensions overflow size_t.");
    }
    constexpr std::size_t reserveBytes = 512ULL * 1024ULL * 1024ULL;
    const std::size_t usableBytes = freeBytes - freeBytes / 4 - freeBytes / 50;
    // 即使显存允许，过厚 slab 也会同时放大 CPU 侧的 FoV 掩膜、
    // CUDA->CPU 结果拷贝和 ITK FFT 暂存。限制单块高度，控制整段重建峰值。
    const std::size_t maxStreamingSlabSlices = maxSlabSlices;

    // CUDA 投影卷积的 FFT 临时缓冲远大于投影本身；即使显存预算允许，
    // 16 张以上也可能触发 cuFFT WORKAREA 分配失败。低显存安全模式固定
    // 从 16 张开始，并在后续预算不足时继续减半。
    std::size_t groupViews = std::min<std::size_t>(16, totalViews);
    const std::size_t maxGroups =
        totalViews / static_cast<std::size_t>(ReconLimits::MinCudaProjections);
    if (maxGroups == 0)
        throw std::runtime_error("RunCudaStreaming: not enough projections for a valid CUDA group.");

    /* For N not divisible by 16, increase the group capacity enough to make
     * all balanced groups contain at least the CUDA minimum. */
    const std::size_t requiredGroupViews =
        (totalViews - 1) / maxGroups + 1;
    if (groupViews < requiredGroupViews)
        groupViews = requiredGroupViews;
    std::size_t slabThickness = 0;
    while (groupViews >= static_cast<std::size_t>(ReconLimits::MinCudaProjections))
    {
        std::size_t groupBytes = 0;
        std::size_t fixedBytes = 0;
        if (TryMultiplySize(groupViews, oneViewBytes, &groupBytes) &&
            TryAddSize(groupBytes, reserveBytes, &fixedBytes) &&
            usableBytes > fixedBytes)
        {
            const std::size_t maxSlabBytes =
                (usableBytes - fixedBytes) / 2;
            slabThickness = planeBytes > 0 ? maxSlabBytes / planeBytes : 0;
            if (slabThickness > 0)
                break;
        }
        groupViews /= 2;
    }
    if (groupViews < static_cast<std::size_t>(ReconLimits::MinCudaProjections) ||
        slabThickness == 0)
    {
        std::ostringstream oss;
        oss << "Insufficient CUDA memory even for the minimum projection batch and one volume slice. "
            << "Free CUDA memory: " << (static_cast<double>(freeBytes) / (1024.0*1024.0*1024.0))
            << " GiB; one projection: " << (static_cast<double>(oneViewBytes)/(1024.0*1024.0*1024.0))
            << " GiB; minimum batch: " << ReconLimits::MinCudaProjections << " views.";
        throw std::runtime_error(oss.str());
    }
    if (slabThickness > dimY)
        slabThickness = dimY;
    if (slabThickness > maxStreamingSlabSlices)
        slabThickness = maxStreamingSlabSlices;
    const std::size_t numSlabs = (dimY + slabThickness - 1) / slabThickness;
    const std::size_t numGroups = (totalViews + groupViews - 1) / groupViews;
    if (numGroups == 0 || numGroups > maxGroups)
        throw std::runtime_error(
            "RunCudaStreaming: available CUDA memory cannot form projection groups "
            "with at least 16 views each.");

#ifdef _WIN32
    /*
     * 低内存重试只会缩小 GPU slab，最终输出体仍然需要在主机上存在。
     * 在进入 ITK Allocate() 前做一次保守预检，避免 Windows 提交内存耗尽
     * 后表现为卡死或进程被系统终止。写盘时 PermuteAxes 可能再保留一份
     * 请求区域，因此预算按两份完整体、两份投影组、一份 slab 和 1 GiB
     * 工作空间估算；这不是精确峰值，只用于给用户可操作的提前错误提示。
     */
    MEMORYSTATUSEX memoryStatus{};
    memoryStatus.dwLength = sizeof(memoryStatus);
    if (GlobalMemoryStatusEx(&memoryStatus))
    {
        std::size_t groupBytes = 0;
        std::size_t slabBytes = 0;
        std::size_t volumeDoubleBytes = 0;
        std::size_t groupDoubleBytes = 0;
        std::size_t hostRequiredBytes = 0;
        const bool hostEstimateOk =
            TryMultiplySize(groupViews, oneViewBytes, &groupBytes) &&
            TryMultiplySize(planeBytes, slabThickness, &slabBytes) &&
            TryMultiplySize(fullVolumeBytes, 2, &volumeDoubleBytes) &&
            TryMultiplySize(groupBytes, 2, &groupDoubleBytes) &&
            TryAddSize(volumeDoubleBytes, groupDoubleBytes, &hostRequiredBytes) &&
            TryAddSize(hostRequiredBytes, slabBytes, &hostRequiredBytes);
        const std::size_t reserveBytesHost = 1024ULL * 1024ULL * 1024ULL;
        if (!hostEstimateOk || !TryAddSize(hostRequiredBytes, reserveBytesHost, &hostRequiredBytes))
            throw CudaStreamingHostOutputAllocationError(
                "CUDA streaming host-memory estimate overflowed size_t.");
        const std::size_t availableBytes =
            static_cast<std::size_t>(memoryStatus.ullAvailPhys);
        const std::size_t availableBudget = availableBytes - availableBytes / 4;
        if (hostRequiredBytes > availableBudget)
        {
            std::ostringstream oss;
            oss << "Insufficient host memory for CUDA streaming output. Estimated peak: "
                << (static_cast<double>(hostRequiredBytes) / (1024.0 * 1024.0 * 1024.0))
                << " GiB; available physical memory: "
                << (static_cast<double>(availableBytes) / (1024.0 * 1024.0 * 1024.0))
                << " GiB. Close Slicer/other memory-intensive applications or reduce the "
                   "reconstruction volume before retrying.";
            throw CudaStreamingHostOutputAllocationError(oss.str());
        }
    }
#endif
    const auto fullAngularGaps = geometry->GetAngularGaps(geometry->GetSourceAngles());

    std::size_t selectedSlabBytes = 0;
    if (!TryMultiplySize(planeBytes, slabThickness, &selectedSlabBytes))
        throw std::overflow_error("RunCudaStreaming: slab memory estimate overflowed size_t.");

    /*
     * RTK 的 FoV 掩膜只读取投影栈的尺寸与物理坐标，不读取像素值。
     * 构造一个无像素缓冲的元数据图像并配完整几何，避免每个 slab/group
     * 都重复创建 seed 与 FoV 输出；深度必须与完整 720 个几何视角一致。
     */
    ImageType::Pointer projectionStackInformation;
    if (fdkParams.applyFieldOfViewMask)
    {
        projectionStackInformation = ImageType::New();
        ImageType::IndexType projectionIndex;
        projectionIndex.Fill(0);
        ImageType::SizeType projectionSize;
        projectionSize[0] = detectorSize[0];
        projectionSize[1] = detectorSize[1];
        projectionSize[2] = totalViews;
        ImageType::RegionType projectionRegion;
        projectionRegion.SetIndex(projectionIndex);
        projectionRegion.SetSize(projectionSize);
        projectionStackInformation->SetRegions(projectionRegion);
        projectionStackInformation->SetOrigin(projectionImageParams.origin);
        projectionStackInformation->SetSpacing(projectionImageParams.spacing);
        projectionStackInformation->SetDirection(projectionImageParams.direction);
        projectionStackInformation->SetMetaDataDictionary(headerReader->GetOutput()->GetMetaDataDictionary());
    }

    {
        std::ostringstream message;
        message << "[FdkPipeline] CUDA streaming FDK: " << numGroups
                << " projection groups x " << numSlabs << " volume slabs; "
                << groupViews << " views/group, subset=1, "
                << slabThickness << " slices/slab.";
        LogCudaStreamingStage(message.str());
    }
    {
        std::ostringstream message;
        message << "[FdkPipeline] CUDA streaming FDK host output allocation: "
                << (static_cast<double>(fullVolumeBytes) / (1024.0 * 1024.0 * 1024.0))
                << " GiB for the final float volume; current slab buffer target: "
                << (static_cast<double>(selectedSlabBytes) /
                    (1024.0 * 1024.0 * 1024.0))
                << " GiB per volume buffer.";
        LogCudaStreamingStage(message.str());
    }

    ImageType::Pointer fullOutput;
    try
    {
        fullOutput = CreateEmptyVolume(volumeParams);
    }
    catch (const itk::ExceptionObject& e)
    {
        throw CudaStreamingHostOutputAllocationError(
            std::string("RunCudaStreaming failed allocating the final host output volume (") +
            std::to_string(static_cast<double>(fullVolumeBytes) /
                           (1024.0 * 1024.0 * 1024.0)) +
            " GiB): " + e.what());
    }
    catch (const std::bad_alloc&)
    {
        throw CudaStreamingHostOutputAllocationError(
            std::string("RunCudaStreaming failed allocating the final host output volume (") +
            std::to_string(static_cast<double>(fullVolumeBytes) /
                           (1024.0 * 1024.0 * 1024.0)) +
            " GiB). Close memory-intensive applications or reduce the reconstruction volume.");
    }
    catch (const std::exception& e)
    {
        throw CudaStreamingHostOutputAllocationError(
            std::string("RunCudaStreaming failed allocating the final host output volume (") +
            std::to_string(static_cast<double>(fullVolumeBytes) /
                           (1024.0 * 1024.0 * 1024.0)) +
            " GiB): " + e.what());
    }
    LogCudaStreamingStage(
        "[FdkPipeline] CUDA streaming FDK final host output volume allocated successfully.");
    const std::size_t totalSteps = numGroups * numSlabs;
    std::size_t completedSteps = 0;
    std::size_t slabStart = 0;

    for (std::size_t slabIndex = 0; slabIndex < numSlabs; ++slabIndex)
    {
        ThrowIfStopRequested(fdkParams.shouldStop);
        const std::size_t thisSlab = std::min(slabThickness, dimY - slabStart);
        const auto slabParams = BuildSlabVolumeParams(volumeParams, slabStart, thisSlab);
        ImageType::Pointer slabAccumulator;
        ImageType::Pointer slabFovMask;
        if (fdkParams.applyFieldOfViewMask)
        {
            LogCudaStreamingStage(
                "[FdkPipeline] CUDA streaming FDK computing full-geometry FoV mask for slab " +
                std::to_string(slabIndex + 1) + ".");
            auto seed = CreateEmptyVolume(slabParams);
            auto fov = rtk::FieldOfViewImageFilter<ImageType, ImageType>::New();
            fov->SetInput(0, seed);
            fov->SetProjectionsStack(projectionStackInformation);
            fov->SetGeometry(geometry);
            fov->SetOutsideValue(0.0f);
            fov->SetInsideValue(1.0f);
            fov->SetMask(true);
            AttachAbortObserver(fov.GetPointer(), fdkParams.shouldStop);
            fov->Update();
            slabFovMask = fov->GetOutput();
        }
        {
            std::ostringstream message;
            message << "[FdkPipeline] CUDA streaming FDK starting slab "
                    << (slabIndex + 1) << "/" << numSlabs << ", depth=" << thisSlab
                    << ", final volume host allocation already complete.";
            LogCudaStreamingStage(message.str());
        }

        for (std::size_t groupIndex = 0; groupIndex < numGroups; ++groupIndex)
        {
            ThrowIfStopRequested(fdkParams.shouldStop);
            // 均匀分配余数，避免末组过小（例如 737 视角按 32 分批会剩 9 张）。
            const std::size_t start = totalViews * groupIndex / numGroups;
            const std::size_t end = totalViews * (groupIndex + 1) / numGroups;
            const std::size_t count = end - start;
            if (count < static_cast<std::size_t>(ReconLimits::MinCudaProjections))
                throw std::runtime_error("RunCudaStreaming: final projection group is too small.");

            ProjectionFileParams groupFiles;
            groupFiles.fileNames.assign(
                files.begin() + static_cast<std::ptrdiff_t>(start),
                files.begin() + static_cast<std::ptrdiff_t>(start + count));
            groupFiles.sortLexicographically = false;
            {
                std::ostringstream message;
        message << "[FdkPipeline] CUDA streaming FDK reading projection group "
                        << (groupIndex + 1) << "/" << numGroups << ", views=" << count
                        << ", estimated float stack="
                        << (static_cast<double>(count * oneViewBytes) /
                            (1024.0 * 1024.0 * 1024.0))
                        << " GiB.";
                LogCudaStreamingStage(message.str());
            }
            auto groupProjections = ReadProjections(groupFiles, projectionImageParams);
            groupProjections = ApplyDlTruncationCorrection(groupProjections, fdkParams);
            auto groupGeometry = BuildGeometrySubset(geometry, start, start + count);

            /*
             * RTK 按传入 geometry 计算角度权重。分组几何会把每组首尾误认为
             * 扫描首尾，导致边界角度少算。逐视角乘 globalGap/groupGap，
             * 抵消分组边界影响，使分组累加保持与完整扫描的角度权重一致。
             */
            const auto groupAngularGaps =
                groupGeometry->GetAngularGaps(groupGeometry->GetSourceAngles());
            if (fullAngularGaps.size() != totalViews || groupAngularGaps.size() != count)
                throw std::runtime_error("RunCudaStreaming: invalid RTK angular-gap vector size.");
            const auto projectionRegion = groupProjections->GetLargestPossibleRegion();
            const auto projectionSize = projectionRegion.GetSize();
            for (std::size_t localView = 0; localView < count; ++localView)
            {
                const double localGap = groupAngularGaps[localView];
                const double fullGap = fullAngularGaps[start + localView];
                if (!std::isfinite(localGap) || !std::isfinite(fullGap) || localGap == 0.0)
                    throw std::runtime_error("RunCudaStreaming: invalid RTK angular gap.");
                const PixelType scale = static_cast<PixelType>(fullGap / localGap);
                ImageType::IndexType sliceIndex = projectionRegion.GetIndex();
                sliceIndex[2] += static_cast<ImageType::IndexType::IndexValueType>(localView);
                ImageType::SizeType sliceSize = projectionSize;
                sliceSize[2] = 1;
                ImageType::RegionType sliceRegion;
                sliceRegion.SetIndex(sliceIndex);
                sliceRegion.SetSize(sliceSize);
                itk::ImageRegionIterator<ImageType> pixelIt(groupProjections, sliceRegion);
                for (pixelIt.GoToBegin(); !pixelIt.IsAtEnd(); ++pixelIt)
                    pixelIt.Set(pixelIt.Get() * scale);
            }

            FdkParams groupParams = fdkParams;
            groupParams.applyFieldOfViewMask = false;
            // RTK CUDA FFT 的 projectionSubsetSize 会按子集创建批量 FFT
            // 工作区。基准 rtkfdk 使用 subset=1；这里必须保持同样的安全值，
            // 否则即使投影已分组，subset=16 仍可能得到 CUFFT ERROR #5。
            groupParams.projectionSubsetSize = 1;
            groupParams.slabProgress = {};
            auto groupVolumeParams = slabParams;
            groupVolumeParams.constantValue = 0.0f;
            LogCudaStreamingStage(
                "[FdkPipeline] CUDA streaming FDK running CUDA FDK for slab " +
                std::to_string(slabIndex + 1) + ", group " +
                std::to_string(groupIndex + 1) + ".");

            /*
             * 先上传本组投影，再立刻释放 CPU 侧约 0.39 GiB 的 float 投影栈。
             * 如果直接调用 CPU-image 重载，它会把这份投影保留到 CUDA FDK 和
             * slab 回传 CPU 全部完成；大体积时会与 1.7 GiB 总输出及 slab 结果
             * 同时占用主机内存，容易触发 ITK 的图像缓冲分配失败。
             */
            ImageType::Pointer groupResult;
            {
                // 本机 RTK CUDA 二进制每处理 16 视角会残留约 416 MiB 设备资源，
                // 即使图像与 FDK 滤波器引用已释放仍持续增长。以独立组为上下文边界：
                // 返回普通 CPU 图像后，先销毁全部组内 CUDA 对象，再回收设备上下文。
                // 必须保持本入口独占设备 0，禁止与其它 CUDA 重建并发调用。
                struct GroupContextCleanup {
                    ~GroupContextCleanup() { HnuctCudaResetDevice(); }
                } cleanup;
                auto cudaGroupProjections = ToCudaImage(groupProjections, fdkParams.shouldStop);
                groupProjections = nullptr;
                LogCudaStreamingStage(
                    "[FdkPipeline] CUDA streaming FDK sharing projection host buffer with CUDA image.");
                groupResult = ReconstructCudaFullVolume(
                    cudaGroupProjections, groupGeometry, groupVolumeParams, groupParams);
            }
            LogCudaStreamingStage(
                "[FdkPipeline] CUDA streaming FDK completed group; CUDA objects destroyed and device context reclaimed.");

            if (!slabAccumulator)
                slabAccumulator = groupResult;
            else
            {
                itk::ImageRegionConstIterator<ImageType> srcIt(
                    groupResult, groupResult->GetLargestPossibleRegion());
                itk::ImageRegionIterator<ImageType> dstIt(
                    slabAccumulator, slabAccumulator->GetLargestPossibleRegion());
                for (; !dstIt.IsAtEnd(); ++dstIt, ++srcIt)
                    dstIt.Set(dstIt.Get() + srcIt.Get());
                groupResult = nullptr;
            }

            if (fdkParams.slabProgress)
                fdkParams.slabProgress(++completedSteps, totalSteps);
        }

        if (volumeParams.constantValue != 0.0f)
        {
            for (itk::ImageRegionIterator<ImageType> it(
                     slabAccumulator, slabAccumulator->GetLargestPossibleRegion());
                 !it.IsAtEnd(); ++it)
                it.Set(it.Get() + volumeParams.constantValue);
        }
        if (slabFovMask)
        {
            itk::ImageRegionConstIterator<ImageType> maskIt(
                slabFovMask, slabFovMask->GetLargestPossibleRegion());
            itk::ImageRegionIterator<ImageType> volIt(
                slabAccumulator, slabAccumulator->GetLargestPossibleRegion());
            for (; !volIt.IsAtEnd(); ++volIt, ++maskIt)
            {
                if (maskIt.Get() == 0.0f)
                    volIt.Set(fdkParams.fovMaskMode ? 0.0f : static_cast<PixelType>(fdkParams.fovOutsideValue));
                else if (fdkParams.fovMaskMode)
                    volIt.Set(1.0f);
            }
        }
        PasteSlabIntoFullVolume(fullOutput, slabAccumulator, slabStart);
        slabStart += thisSlab;
    }

    return fullOutput;
}

#endif

FdkPipeline::ImageType::Pointer
FdkPipeline::ApplyDlTruncationCorrection(
    ImageType::Pointer projections,
    const FdkParams& fdkParams)
{
    /*
     * DL 截断投影补全挂载点（专利 DL-DCC-FDK）。
     * 未配置时原样返回，保证旧行为不变。
     */
    if (!fdkParams.dlTruncation || !projections)
        return projections;

    hnuct::DlTruncationOptions options = *fdkParams.dlTruncation;
    if (!options.shouldStop)
        options.shouldStop = fdkParams.shouldStop;

    std::string error;
    ImageType::Pointer corrected =
        hnuct::DlTruncationCorrection::Apply(projections, options, &error);
    if (!corrected)
        throw std::runtime_error("DL truncation correction failed: " + error);
    return corrected;
}

FdkPipeline::ImageType::Pointer
FdkPipeline::RunCpu(
    const ProjectionFileParams& fileParams,
    const ProjectionImageParams& projectionImageParams,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams)
{
    auto projections = ReadProjections(fileParams, projectionImageParams);
    return ReconstructCpu(projections, geometry, volumeParams, fdkParams);
}

#ifdef RTK_USE_CUDA
FdkPipeline::ImageType::Pointer
FdkPipeline::RunCuda(
    const ProjectionFileParams& fileParams,
    const ProjectionImageParams& projectionImageParams,
    GeometryType::Pointer geometry,
    const VolumeParams& volumeParams,
    const FdkParams& fdkParams)
{
    auto projections = ReadProjections(fileParams, projectionImageParams);
    return ReconstructCuda(projections, geometry, volumeParams, fdkParams);
}
#endif
