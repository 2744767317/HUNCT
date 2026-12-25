#include "dltruncationfilter.h"

#ifdef HNUCT_USE_ONNXRUNTIME
#  include <onnxruntime_cxx_api.h>
#endif

#include <itkImageRegion.h>
#include <itkImageRegionConstIterator.h>
#include <itkImageRegionIterator.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace hnuct
{

namespace
{

std::string SetError(std::string* errorMessage, const std::string& message)
{
    if (errorMessage)
        *errorMessage = message;
    return message;
}

bool ValidateInput(const DlTruncationCorrection::ImageType* input, std::string* errorMessage)
{
    if (!input)
    {
        SetError(errorMessage, "input projection stack is null.");
        return false;
    }
    const auto size = input->GetLargestPossibleRegion().GetSize();
    if (size[0] == 0 || size[1] == 0 || size[2] == 0)
    {
        SetError(errorMessage, "input projection stack region is empty.");
        return false;
    }
    return true;
}

// ITK 图像通常内存连续；不连续时回退到迭代器逐像素拷贝。
bool IsContiguous(const DlTruncationCorrection::ImageType* image)
{
    const auto* container = image->GetPixelContainer();
    if (!container)
        return false;
    if (container->Size() != image->GetLargestPossibleRegion().GetNumberOfPixels())
        return false;
    const auto index = image->GetLargestPossibleRegion().GetIndex();
    return (index[0] == 0 && index[1] == 0 && index[2] == 0);
}

// 逐视角拷贝：把第 z 帧压平到 dst。
void CopyViewToBuffer(
    const DlTruncationCorrection::ImageType* image,
    std::size_t z,
    std::size_t height,
    std::size_t width,
    const float* basePointer,
    float* dst)
{
    if (basePointer)
    {
        std::memcpy(dst, basePointer + z * height * width, height * width * sizeof(float));
        return;
    }

    DlTruncationCorrection::ImageType::RegionType region =
        image->GetLargestPossibleRegion();
    region.SetIndex(2, static_cast<DlTruncationCorrection::ImageType::IndexValueType>(z));
    region.SetSize(2, 1);
    itk::ImageRegionConstIterator<DlTruncationCorrection::ImageType> it(image, region);
    std::size_t i = 0;
    for (; !it.IsAtEnd(); ++it, ++i)
        dst[i] = it.Get();
}

// 把压平的 buffer 写回第 z 帧。
void CopyBufferToView(
    DlTruncationCorrection::ImageType* image,
    std::size_t z,
    std::size_t height,
    std::size_t width,
    const float* basePointer,
    const float* src)
{
    if (basePointer)
    {
        // 直接写入连续缓冲；写完后调用方需要 Modified()。
        float* mutableBase = const_cast<float*>(basePointer);
        std::memcpy(mutableBase + z * height * width, src, height * width * sizeof(float));
        return;
    }

    DlTruncationCorrection::ImageType::RegionType region =
        image->GetLargestPossibleRegion();
    region.SetIndex(2, static_cast<DlTruncationCorrection::ImageType::IndexValueType>(z));
    region.SetSize(2, 1);
    itk::ImageRegionIterator<DlTruncationCorrection::ImageType> it(image, region);
    std::size_t i = 0;
    for (; !it.IsAtEnd(); ++it, ++i)
        it.Set(src[i]);
}

bool IsStopRequested(const DlTruncationOptions& options)
{
    return static_cast<bool>(options.shouldStop) && options.shouldStop();
}

inline float Normalize(float value, double mean, double stdDev)
{
    return static_cast<float>((static_cast<double>(value) - mean) / stdDev);
}

inline float Denormalize(float value, double mean, double stdDev)
{
    return static_cast<float>(static_cast<double>(value) * stdDev + mean);
}

#ifdef HNUCT_USE_ONNXRUNTIME

Ort::Env& GetOrtEnv()
{
    static Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "hnuct-dltruncation");
    return env;
}

const ORTCHAR_T* ModelPathChars(const std::string& modelPath, std::wstring& wideStorage)
{
#ifdef ORT_USE_WCHAR
    wideStorage = std::filesystem::u8path(modelPath).wstring();
    return wideStorage.c_str();
#else
    (void)wideStorage;
    return modelPath.c_str();
#endif
}

std::string AllocationNameToString(Ort::AllocatedStringPtr&& name)
{
#ifdef ORT_USE_WCHAR
    const ORTCHAR_T* raw = name.get();
    if (!raw)
        return {};
    const std::wstring wide(raw);
    return std::string(wide.begin(), wide.end());
#else
    const char* raw = name.get();
    return raw ? std::string(raw) : std::string();
#endif
}

bool CheckStopAndProgress(
    const DlTruncationOptions& options,
    std::size_t currentViews,
    std::size_t totalViews,
    std::string* errorMessage)
{
    if (IsStopRequested(options))
    {
        SetError(errorMessage, "DL truncation correction canceled.");
        return false;
    }
    if (options.progress)
        options.progress(currentViews, totalViews);
    return true;
}

bool ResolveTensorName(
    const Ort::Session& session,
    const std::string& preferred,
    bool isInput,
    std::string& resolved,
    std::string* errorMessage)
{
    if (!preferred.empty())
    {
        resolved = preferred;
        return true;
    }
    try
    {
        if (isInput)
            resolved = AllocationNameToString(session.GetInputNameAllocated(0));
        else
            resolved = AllocationNameToString(session.GetOutputNameAllocated(0));
        if (resolved.empty())
        {
            SetError(errorMessage, "failed to read ONNX tensor name for " +
                                       std::string(isInput ? "input" : "output") + ".");
            return false;
        }
        return true;
    }
    catch (const std::exception& e)
    {
        SetError(errorMessage,
                 "failed to read ONNX tensor name: " + std::string(e.what()));
        return false;
    }
}

using ImageType = DlTruncationCorrection::ImageType;

ImageType::Pointer
ApplyWithSession(ImageType::Pointer input,
                 const DlTruncationOptions& options,
                 std::string* errorMessage)
{
    if (options.normStd <= 0.0)
    {
        SetError(errorMessage, "normStd must be > 0.");
        return nullptr;
    }

    std::filesystem::path modelPath(options.modelPath);
    if (!std::filesystem::exists(modelPath))
    {
        SetError(errorMessage, "ONNX model file does not exist: " + options.modelPath);
        return nullptr;
    }

    try
    {
        Ort::SessionOptions sessionOptions;
        sessionOptions.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
        if (options.useCuda)
        {
            OrtCUDAProviderOptions cudaOptions{};
            cudaOptions.device_id = options.cudaDeviceId;
            sessionOptions.AppendExecutionProvider_CUDA(cudaOptions);
        }
        else
        {
            const unsigned int hwThreads = std::max(1u, std::thread::hardware_concurrency());
            sessionOptions.SetIntraOpNumThreads(static_cast<int>(std::min(8u, hwThreads)));
        }

        std::wstring widePath;
        const ORTCHAR_T* pathCStr = ModelPathChars(options.modelPath, widePath);
        Ort::Session session(GetOrtEnv(), pathCStr, sessionOptions);

        std::string inName;
        std::string outName;
        if (!ResolveTensorName(session, options.inputName, true, inName, errorMessage) ||
            !ResolveTensorName(session, options.outputName, false, outName, errorMessage))
            return nullptr;

        Ort::TypeInfo typeInfo = session.GetInputTypeInfo(0);
        Ort::TensorTypeAndShapeInfo tensorInfo = typeInfo.GetTensorTypeAndShapeInfo();
        const std::vector<int64_t> inputShapes = tensorInfo.GetShape();
        if (inputShapes.size() != 4)
        {
            SetError(errorMessage, "expected 4-D ONNX input [N,1,H,W], got " +
                                       std::to_string(inputShapes.size()) + " dims.");
            return nullptr;
        }

        const std::size_t fixedBatch =
            inputShapes[0] > 0 ? static_cast<std::size_t>(inputShapes[0]) : 0;
        if (inputShapes[1] != 1 && inputShapes[1] != -1)
        {
            SetError(errorMessage, "model input must have 1 channel, got " +
                                       std::to_string(inputShapes[1]) + ".");
            return nullptr;
        }
        const std::size_t fixedHeight =
            inputShapes[2] > 0 ? static_cast<std::size_t>(inputShapes[2]) : 0;
        const std::size_t fixedWidth =
            inputShapes[3] > 0 ? static_cast<std::size_t>(inputShapes[3]) : 0;

        const auto inputSize = input->GetLargestPossibleRegion().GetSize();
        const std::size_t height = inputSize[1];
        const std::size_t width = inputSize[0];
        const std::size_t numViews = inputSize[2];

        if (fixedHeight != 0 && fixedHeight != height)
        {
            SetError(errorMessage, "model expects fixed H=" + std::to_string(fixedHeight) +
                                       " but detector provides H=" + std::to_string(height) +
                                       ".");
            return nullptr;
        }
        if (fixedWidth != 0 && fixedWidth != width)
        {
            SetError(errorMessage, "model expects fixed W=" + std::to_string(fixedWidth) +
                                       " but detector provides W=" + std::to_string(width) +
                                       ".");
            return nullptr;
        }

        // 模型固定 batch 时强制按模型 batch 跑，且视角总数必须能整除。
        std::size_t batchSize = options.batchSize > 0 ? options.batchSize : 1;
        if (fixedBatch > 1)
        {
            batchSize = fixedBatch;
            if (numViews % fixedBatch != 0)
            {
                SetError(errorMessage, "model fixed batch " + std::to_string(fixedBatch) +
                                           " does not divide view count " + std::to_string(numViews) + ".");
                return nullptr;
            }
        }
        if (batchSize > numViews)
            batchSize = numViews;

        // 填充到 padToMultiple 的整数倍（全卷积网络常见要求），输出再裁剪回原尺寸。
        std::size_t padHeight = height;
        std::size_t padWidth = width;
        const std::size_t padM = options.padToMultiple > 0 ? options.padToMultiple : 1;
        if (padM > 1)
        {
            padHeight = ((height + padM - 1) / padM) * padM;
            padWidth = ((width + padM - 1) / padM) * padM;
        }

        // 输出体：先整体复制输入，再逐视角覆盖（未修正区域与输入完全一致）。
        auto output = ImageType::New();
        output->CopyInformation(input);
        output->SetRegions(input->GetLargestPossibleRegion());
        output->Allocate();

        const bool inputContiguous = IsContiguous(input);
        const float* inputBase = inputContiguous ? input->GetBufferPointer() : nullptr;
        float* outputBase = output->GetBufferPointer();
        const bool outputContiguous = (outputBase != nullptr);

        if (inputContiguous && outputContiguous)
        {
            std::memcpy(outputBase, inputBase,
                        input->GetLargestPossibleRegion().GetNumberOfPixels() * sizeof(float));
        }
        else
        {
            for (std::size_t z = 0; z < numViews; ++z)
            {
                std::vector<float> row(width * height);
                CopyViewToBuffer(input, z, height, width, inputBase, row.data());
                CopyBufferToView(output, z, height, width, outputBase, row.data());
            }
        }
        output->Modified();

        // 推理输入/输出缓冲（复用，避免反复分配）。
        std::vector<float> runInput;
        std::vector<float> runOutput(padHeight * padWidth);

        std::vector<const char*> inputNames{inName.c_str()};
        std::vector<const char*> outputNames{outName.c_str()};

        const std::size_t totalBatches = (numViews + batchSize - 1) / batchSize;
        for (std::size_t b = 0; b < totalBatches; ++b)
        {
            if (!CheckStopAndProgress(options, b * batchSize, numViews, errorMessage))
                return nullptr;

            const std::size_t viewOffset = b * batchSize;
            const std::size_t viewsInBatch = std::min(batchSize, numViews - viewOffset);

            // 原始数据 → 零填充 → 归一化入 tensor。
            runInput.assign(viewsInBatch * padHeight * padWidth, 0.0f);
            for (std::size_t v = 0; v < viewsInBatch; ++v)
            {
                const std::size_t z = viewOffset + v;
                std::vector<float> viewBuffer;
                const float* viewSrc = nullptr;
                if (inputBase)
                {
                    viewSrc = inputBase + z * height * width;
                }
                else
                {
                    viewBuffer.resize(width * height);
                    CopyViewToBuffer(input, z, height, width, nullptr, viewBuffer.data());
                    viewSrc = viewBuffer.data();
                }

                float* dstRow = runInput.data() + v * padHeight * padWidth;
                for (std::size_t y = 0; y < height; ++y)
                {
                    const float* srcRow = viewSrc + y * width;
                    float* dst = dstRow + y * padWidth;
                    for (std::size_t x = 0; x < width; ++x)
                        dst[x] = Normalize(srcRow[x], options.normMean, options.normStd);
                }
            }

            const std::vector<int64_t> shape{static_cast<int64_t>(viewsInBatch), 1,
                                             static_cast<int64_t>(padHeight),
                                             static_cast<int64_t>(padWidth)};
            // 使用 CPU MemoryInfo：Zero-copy 包裹 runInput 缓冲，调用方保证其存活至 Run 结束。
            Ort::Value inputTensor = Ort::Value::CreateTensor<float>(
                Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault),
                runInput.data(), runInput.size(),
                shape.data(), shape.size());

            std::vector<Ort::Value> outputTensors = session.Run(
                Ort::RunOptions{nullptr},
                inputNames.data(), &inputTensor, 1,
                outputNames.data(), 1);

            if (outputTensors.empty() ||
                outputTensors[0].GetTensorTypeAndShapeInfo().GetTensorType() !=
                    ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
            {
                SetError(errorMessage, "unexpected empty/invalid model output.");
                return nullptr;
            }

            const std::vector<int64_t> outShape =
                outputTensors[0].GetTensorTypeAndShapeInfo().GetShape();
            if (outShape.size() == 4 && outShape[0] == static_cast<int64_t>(viewsInBatch) &&
                outShape[1] == 1 && outShape[2] == static_cast<int64_t>(padHeight) &&
                outShape[3] == static_cast<int64_t>(padWidth))
            {
                const float* outData = outputTensors[0].GetTensorData<float>();
                std::memcpy(runOutput.data(), outData, runOutput.size() * sizeof(float));
            }
            else
            {
                SetError(errorMessage,
                         "model output shape does not match input; export with matching "
                         "dynamic axes or padToMultiple=0 and fixed-size maps.");
                return nullptr;
            }

            // 反归一化、裁剪、写回。
            for (std::size_t v = 0; v < viewsInBatch; ++v)
            {
                const std::size_t z = viewOffset + v;
                std::vector<float> viewResult(width * height);
                const float* srcRowBase = runOutput.data() + v * padHeight * padWidth;
                for (std::size_t y = 0; y < height; ++y)
                {
                    const float* srcRow = srcRowBase + y * padWidth;
                    float* dstRow = viewResult.data() + y * width;
                    for (std::size_t x = 0; x < width; ++x)
                        dstRow[x] = Denormalize(srcRow[x], options.normMean, options.normStd);
                }
                CopyBufferToView(output, z, height, width, outputBase, viewResult.data());
            }
            output->Modified();

            if (options.progress)
                options.progress(viewsInBatch + b * batchSize, numViews);
        }

        return output;
    }
    catch (const std::exception& e)
    {
        SetError(errorMessage, std::string("ONNX Runtime exception: ") + e.what());
        return nullptr;
    }
    catch (...)
    {
        SetError(errorMessage, "unknown ONNX Runtime exception.");
        return nullptr;
    }
}

#endif // HNUCT_USE_ONNXRUNTIME

} // namespace

bool DlTruncationCorrection::IsAvailable()
{
#ifdef HNUCT_USE_ONNXRUNTIME
    return true;
#else
    return false;
#endif
}

DlTruncationCorrection::ImageType::Pointer
DlTruncationCorrection::Apply(
    ImageType::Pointer input,
    const DlTruncationOptions& options,
    std::string* errorMessage)
{
    if (!ValidateInput(input, errorMessage))
        return nullptr;

    if (options.modelPath.empty())
    {
        SetError(errorMessage, "modelPath is empty.");
        return nullptr;
    }

#ifdef HNUCT_USE_ONNXRUNTIME
    return ApplyWithSession(input, options, errorMessage);
#else
    SetError(errorMessage,
             "this build has no ONNX Runtime support (set HNUCT_ONNXRUNTIME_ROOT and rebuild).");
    return nullptr;
#endif
}

} // namespace hnuct
