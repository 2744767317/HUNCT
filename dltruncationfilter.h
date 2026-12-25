#ifndef DLTRUNCATIONFILTER_H
#define DLTRUNCATIONFILTER_H

#include <functional>
#include <memory>
#include <string>

#include <itkImage.h>

/*
 * DlTruncationCorrection —— 深度学习截断投影补全（专利：DL-DCC-FDK 的核心模块）。
 *
 * 设计目的：
 * 1. 针对本系统 5×6 英寸小视场平板探测器导致的投影截断问题，
 *    用训练好的深度网络把视场外的线积分估计出来，把截断投影“补全”后
 *    再交给 RTK 的 FDK 重建，以减轻杯状伪影与条纹；
 * 2. 网络只负责逐角度二维推理，输出与输入同尺寸、同语义（线积分域），
 *    因此可以作为 FdkPipeline 读取投影之后、Parker/滤波反投影之前的一个
 *    可插拔环节，不改变后续 FDK 逻辑；
 * 3. 通过 ONNX Runtime 推理（CPU / CUDA 两种 EP），训练侧用 PyTorch 出 ONNX，
 *    程序侧不直接依赖 PyTorch。
 *
 * 前置约束：
 * - 网络输入约定为 [N,1,H,W] 的 float32 张量，H/W 与探测器有效像素一致，
 *   或允许动态尺寸（训练导出时把 H/W 设为 dynamic axes）；
 * - 网络输入输出均为“线积分（-ln(I/I0)）”归一化后的数值，
 *   归一化参数由 DlTruncationOptions::normMean / normStd 指定；
 * - 若训练侧固定了输入尺寸，请把 DlTruncationOptions::padToMultiple 设 0，
 *   再自带 resize 逻辑，或者在模型导出时显式固定。
 */
namespace hnuct
{

// 深度学习截断投影补全的配置。
struct DlTruncationOptions
{
    // ONNX 模型文件路径。
    std::string modelPath;

    // 模型输入/输出张量名。留空时自动取 ONNX 里的第 0 个输入/输出名。
    // 建议训练导出时固定命名为 "input" / "output"。
    std::string inputName = "input";
    std::string outputName = "output";

    // 线性归一化：normalized = (value - normMean) / normStd。
    // 模型输出反归一化：value = out * normStd + normMean。
    double normMean = 0.0;
    double normStd = 1.0;

    // 是否在 CUDA 上推理（需要 onnxruntime-gpu 包，且显存/驱动可用）。
    // 错误时 Apply() 会在 errorMessage 中给出原因，并返回空指针。
    bool useCuda = false;
    int cudaDeviceId = 0;

    // 每批处理的投影视角数量（>= 1）。角度越多吞吐越高，默认 8。
    std::size_t batchSize = 8;

    // 把 H/W 零填充到该值的整数倍（全卷积网络常见要求），最后自动裁剪回原尺寸。
    // 0 表示不填充。默认 8。
    std::size_t padToMultiple = 8;

    // 每完成一个 batch 回调一次（可以在 UI 层显示进度）。
    std::function<void(std::size_t current, std::size_t total)> progress;

    // 取消回调：返回 true 时中止。为空表示不可取消。
    std::function<bool()> shouldStop;
};

// 深度截断投影补全执行器（静态工具类，无状态）。
class DlTruncationCorrection
{
public:
    // 必须与 FdkPipeline::ImageType（itk::Image<float,3>）一致。
    // 维度 2 是投影视角方向，每一张二维切片是一帧探测器图像。
    using ImageType = itk::Image<float, 3>;

    // 当前构建是否编译了 ONNX Runtime（由 CMake 的 HNUCT_USE_ONNXRUNTIME 决定）。
    static bool IsAvailable();

    // 对三维投影堆栈逐角度执行网络补全，返回新的投影堆栈（与原图同尺寸、同元数据）。
    // 返回空指针时可通过 errorMessage 获取失败原因。
    static ImageType::Pointer Apply(
        ImageType::Pointer input,
        const DlTruncationOptions& options,
        std::string* errorMessage = nullptr);
};

} // namespace hnuct

#endif // DLTRUNCATIONFILTER_H
