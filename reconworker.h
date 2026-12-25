#pragma once

#include <QObject>
#include <QString>
#include <QAtomicInt>

#include <functional>

#include "fdkpipeline.h"
#include "sartpipeline.h"

/*
 * 重建工作对象。
 *
 * MainWindow 在 UI 线程里收集界面参数并组装 Task，然后把 ReconWorker 移入独立
 * QThread。真正耗时的 RTK / ITK 滤波器流水线都在 process() 中执行，避免界面卡死。
 *
 * 线程模型：
 * - 外部只通过信号/槽启动、汇报进度和结束；
 * - requestStop() 只设置原子停止标志，耗时流程在关键阶段主动检查；
 * - 不在这里直接访问 UI 控件，避免跨线程操作 QWidget。
 */
class ReconWorker : public QObject
{
    Q_OBJECT

public:
    enum class Algorithm
    {
        FDK,
        SART
    };
    Q_ENUM(Algorithm)

    struct Task
    {
        /*
         * 选择重建算法以及是否走 CUDA 后端。
         * useCuda 只有在编译期启用 RTK_USE_CUDA 且运行环境具备 CUDA 时才有意义。
         */
        Algorithm algorithm = Algorithm::FDK;
        bool useCuda = false;

        /*
         * 输入投影目录和输出体数据路径。
         * projectionDirectory 通常指向一次采集生成的 .mha 投影序列目录；
         * outputFilePath 是最终重建体数据的落盘文件。
         */
        QString projectionDirectory;
        QString outputFilePath;

        /*
         * 扫描投影目录时接受的文件扩展名。
         * 默认只读 .mha，后续若支持 tif/raw 等格式，可在 UI 侧扩展这里。
         */
        QStringList extensions{".mha"};

        /*
         * 读投影图像时附带的元数据，例如 spacing / origin / direction。
         * 这些值会进入 ITK ImageFileReader，决定投影图像在物理空间中的解释方式。
         */
        FdkPipeline::ProjectionImageParams projectionImageParams{};

        /*
         * 扫描几何参数。
         * UI 根据 SID、SDD、起止角度、投影数量等信息拼装 views；
         * pipeline 会据此构造 RTK ThreeDCircularProjectionGeometry。
         */
        FdkPipeline::GeometryParams geometryParams{};

        /*
         * 输出体数据网格参数。
         * size/spacing/origin 决定重建体素数量、物理分辨率和坐标原点。
         */
        FdkPipeline::VolumeParams volumeParams{};

        /*
         * FDK 解析重建参数。
         * 包含 Hann 截止频率、短扫描 Parker 加权等只影响 FDK 的选项。
         */
        FdkPipeline::FdkParams fdkParams{};

        /*
         * SART 初始化、迭代与 TV 正则化参数。
         * 三组参数拆开保存，是为了分别对应初始化体、迭代重建和 TV 去噪步骤。
         */
        SartPipeline::InitializationParams initParams{};
        SartPipeline::SartParams sartParams{};
        SartPipeline::TvParams tvParams{};
    };

    explicit ReconWorker(const Task& task, QObject* parent = nullptr);
    ~ReconWorker() override = default;

public slots:
    void process();

    /* 协作式停止：这里只写一个原子标志位，不直接强杀线程。 */
    void requestStop();

signals:
    void started();
    void progress(QString message);
    void finished(QString outputFilePath);
    void failed(QString errorMessage);
    void canceled(QString message);

private:
    using ImageType = FdkPipeline::ImageType;
#ifdef RTK_USE_CUDA
    using CudaImageType = FdkPipeline::CudaImageType;
#endif

    /*
     * 进入耗时滤波器前，先做一轮便宜但关键的参数检查。
     * 例如输入目录为空、输出路径为空、投影数量与角度数量不匹配时，提前失败。
     */
    void validateTask() const;
    bool stopRequested() const;

    /*
     * 把 Qt 风格的文件参数转换成 pipeline 使用的 STL 风格参数。
     * 这里集中处理 QString/QStringList 到 std::string/std::vector 的边界转换。
     */
    FdkPipeline::ProjectionFileParams buildProjectionFileParams() const;

    /*
     * 基于 Task 中的 views 构造 RTK 几何对象。
     * FDK 和 SART 共享同一套几何构造，减少两个算法之间的参数漂移风险。
     */
    FdkPipeline::GeometryType::Pointer buildGeometry() const;

    /*
     * 输出前做一次轴置换，保证落盘坐标顺序与项目其余模块约定一致。
     * 这一步会影响后续 MPR 显示方向，因此不要只按视觉结果随意调整。
     */
    static void writeImage(ImageType::Pointer image, const QString& outputFilePath);

    ImageType::Pointer runFdkCpu();
#ifdef RTK_USE_CUDA
    ImageType::Pointer runFdkCuda();
#endif

    ImageType::Pointer runSartCpu();
#ifdef RTK_USE_CUDA
    ImageType::Pointer runSartCuda();
#endif

    ImageType::Pointer runWithCudaFallback(
        const std::function<ImageType::Pointer()>& cpuFn,
        const std::function<ImageType::Pointer()>& cudaFn);

private:
    Task m_task;
    QAtomicInt m_stopRequested{0};
};
