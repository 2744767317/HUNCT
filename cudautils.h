#ifndef CUDAUTILS_H
#define CUDAUTILS_H

#include <cstddef>
#include <string>

class QString;

// 编译期是否启用了 RTK CUDA（与 CMake 中 RTK_USE_CUDA 宏一致）。
bool HnuctCudaCompiledIn();

// 在当前线程绑定 GPU 0 并创建/重置 CUDA 上下文（重建在 QThread 中运行时必须调用）。
bool HnuctCudaInitForCurrentThread(QString* errorMessage = nullptr);

// 检查 GPU 可用显存（std::string 版本供不含 Qt 的编译单元使用，避免 CUDA 与 Qt 头文件顺序冲突）。
bool HnuctCudaHasSufficientMemory(std::size_t requiredBytes, std::string* errorMessage = nullptr);

bool HnuctCudaHasSufficientMemory(std::size_t requiredBytes, QString* errorMessage);

// 返回当前 GPU 空闲显存字节数。CUDA 不可用时返回 0。
std::size_t HnuctCudaFreeMemoryBytes();

// 同步并重置设备 0 的主上下文；影响本进程该设备上的所有 CUDA 用户。
// 仅在独占重建且所有 CUDA 图像已销毁的边界调用，不能有其它并发 CUDA 任务。
void HnuctCudaResetDevice();

#endif // CUDAUTILS_H
