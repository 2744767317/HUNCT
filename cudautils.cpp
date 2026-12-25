#include "cudautils.h"

#include <QString>

#ifdef RTK_USE_CUDA
#include <cuda_runtime.h>
#endif

namespace
{
QString formatBytes(std::size_t bytes)
{
    if (bytes >= 1024ULL * 1024ULL * 1024ULL)
        return QStringLiteral("%1 GiB").arg(bytes / (1024.0 * 1024.0 * 1024.0), 0, 'f', 2);
    if (bytes >= 1024ULL * 1024ULL)
        return QStringLiteral("%1 MiB").arg(bytes / (1024.0 * 1024.0), 0, 'f', 1);
    return QStringLiteral("%1 KiB").arg(bytes / 1024.0, 0, 'f', 0);
}
}

bool HnuctCudaCompiledIn()
{
#ifdef RTK_USE_CUDA
    return true;
#else
    return false;
#endif
}

bool HnuctCudaInitForCurrentThread(QString* errorMessage)
{
#ifdef RTK_USE_CUDA
    cudaGetLastError();

    cudaError_t err = cudaSuccess;
    int deviceCount = 0;
    err = cudaGetDeviceCount(&deviceCount);
    if (err != cudaSuccess)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("cudaGetDeviceCount failed: %1")
                                .arg(cudaGetErrorString(err));
        }
        return false;
    }
    if (deviceCount <= 0)
    {
        if (errorMessage)
            *errorMessage = QStringLiteral("No CUDA device found.");
        return false;
    }

    err = cudaSetDevice(0);
    if (err != cudaSuccess)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("cudaSetDevice(0) failed: %1")
                                .arg(cudaGetErrorString(err));
        }
        return false;
    }

    err = cudaFree(0);
    if (err != cudaSuccess && err != cudaErrorCudartUnloading)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("CUDA context init failed: %1")
                                .arg(cudaGetErrorString(err));
        }
        return false;
    }

    err = cudaDeviceSynchronize();
    if (err != cudaSuccess)
    {
        if (errorMessage)
        {
            *errorMessage = QStringLiteral("cudaDeviceSynchronize failed: %1")
                                .arg(cudaGetErrorString(err));
        }
        return false;
    }

    return true;
#else
    if (errorMessage)
        *errorMessage = QStringLiteral("CUDA support was not enabled at compile time.");
    return false;
#endif
}

bool HnuctCudaHasSufficientMemory(std::size_t requiredBytes, std::string* errorMessage)
{
#ifdef RTK_USE_CUDA
    std::size_t freeBytes = 0;
    std::size_t totalBytes = 0;
    const cudaError_t err = cudaMemGetInfo(&freeBytes, &totalBytes);
    if (err != cudaSuccess)
    {
        if (errorMessage)
        {
            *errorMessage = std::string("cudaMemGetInfo failed: ") + cudaGetErrorString(err);
        }
        return false;
    }

    if (freeBytes >= requiredBytes)
        return true;

    if (errorMessage)
    {
        *errorMessage =
            "GPU insufficient memory: need about " + formatBytes(requiredBytes).toStdString() +
            ", free " + formatBytes(freeBytes).toStdString() + ", total " +
            formatBytes(totalBytes).toStdString() +
            ". Close GPU-intensive applications and retry with a smaller CUDA volume slab.";
    }
    return false;
#else
    if (errorMessage)
        *errorMessage = "CUDA support was not enabled at compile time.";
    return false;
#endif
}

bool HnuctCudaHasSufficientMemory(std::size_t requiredBytes, QString* errorMessage)
{
    std::string err;
    const bool ok = HnuctCudaHasSufficientMemory(requiredBytes, errorMessage ? &err : nullptr);
    if (!ok && errorMessage)
        *errorMessage = QString::fromStdString(err);
    return ok;
}

std::size_t HnuctCudaFreeMemoryBytes()
{
#ifdef RTK_USE_CUDA
    std::size_t freeBytes = 0;
    std::size_t totalBytes = 0;
    const cudaError_t err = cudaMemGetInfo(&freeBytes, &totalBytes);
    if (err != cudaSuccess)
        return 0;
    return freeBytes;
#else
    return 0;
#endif
}

void HnuctCudaResetDevice()
{
#ifdef RTK_USE_CUDA
    /*
     * 强制同步并销毁本进程设备 0 的 CUDA 主上下文，释放该上下文占用的所有 GPU 内存
     *（包括 ITK/RTK CudaImage 数据管理器保留在 CUDA 内存池中的缓存）。
     * 这是重建任务退出前的清理操作；后续 CUDA 调用会自动重新创建上下文。
     */
    cudaSetDevice(0);
    cudaDeviceSynchronize();
    cudaDeviceReset();
#endif
}
