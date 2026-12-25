#ifndef RECONLIMITS_H
#define RECONLIMITS_H

namespace ReconLimits
{
// FDK 圆轨迹重建至少需要 2 个投影视角。
constexpr int MinFdkProjections = 2;

// RTK CUDA FDK 在投影数过少时易触发 GPU 非法访问；建议不少于 16 张。
constexpr int MinCudaProjections = 16;

// 与 FdkParams::projectionSubsetSize 默认值一致，子集大小不得超过投影总数。
constexpr unsigned int DefaultProjectionSubsetSize = 16;
}

#endif // RECONLIMITS_H
