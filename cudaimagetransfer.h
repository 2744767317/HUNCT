#pragma once

#include <itkImage.h>
#include <itkCudaImage.h>
#include <stdexcept>

namespace hnuct {
using HostFloatImage = itk::Image<float, 3>;
using DeviceFloatImage = itk::CudaImage<float, 3>;

// float 类型相同，直接共享引用计数像素容器，避免 Cast 再分配整组主机数组。
// CUDA 管理器仍保留自己的设备缓冲；调用方不得同时修改共享的主机图像。
inline DeviceFloatImage::Pointer ToDeviceImage(HostFloatImage* input)
{
    if (!input) throw std::invalid_argument("ToDeviceImage: null image");
    auto output = DeviceFloatImage::New();
    output->CopyInformation(input);
    output->SetRegions(input->GetBufferedRegion());
    output->SetPixelContainer(input->GetPixelContainer());
    return output;
}

// 先同步设备结果到其主机缓冲，再由普通 Image 接管共享容器。
// 返回值不保留 CUDA 图像或滤波器，设备对象销毁后主机结果仍有效。
inline HostFloatImage::Pointer ToHostImage(DeviceFloatImage* input)
{
    if (!input) throw std::invalid_argument("ToHostImage: null image");
    input->GetCudaDataManager()->UpdateCPUBuffer();
    auto output = HostFloatImage::New();
    output->CopyInformation(input);
    output->SetRegions(input->GetBufferedRegion());
    output->SetPixelContainer(input->GetPixelContainer());
    return output;
}
}
