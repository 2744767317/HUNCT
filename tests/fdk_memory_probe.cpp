#include <QString>
#include "fdkpipeline.h"
#include "cudaimagetransfer.h"
#include "cudautils.h"
#include <windows.h>
#include <psapi.h>
#include <iostream>

static SIZE_T privateBytes()
{
    PROCESS_MEMORY_COUNTERS_EX memory{};
    GetProcessMemoryInfo(GetCurrentProcess(), reinterpret_cast<PROCESS_MEMORY_COUNTERS*>(&memory), sizeof(memory));
    return memory.PrivateUsage;
}

int main(int argc, char** argv)
{
    try {
        QString error;
        if (!HnuctCudaInitForCurrentThread(&error)) throw std::runtime_error(error.toStdString());
        if (argc == 1) {
            SIZE_T baseline = 0;
            for (int i = 0; i < 32; ++i) {
                {
                    auto host = hnuct::HostFloatImage::New();
                    hnuct::HostFloatImage::SizeType size{{2813, 2340, 16}};
                    host->SetRegions(size);
                    host->Allocate();
                    host->FillBuffer(static_cast<float>(i));
                    auto device = hnuct::ToDeviceImage(host);
                    if (device->GetPixelContainer() != host->GetPixelContainer())
                        throw std::runtime_error("Upload copied the host container");
                    host = nullptr;
                    device->GetCudaDataManager()->UpdateGPUBuffer();
                    auto result = hnuct::ToHostImage(device);
                    device = nullptr;
                    if (result->GetBufferPointer()[0] != i ||
                        result->GetBufferPointer()[size[0]*size[1]*size[2]-1] != i)
                        throw std::runtime_error("Transfer corrupted pixel values");
                }
                const auto bytes = privateBytes();
                if (i == 0) baseline = bytes;
                std::cout << "transfer=" << i << " privateMiB=" << bytes/1048576 << std::endl;
                if (bytes > baseline + 256ULL*1024*1024)
                    throw std::runtime_error("Repeated transfers retained more than 256 MiB");
            }
            return 0;
        }
        FdkPipeline::ProjectionFileParams files;
        files.directory = argv[1];
        files.extensions = {".mha"};
        FdkPipeline::ProjectionImageParams projections;
        projections.spacing[0] = projections.spacing[1] = 0.0498;
        projections.origin[0] = -70.0188;
        projections.origin[1] = -58.2411;
        projections.computeLineIntegral = true;
        projections.i0 = 14244;
        if (argc > 2) {
            files.fileNames=FdkPipeline::CollectProjectionFiles(files);
            files.fileNames.resize(16);
            for(int i=0;i<6;++i) {
                auto group=FdkPipeline::ReadProjections(files, projections);
                group=nullptr;
                std::cout << "read=" << i << " privateMiB=" << privateBytes()/1048576 << std::endl;
            }
            return 0;
        }
        auto geometry = FdkPipeline::LoadGeometryFromXml(
            "D:/hunct1/HNUCT/HNUCT/recon_hetao/hetao01/geometry.xml");
        FdkPipeline::VolumeParams volume;
        volume.size.Fill(768);
        volume.spacing.Fill(0.1);
        volume.origin[0]=-32.85; volume.origin[1]=-44.50; volume.origin[2]=-37.80;
        FdkPipeline::FdkParams params;
        params.hannCutFrequency=0.75;
        params.applyFieldOfViewMask=true;
        bool stop=false;
        params.shouldStop=[&] { return stop; };
        params.slabProgress=[&](std::size_t step, std::size_t) {
            std::cout << "step=" << step << " privateMiB=" << privateBytes()/1048576
                      << " gpuFreeMiB=" << HnuctCudaFreeMemoryBytes()/1048576 << std::endl;
            if (step == 46) stop=true;
        };
        try { FdkPipeline::RunCudaStreaming(files, projections, geometry, volume, params); }
        catch (const std::exception&) { if (!stop) throw; }
        return stop ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
}
