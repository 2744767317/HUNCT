# HNUCT - 工业微焦点锥束 CT 采集与重建软件

HNUCT 是面向工业微焦点锥束 CT 的 Windows x64 采集、重建和可视化程序。Qt 负责界面与任务调度，厂商 SDK 控制探测器和电机，ITK/RTK 执行 FDK/SART 重建，VTK 负责 MPR 与 3D 显示。

当前代码围绕工业微焦点 X 光源、平板探测器和多轴电动台开发，不是通用医学 CT 软件。仓库包含项目源码、获准公开的 SDK 头文件、配置示例和工程文档；厂商运行库、现场配置及实验数据需在本地另行准备。

## 功能概览

### 探测器与采集

- 探测器连接、断开、应用模式校验和校正位选择。
- 单帧采集：内部走连续流，丢弃 2 个预热帧，校验尺寸/payload/常量帧，失败最多重试 2 次，取得有效帧后自动停止。
- 普通连续采集：按指定帧数保存；可选择把 N 帧在后台平均后只保存 1 张 uint16 投影。
- 实时预览：只显示最新图像，不创建采集目录、不保存 MHA。
- 连续采集逐帧校验尺寸/payload，并检测 SDK 帧号跳变；保存队列满或链路异常会停止采集，不静默丢帧。
- 联动采集：Z 轴归零确认、整批只启动一次探测器连续流、逐角度绝对移动、连续 3 次到位确认、按帧率丢弃约 30 ms 过渡帧、每角度多帧平均后保存 1 张投影。
- 投影 MHA 保存前执行矩阵转置，因此落盘宽高与 SDK 回调宽高互换；重建页按 U/V 读取，不应再手工二次转置。

### 电机

- MCC6 六轴连接、绝对/相对移动、速度运动、停止、急停、暂停、恢复、回零。
- 联动采集前通过 `ensureAxisHomed()` 确认 Z 轴归零；Z 轴索零速度按现场零点方向取负。
- 连续 3 次状态轮询失败会主动断开连接，允许重新连接。

### X 光源

- 只负责选择/启动厂商光源控制程序，以及配置并连接厂商软件的 TCP 地址。
- 管电压、管电流、开关光和状态查看完全由厂商软件负责；HNUCT 不组装、不发送光源控制帧。

### 重建

- FDK：CPU 全量；CUDA 具备全量、体积 slab、投影分组、投影分组+slab 四种路径；非 Parker 的 CUDA FDK 默认走流式入口。
- SART/OS-SART：支持零体、CPU FDK、CUDA FDK 初始体，以及迭代内/迭代后 TV 正则。
- 原始强度可在重建线程中按固定空气 ROI 估计整批共享 `I0`，再统一取负对数；也支持固定 `I0`。
- 可选 Otsuka 截断校正参数、Hann 截止频率、Parker 短扫描和 FoV 掩膜。
- 可选 ONNX Runtime 深度学习截断补全接入点；当前未接入界面，也没有训练模型。

### 可视化与几何校正

- MHA/MHD/NII/NII.GZ 载入；对 MetaImage 的纯轴交换/翻转做无插值方向规范化。
- MPR 三切面、缩放、十字线、标签绘制、直方图和 3D 体绘制；窗宽窗位全程使用 `double`。
- 3D 默认使用 GPU 灰度体绘制，零背景保持透明，标签表面作为叠加层。
- 系统几何校正采用显式流程：导入 `proj_*.mha` → 生成/复用 RAW 缓存 → 启动厂商 `hdcbct_geo_correct.exe` → 生成 `geo.json`/`point.csv` → 用户点击“应用到重建”。

## 架构

| 模块 | 说明 | 关键文件 |
|---|---|---|
| 探测器控制 | iRay SDK 封装、回调采集、帧校验 | `detectorcontroller.*`, `detectorworker.*`, `detectorframepolicy.h`, `detector/` |
| 电机控制 | MCC6 六轴、归零、到位判定 | `motorcontroller.*`, `motorworker.*`, `motor/` |
| X 光源通信 | 启动厂商程序、TCP 连接 | `xraycontroller.*`, `xrayworker.*` |
| 采集保存 | 有界队列、MHA 转置、原子写盘 | `acquisitionsaveworker.*` |
| 逐角度平均 | uint16 帧转 float32 累加后输出 | `linkedaverageworker.*` |
| 图像重建 | FDK CPU/CUDA、SART、TV | `fdkpipeline.*`, `sartpipeline.*`, `reconworker.*` |
| 深度学习补全 | 可选 ONNX 推理接入点 | `dltruncationfilter.*` |
| 可视化 | MPR、3D、直方图、窗宽窗位 | `imageviewer.*`, `mprsliceview.*`, `mprvolumeview.*`, `histogramwidget.*` |
| 系统校正 | 厂商几何校正工具调用与结果转换 | `systemcorrectwidget.*`, `geo_correct/` |

线程模型：`DetectorWorker`、`MotorWorker`、`XRayWorker`、`AcquisitionSaveWorker`、`LinkedAverageWorker`、`ReconWorker` 各自运行在独立线程；`MainWindow` 只负责界面状态、参数校验和跨线程信号连接。

## 技术栈

- Qt 6.x（Widgets、SerialPort、Network）
- ITK 5.4 + RTK（`RTK_USE_CUDA`）
- VTK 9.5
- CUDA 12.8（可选，用于 FDK/SART 加速）
- Eigen3
- CMake + MSVC（当前验证环境为 Visual Studio 18 Community / MSVC 14.50）
- ONNX Runtime（可选，仅启用 DL 截断补全时需要）

## 目录结构

```text
HNUCT/
├── detector/                  # iRay SDK 头文件；x64 运行时需本地部署
├── motor/                     # MCC6 头文件、示例 XML；DLL/LIB 仅本地部署
├── geo_correct/               # 几何校正配置示例；厂商 EXE/DLL 需本地部署
├── tests/                     # 默认 CTest 与离线探针
├── scripts/                   # 构建、MHA 转 RAW、离屏渲染脚本
├── dltruncationfilter.*       # 可选 ONNX 截断补全
├── linkedaverageworker.*      # 联动/连续多帧平均
├── detectorframepolicy.h      # 采集用途枚举
├── acquisitionsaveworker.*    # 异步保存与 MHA 转置
├── fdkpipeline.*              # FDK CPU/CUDA/流式分块
├── sartpipeline.*             # SART/OS-SART/TV
├── reconworker.*              # 重建任务、输出、取消
├── imageviewer.*              # 体数据载入与方向规范化
├── mprsliceview.*             # 三切面
├── mprvolumeview.*            # 3D 体绘制
├── histogramwidget.*          # 直方图与窗宽窗位
├── systemcorrectwidget.*      # 几何校正页面
├── CMakeLists.txt
└── README.md
```

## 构建

### 前置依赖

| 依赖 | 当前验证版本 | 说明 |
|---|---|---|
| Qt | 6.11.0 msvc2022_64 | 需 Widgets、SerialPort、Network |
| ITK | 5.4（安装树） | 需启用 RTK、ITKImageIO |
| VTK | 9.5（安装树） | 核心渲染与 IO 模块 |
| CUDA | 12.8 | 可选；RTK CUDA 需要 |
| MSVC | Visual Studio 18 / MSVC 14.50 | NMake 或其他单配置生成器 |

### Debug 构建（当前推荐）

项目附带的 Windows 构建脚本面向维护者的 Visual Studio 18 环境，默认把构建文件放在本地 `recon_hetao/` 目录。其他环境可直接使用 CMake，并设置本机 Qt、ITK、VTK 安装根目录：

```powershell
cmake -S . -B build_debug -G "NMake Makefiles" `
  -DCMAKE_BUILD_TYPE=Debug `
  -DHNUCT_THIRD_PARTY_BUILD=Debug `
  -DHNUCT_QT_ROOT="C:/path/to/Qt/msvc2022_64" `
  -DHNUCT_ITK_ROOT="C:/path/to/ITK" `
  -DHNUCT_VTK_ROOT="C:/path/to/VTK" `
  -DBUILD_TESTING=ON
cmake --build build_debug --target HNUCT
ctest --test-dir build_debug --output-on-failure
```

也可以在匹配的维护者环境中运行：

```powershell
cmd /c scripts\build-test-debug.cmd
```

CMakeLists.txt 当前保留了维护者本机的依赖默认路径；在其他电脑上请显式传入上面的 `HNUCT_QT_ROOT`、`HNUCT_ITK_ROOT` 和 `HNUCT_VTK_ROOT`。

### Release 构建

Release 必须使用独立构建目录，并且以下两项必须同时为 `Release`：

```text
-DCMAKE_BUILD_TYPE=Release
-DHNUCT_THIRD_PARTY_BUILD=Release
```

Debug Qt/主程序与 Debug ITK/VTK、`/MDd` 不能和 Release 第三方库混用，否则可能出现 Qt 堆损坏、`QProcess` 卡死或访问冲突。完整配置和目录说明见 [项目架构与开发规范.md](项目架构与开发规范.md)。

### 可选 ONNX Runtime

```powershell
cmake -S . -B build_debug -G "NMake Makefiles" `
  -DCMAKE_BUILD_TYPE=Debug `
  -DHNUCT_THIRD_PARTY_BUILD=Debug `
  -DHNUCT_ONNXRUNTIME_ROOT="C:/path/to/onnxruntime-win-x64-gpu"
```

未提供路径时，`dltruncationfilter.*` 编译为 stub，FDK 在未配置 `dlTruncation` 时保持旧行为。GPU Execution Provider 的附属 DLL、CUDA/cuDNN 兼容性和真实模型推理仍需单独验证。

## 测试

```powershell
ctest --test-dir build_debug --output-on-failure
```

当前默认 CTest 只有：

- `detectorframepolicy_test`
- `linkedaverageworker_test`

`visualization_smoke_test` 和 `fdk_memory_probe` 是离线工具，不加入默认 CTest；前者读取大体数据并输出四视图截图，后者用于 CUDA 流式重建/内存观察。

## 关键数据约定

- **投影 MHA**：保存前转置，`DimSize` 写为 `height width`；读取时按 U/V 取宽高，不能再按 SDK 原始回调方向解释。
- **I0**：原始强度必须在重建时取负对数；空气 ROI 默认使用 `x=[0.88W,0.98W)`、`y=[0.05H,0.95H)`。输入已经是线积分时必须关闭负对数，禁止重复转换。
- **几何**：SID/SDD、U/V 偏置、面内角必须来自本批标定；厂商 JSON 的偏移不能手工直接填进 RTK，应通过矫正页“应用到重建”完成符号/方向转换。
- **输出体**：重建内部使用 X/Z/Y，落盘前置换为 X/Y/Z，并同步交换原点 Y/Z、重置方向矩阵；修改轴顺序时必须整体检查。

## 已知限制

- FDK 的 CUDA 路径失败后不会自动回退 CPU；只有 SART 仍使用 CUDA→CPU 回退。大体积 CUDA 失败会直接报错，需减小体积或释放显存/内存。
- 重建页含有面向特定数据集的默认参数；每批数据都必须核对几何、I0、体素网格和输出坐标，不能直接沿用其他批次的设置。
- 联动采集固定按 `360/N` 生成角度，只接受 360 的约数或整数倍，且界面只开放 X/Y/Z 逻辑轴；尚未支持任意起止角度和短扫描。
- 电机“到位”轮询和 `moveAndWait` 阻塞期间的同线程停止响应仍需现场实测；软件限位不等于设备硬限位。
- DL 截断补全目前只是可选推理接入点，没有接入界面、没有训练模型；批处理缓冲区仍有待修复的越界问题。
- 真实 18/36 fps、联动节拍、断电/断网重连、完整 768³ 重建质量和 CUDA 各路径数值一致性仍未完成验收。

## 本地依赖与数据

仓库不包含厂商 DLL/EXE/LIB、许可证文件、设备数据库、现场配置、扫描数据或重建结果。部署前需从授权安装包获取所需运行库。文件边界和检查方法见[本地依赖与数据管理](本地依赖与数据管理.md)。
