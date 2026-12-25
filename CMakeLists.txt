
cmake_minimum_required(VERSION 3.16)
project(HNUCT VERSION 0.1 LANGUAGES CXX)

if(MSVC)
    cmake_policy(SET CMP0091 NEW)
endif()

# -------------------------
# Qt 自动代码生成开关
# AUTOUIC  : 让 .ui 自动生成界面代码
# AUTOMOC  : 让包含 Q_OBJECT 的类自动生成 moc 文件
# AUTORCC  : 如果后续加入 .qrc，可自动处理资源
# -------------------------
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

# 统一使用 C++17。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# -------------------------
# 电机控制库
# 这是厂商提供的现成 DLL/导入库，不参与本项目源码编译，
# 这里只把它声明成“导入目标”，后续直接链接即可。
# -------------------------
set(MOTOR_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/motor)
add_library(MCC6DLL SHARED IMPORTED)
set_target_properties(MCC6DLL PROPERTIES
    IMPORTED_IMPLIB "${MOTOR_ROOT}/MCC6DLL_x64_Release.lib"
    IMPORTED_LOCATION "${MOTOR_ROOT}/MCC6DLL_x64_Release.dll"
)

# -------------------------
# 探测器 SDK 运行目录
# post-build 阶段会把这里的整套 DLL 拷贝到可执行文件旁边。
# -------------------------
set(IRAY_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/detector)
set(IRAY_BIN_DIR ${IRAY_ROOT}/x64)

# -------------------------
# 系统矫正辅助工具目录
# 源目录只保存厂商 EXE/DLL。构建时仅把这两个运行文件复制到 HNUCT.exe 同级，
# 配置和结果由程序按任务目录生成，禁止把现场 JSON 复制进运行目录。
# -------------------------
set(HNUCT_GEO_CORRECT_DIR
    "${CMAKE_CURRENT_SOURCE_DIR}/geo_correct"
    CACHE PATH "系统矫正工具目录 geo_correct")

# -------------------------
# 第三方依赖路径
# 这些默认值对应当前开发机环境，但都做成 CACHE PATH，
# 这样在 Qt Creator / CMake GUI / 命令行里都可以直接覆盖，
# 不需要每次手改 CMakeLists.txt。
#
# HNUCT_THIRD_PARTY_BUILD 必须与所选 ITK/VTK 安装树一致，否则 MSVC 下会出现 LNK2038：
# - Debug：install_debug + /MDd（与 Qt Creator「Debug」一致）
# - Release：install_release + /MD
# 使用「Visual Studio 多配置」生成器时，若同一构建目录要在 Config 间切换，
# 请保持本项与 ITK/VTK 匹配，或为 Debug / Release 各用单独构建目录。
# -------------------------
set(_HNUCT_DEFAULT_QT_ROOT "D:/qt/6.11.0/msvc2022_64")
set(_HNUCT_DEFAULT_ITK_ROOT "D:/hunct1/ITK")
set(_HNUCT_DEFAULT_VTK_ROOT "D:/hunct1/VTK")

set(HNUCT_QT_ROOT
    "${_HNUCT_DEFAULT_QT_ROOT}"
    CACHE PATH "Qt 安装根目录（应包含 lib/cmake/Qt6）")
set(HNUCT_ITK_ROOT
    "${_HNUCT_DEFAULT_ITK_ROOT}"
    CACHE PATH "ITK 安装根目录（其下应有 install_debug 与/或 install_release）")
set(HNUCT_VTK_ROOT
    "${_HNUCT_DEFAULT_VTK_ROOT}"
    CACHE PATH "VTK 安装根目录")
set(HNUCT_THIRD_PARTY_BUILD
    "Debug"
    CACHE STRING "ITK/VTK：Debug→install_debug(/MDd)，Release→install_release(/MD)")
set_property(CACHE HNUCT_THIRD_PARTY_BUILD PROPERTY STRINGS Debug Release)

# NMake 等单配置生成器会按 CMAKE_BUILD_TYPE 选择 Qt 的 Debug/Release 库。
# 若它与 ITK/VTK 及 MSVC 运行库配置不一致，QProcess 等跨 DLL 对象可能在运行时
# 出现堆损坏、卡死或 Qt6Core 访问冲突，因此配置阶段直接拒绝这种组合。
if(CMAKE_BUILD_TYPE AND
   NOT CMAKE_BUILD_TYPE STREQUAL HNUCT_THIRD_PARTY_BUILD)
    message(FATAL_ERROR
        "HNUCT build mismatch: CMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}, "
        "HNUCT_THIRD_PARTY_BUILD=${HNUCT_THIRD_PARTY_BUILD}. "
        "Qt, ITK/VTK and the MSVC runtime must all use the same Debug/Release configuration.")
endif()

if(HNUCT_THIRD_PARTY_BUILD STREQUAL "Debug")
    set(_HNUCT_ITK_VTK_INST "install_debug")
else()
    set(_HNUCT_ITK_VTK_INST "install_release")
endif()

# Clear CMake Configuration 后旧缓存路径（如 D:/Clib/ITK）可能仍残留；路径无效时自动恢复为默认值。
if(NOT EXISTS "${HNUCT_ITK_ROOT}/${_HNUCT_ITK_VTK_INST}/lib/cmake/ITK-5.4/ITKConfig.cmake")
    set(HNUCT_ITK_ROOT "${_HNUCT_DEFAULT_ITK_ROOT}" CACHE PATH
        "ITK 安装根目录（其下应有 install_debug 与/或 install_release）" FORCE)
    message(STATUS "HNUCT: reset HNUCT_ITK_ROOT -> ${HNUCT_ITK_ROOT}")
endif()
if(NOT EXISTS "${HNUCT_VTK_ROOT}/${_HNUCT_ITK_VTK_INST}/lib/cmake/VTK-9.5/vtk-config.cmake")
    set(HNUCT_VTK_ROOT "${_HNUCT_DEFAULT_VTK_ROOT}" CACHE PATH
        "VTK 安装根目录" FORCE)
    message(STATUS "HNUCT: reset HNUCT_VTK_ROOT -> ${HNUCT_VTK_ROOT}")
endif()
if(NOT EXISTS "${HNUCT_QT_ROOT}/lib/cmake/Qt6/Qt6Config.cmake")
    set(HNUCT_QT_ROOT "${_HNUCT_DEFAULT_QT_ROOT}" CACHE PATH
        "Qt 安装根目录（应包含 lib/cmake/Qt6）" FORCE)
    message(STATUS "HNUCT: reset HNUCT_QT_ROOT -> ${HNUCT_QT_ROOT}")
endif()

set(ITK_DIR
    "${HNUCT_ITK_ROOT}/${_HNUCT_ITK_VTK_INST}/lib/cmake/ITK-5.4"
    CACHE PATH "ITKConfig.cmake 所在目录" FORCE)
set(HNUCT_ITK_MODULES_DIR
    "${HNUCT_ITK_ROOT}/${_HNUCT_ITK_VTK_INST}/lib/cmake/ITK-5.4/Modules"
    CACHE PATH "ITK 捆绑模块的 CMake 目录（如 Eigen3），用于补充 CMAKE_PREFIX_PATH" FORCE)
set(VTK_DIR
    "${HNUCT_VTK_ROOT}/${_HNUCT_ITK_VTK_INST}/lib/cmake/VTK-9.5"
    CACHE PATH "vtk-config.cmake 所在目录" FORCE)

# Eigen3：ITK 模块会 find_package(Eigen3)；显式指向 ITK 安装树中的配置（与 CMAKE_PREFIX_PATH 二选一即可，双设更稳）。
set(Eigen3_DIR
    "${HNUCT_ITK_MODULES_DIR}"
    CACHE PATH "Eigen3Config.cmake（ITK install 的 Modules）" FORCE)

if(MSVC)
    if(HNUCT_THIRD_PARTY_BUILD STREQUAL "Debug")
        set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreadedDebugDLL" CACHE STRING "" FORCE)
    else()
        set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreadedDLL" CACHE STRING "" FORCE)
    endif()
endif()

set(_HNUCT_DEFAULT_CUDA_INCLUDE_DIR
    "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/v12.8/include")
set(HNUCT_CUDA_INCLUDE_DIR
    "${_HNUCT_DEFAULT_CUDA_INCLUDE_DIR}"
    CACHE PATH "当 CudaCommon 目标存在时，强制使用的 CUDA include 目录")
if(NOT EXISTS "${HNUCT_CUDA_INCLUDE_DIR}")
    foreach(_cuda_ver IN ITEMS v12.8 v13.0 v13.1 v13.2)
        set(_cuda_candidate
            "C:/Program Files/NVIDIA GPU Computing Toolkit/CUDA/${_cuda_ver}/include")
        if(EXISTS "${_cuda_candidate}")
            set(HNUCT_CUDA_INCLUDE_DIR "${_cuda_candidate}" CACHE PATH
                "当 CudaCommon 目标存在时，强制使用的 CUDA include 目录" FORCE)
            message(STATUS "HNUCT: reset HNUCT_CUDA_INCLUDE_DIR -> ${HNUCT_CUDA_INCLUDE_DIR}")
            break()
        endif()
    endforeach()
endif()

# -------------------------
# ONNX Runtime（可选）
# 深度学习截断投影补全（dltruncationfilter）依赖 ONNX Runtime 推理库。
# 指定 onnxruntime 安装根目录（应包含 include/onnxruntime_cxx_api.h、
# lib/onnxruntime.lib、lib/onnxruntime.dll；下载 Microsoft 官方
# onnxruntime-win-x64-gpu 包解压即可）。
# 留空时编译的程序不含深度学习功能，FdkPipeline::dlTruncation 会被拒绝并给出明确提示。
# -------------------------
set(HNUCT_ONNXRUNTIME_ROOT
    ""
    CACHE PATH "ONNX Runtime 安装根目录（可留空以禁用深度学习截断补全）")

set(HNUCT_HAVE_ONNXRUNTIME OFF)
if(NOT HNUCT_ONNXRUNTIME_ROOT STREQUAL "")
    if(EXISTS "${HNUCT_ONNXRUNTIME_ROOT}/include/onnxruntime_cxx_api.h")
        find_library(HNUCT_ONNXRUNTIME_LIBRARY
            NAMES onnxruntime
            HINTS "${HNUCT_ONNXRUNTIME_ROOT}"
            PATH_SUFFIXES lib lib/release)
        if(HNUCT_ONNXRUNTIME_LIBRARY)
            set(HNUCT_HAVE_ONNXRUNTIME ON)
        endif()
    endif()
endif()
if(HNUCT_HAVE_ONNXRUNTIME)
    message(STATUS "HNUCT: ONNX Runtime enabled (${HNUCT_ONNXRUNTIME_LIBRARY})")
elseif(NOT HNUCT_ONNXRUNTIME_ROOT STREQUAL "")
    message(WARNING "HNUCT: HNUCT_ONNXRUNTIME_ROOT set but onnxruntime was not found; DL truncation correction disabled.")
endif()

list(PREPEND CMAKE_PREFIX_PATH
    "${HNUCT_QT_ROOT}"
    "${HNUCT_ITK_MODULES_DIR}"
    "${VTK_DIR}")

# -------------------------
# 查找 Qt / ITK / VTK
# Qt 既兼容 Qt6 也兼容 Qt5，但当前工程实际主要按 Qt6 路径开发。
# ITK 这里显式要求 RTK 与 ImageIO，是本项目重建链路的核心依赖。
# -------------------------
find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Widgets SerialPort Network)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Widgets SerialPort Network)

include(CTest)
if(BUILD_TESTING)
    add_executable(detectorframepolicy_test tests/detectorframepolicy_test.cpp)
    target_include_directories(detectorframepolicy_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    add_test(NAME detectorframepolicy_test COMMAND detectorframepolicy_test)

    add_executable(linkedaverageworker_test
        tests/linkedaverageworker_test.cpp
        linkedaverageworker.h linkedaverageworker.cpp)
    target_include_directories(linkedaverageworker_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(linkedaverageworker_test PRIVATE Qt${QT_VERSION_MAJOR}::Core)
    add_test(NAME linkedaverageworker_test COMMAND linkedaverageworker_test)
endif()

find_package(ITK REQUIRED COMPONENTS RTK ITKImageIO)
include(${ITK_USE_FILE})

find_package(VTK REQUIRED COMPONENTS
    vtkCommonCore
    vtkCommonDataModel
    vtkIOImage
    vtkImagingCore
    vtkFiltersCore
    vtkFiltersSources
    vtkRenderingCore
    vtkRenderingOpenGL2
    vtkRenderingVolumeOpenGL2
    vtkInteractionStyle
    vtkRenderingFreeType
)
include(${VTK_USE_FILE})

if(BUILD_TESTING)
    # 只读可视化冒烟工具：载入指定体数据、校验自动窗宽并保存四视图截图。
    # 不加入默认 ctest，避免普通测试无意加载数 GiB 的现场重建文件。
    add_executable(visualization_smoke_test
        tests/visualization_smoke_test.cpp
        imageviewer.h imageviewer.cpp
        visualizationtypes.h
        mprsliceview.h mprsliceview.cpp
        mprvolumeview.h mprvolumeview.cpp)
    target_include_directories(visualization_smoke_test PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_link_libraries(visualization_smoke_test PRIVATE
        Qt${QT_VERSION_MAJOR}::Widgets
        ${VTK_LIBRARIES})
    vtk_module_autoinit(
        TARGETS visualization_smoke_test
        MODULES ${VTK_LIBRARIES})
    if(MSVC)
        if(HNUCT_THIRD_PARTY_BUILD STREQUAL "Debug")
            set_property(TARGET visualization_smoke_test PROPERTY
                MSVC_RUNTIME_LIBRARY "MultiThreadedDebugDLL")
        else()
            set_property(TARGET visualization_smoke_test PROPERTY
                MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
        endif()
    endif()
endif()

# 某些 RTK / ITK 组合下会导出 CudaCommon 目标。
# 如果该目标存在，则把头文件路径显式改到当前机器使用的 CUDA 版本，
# 避免被旧版本 CUDA 路径污染。
if(TARGET CudaCommon)
    set_target_properties(CudaCommon PROPERTIES
        INTERFACE_INCLUDE_DIRECTORIES "${HNUCT_CUDA_INCLUDE_DIR}"
    )
endif()

find_package(CUDAToolkit QUIET)

if(BUILD_TESTING AND TARGET CudaCommon)
    # 离线重建探针，不连接任何设备；按命令行显式运行。
    add_executable(fdk_memory_probe tests/fdk_memory_probe.cpp
        fdkpipeline.cpp cudautils.cpp dltruncationfilter.cpp
        itkioregistry.cpp nativefilepath.cpp)
    target_include_directories(fdk_memory_probe PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
    target_compile_definitions(fdk_memory_probe PRIVATE RTK_USE_CUDA NOMINMAX)
    target_link_libraries(fdk_memory_probe PRIVATE ${ITK_LIBRARIES} CudaCommon Qt6::Core psapi)
endif()

# 主界面相关源码单独列出来，方便后续继续拆分模块。
set(PROJECT_SOURCES
        main.cpp
        nativefilepath.h nativefilepath.cpp
        itkioregistry.h itkioregistry.cpp
        cudautils.h cudautils.cpp
        mhaheader.h mhaheader.cpp
        reconlimits.h
        dltruncationfilter.h dltruncationfilter.cpp
        mainwindow.cpp
        mainwindow.h
        mainwindow.ui
)

# -------------------------
# 主可执行程序
# 当前项目是单 EXE 架构，设备控制、采集、重建和可视化都编译进同一程序。
# -------------------------
if(${QT_VERSION_MAJOR} GREATER_EQUAL 6)
    qt_add_executable(HNUCT
        MANUAL_FINALIZATION
        ${PROJECT_SOURCES}
        logger.h logger.cpp
        xraycontroller.h xraycontroller.cpp
        xrayworker.h xrayworker.cpp
        detector/IRayAttrDef.h detector/IRayCmdDef.h detector/IRayCommon.h detector/IRayDetFinder.h detector/IRayEnumDef.h detector/IRayErrDef.h detector/IRayEventDef.h detector/IRayFpdSys.h detector/IRayFpdSysEx.h detector/IRayImage.h detector/IRayInclude.h detector/IRayVariant.h
        detector.cpp detector.h
        winevent.cpp winevent.h
        detector/Util.h
        detectorcontroller.cpp detectorcontroller.h detectorworker.cpp detectorworker.h
        acquisitionsaveworker.h acquisitionsaveworker.cpp
        linkedaverageworker.h linkedaverageworker.cpp
        fdkpipeline.h fdkpipeline.cpp
        motorcontroller.h motorcontroller.cpp
        motorworker.h motorworker.cpp
        motor/MCC6DLL.h
        sartpipeline.h sartpipeline.cpp
        workdirmanager.h workdirmanager.cpp
        reconworker.h reconworker.cpp
        imageviewer.h imageviewer.cpp
        histogramwidget.h histogramwidget.cpp
        systemcorrectwidget.h systemcorrectwidget.cpp
        visualizationtypes.h
        mprsliceview.h mprsliceview.cpp
        mprvolumeview.h mprvolumeview.cpp
        cudautils.h cudautils.cpp
        itkioregistry.h itkioregistry.cpp
        mhaheader.h mhaheader.cpp
        nativefilepath.h nativefilepath.cpp
    )
# Define target properties for Android with Qt 6 as:
#    set_property(TARGET HNUCT APPEND PROPERTY QT_ANDROID_PACKAGE_SOURCE_DIR
#                 ${CMAKE_CURRENT_SOURCE_DIR}/android)
# For more information, see https://doc.qt.io/qt-6/qt-add-executable.html#target-creation
else()
    if(ANDROID)
        add_library(HNUCT SHARED
            ${PROJECT_SOURCES}
        )
# Define properties for Android with Qt 5 after find_package() calls as:
#    set(ANDROID_PACKAGE_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/android")
    else()
        add_executable(HNUCT
            ${PROJECT_SOURCES}
        )
    endif()
endif()

# NMake + 中文 MSVC 的 /showIncludes 输出在部分 CMake 版本中可能无法被正确解析。
# MainWindow 的完整对象直接在 main.cpp 栈上创建；若类布局变化而 main.cpp.obj 未重编，
# 退出时会触发 RTC "stack around variable 'w' was corrupted"。显式记录这个关键依赖，
# 保证主窗口头文件更新后入口对象一定同步重编。
set_property(SOURCE main.cpp APPEND PROPERTY OBJECT_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/mainwindow.h")

target_link_libraries(HNUCT PRIVATE
    Qt${QT_VERSION_MAJOR}::Widgets
    Qt${QT_VERSION_MAJOR}::SerialPort
    Qt${QT_VERSION_MAJOR}::Network
    MCC6DLL
    ${ITK_LIBRARIES}
    ${VTK_LIBRARIES}
)

if(TARGET CudaCommon)
    target_link_libraries(HNUCT PRIVATE CudaCommon)
endif()
if(TARGET RTK)
    target_link_libraries(HNUCT PRIVATE RTK)
endif()
if(CUDAToolkit_FOUND)
    target_link_libraries(HNUCT PRIVATE CUDA::cudart)
endif()

# 深度学习截断投影补全（可选）：找到后向 HNUCT 传递宏并链接 ONNX Runtime。
if(HNUCT_HAVE_ONNXRUNTIME)
    target_include_directories(HNUCT PRIVATE "${HNUCT_ONNXRUNTIME_ROOT}/include")
    target_compile_definitions(HNUCT PRIVATE HNUCT_USE_ONNXRUNTIME=1)
    target_link_libraries(HNUCT PRIVATE "${HNUCT_ONNXRUNTIME_LIBRARY}")
endif()

# find_package(ITK COMPONENTS RTK) 会加载 RTK.cmake 并设置 RTK_USE_CUDA；
# 必须向 HNUCT 传递该宏，否则 #ifdef RTK_USE_CUDA 恒为假，运行时会误报“未启用 CUDA”。
if(RTK_USE_CUDA OR TARGET CudaCommon)
    target_compile_definitions(HNUCT PRIVATE RTK_USE_CUDA)
    message(STATUS "HNUCT: RTK_USE_CUDA enabled for CUDA reconstruction")
else()
    message(STATUS "HNUCT: RTK_USE_CUDA disabled (CPU-only reconstruction)")
endif()

vtk_module_autoinit(
    TARGETS HNUCT
    MODULES ${VTK_LIBRARIES}
)

# ITK 的 UseITK / 目标传播可能改写运行时库；与 HNUCT_THIRD_PARTY_BUILD 再次对齐。
if(MSVC)
    if(HNUCT_THIRD_PARTY_BUILD STREQUAL "Debug")
        set_property(TARGET HNUCT PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreadedDebugDLL")
    else()
        set_property(TARGET HNUCT PROPERTY MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
    endif()
endif()

# -------------------------
# 运行时部署
# 目标是让编译产出的 HNUCT.exe 在输出目录中尽量具备“可直接运行”的条件：
# 1. （可选）几何校正 EXE/DLL
# 2. 同步 ITK / VTK 安装树中的 bin（避免 Windows 命令行过长）
# 3. 拷贝探测器 SDK 运行目录
# 4. 最后再拷贝电机 MCC6 DLL（避免被 ITK/VTK 目录中的同名文件覆盖）
# 5. 执行 windeployqt，把 Qt 插件和模块补齐
# -------------------------
set(HNUCT_GEO_CORRECT_EXE "${HNUCT_GEO_CORRECT_DIR}/hdcbct_geo_correct.exe")
set(HNUCT_GEO_CORRECT_DLL "${HNUCT_GEO_CORRECT_DIR}/hdcbct_geometry_correction.dll")
if(EXISTS "${HNUCT_GEO_CORRECT_EXE}" AND EXISTS "${HNUCT_GEO_CORRECT_DLL}")
    add_custom_command(TARGET HNUCT POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${HNUCT_GEO_CORRECT_EXE}"
                "$<TARGET_FILE_DIR:HNUCT>"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
                "${HNUCT_GEO_CORRECT_DLL}"
                "$<TARGET_FILE_DIR:HNUCT>"
        COMMENT "Copying geometry correction EXE/DLL beside HNUCT.exe..."
    )
endif()

# ITK/VTK 会引入大量运行时 DLL；在 Windows 上使用 $<TARGET_RUNTIME_DLLS>
# 会把展开后的 copy 命令撑爆环境命令行长度上限（NMake 等生成器直接失败）。
# 改为从各自 install 前缀下的 bin 做目录同步，效果等价且命令行很短。
get_filename_component(HNUCT_ITK_RUNTIME_BIN "${ITK_DIR}/../../../bin" ABSOLUTE)
get_filename_component(HNUCT_VTK_RUNTIME_BIN "${VTK_DIR}/../../../bin" ABSOLUTE)
add_custom_command(TARGET HNUCT POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${HNUCT_ITK_RUNTIME_BIN}"
            $<TARGET_FILE_DIR:HNUCT>
    COMMENT "Copying ITK runtime DLLs..."
)
add_custom_command(TARGET HNUCT POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${HNUCT_VTK_RUNTIME_BIN}"
            $<TARGET_FILE_DIR:HNUCT>
    COMMENT "Copying VTK runtime DLLs..."
)

add_custom_command(TARGET HNUCT POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${IRAY_BIN_DIR}"
            $<TARGET_FILE_DIR:HNUCT>
)

# 必须放在 ITK/VTK/IRAY 拷贝之后：此前若用厂商 DLL 覆盖或 bin 同步污染，会导致电机无法建链。
add_custom_command(TARGET HNUCT POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "$<TARGET_PROPERTY:MCC6DLL,IMPORTED_LOCATION>"
            "$<TARGET_FILE_DIR:HNUCT>"
    COMMENT "Copying MCC6 motor DLL (after third-party runtime sync)..."
)

# ONNX Runtime 运行时 DLL（启用深度学习截断补全时）。
if(HNUCT_HAVE_ONNXRUNTIME)
    set(HNUCT_ONNXRUNTIME_DLL
        "${HNUCT_ONNXRUNTIME_ROOT}/lib/onnxruntime.dll")
    if(NOT EXISTS "${HNUCT_ONNXRUNTIME_DLL}")
        get_filename_component(HNUCT_ONNXRUNTIME_LIB_DIR
            "${HNUCT_ONNXRUNTIME_LIBRARY}" DIRECTORY)
        set(HNUCT_ONNXRUNTIME_DLL "${HNUCT_ONNXRUNTIME_LIB_DIR}/onnxruntime.dll")
    endif()
    if(EXISTS "${HNUCT_ONNXRUNTIME_DLL}")
        add_custom_command(TARGET HNUCT POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                    "${HNUCT_ONNXRUNTIME_DLL}"
                    "$<TARGET_FILE_DIR:HNUCT>"
            COMMENT "Copying ONNX Runtime DLL..."
        )
    endif()
endif()

get_target_property(_qmake_executable Qt6::qmake IMPORTED_LOCATION)
get_filename_component(_qt_bin_dir "${_qmake_executable}" DIRECTORY)
find_program(WINDEPLOYQT_EXECUTABLE windeployqt HINTS "${_qt_bin_dir}")

# 厂商运行库中包含一个同名 icuuc.dll。若直接向 EXE 目录运行 windeployqt，
# 它会在处理该文件时提前失败，导致 Qt6Network(d).dll 等核心库未被复制。
# 先部署到独立目录，再整体合并；同时显式指定配置，避免 Debug/Release 误判。
if(HNUCT_THIRD_PARTY_BUILD STREQUAL "Debug")
    set(_hnuct_windeployqt_config_arg --debug)
else()
    set(_hnuct_windeployqt_config_arg --release)
endif()
set(_hnuct_qt_deploy_stage
    "${CMAKE_CURRENT_BINARY_DIR}/qt_runtime_${HNUCT_THIRD_PARTY_BUILD}")
add_custom_command(TARGET HNUCT POST_BUILD
    COMMAND "${WINDEPLOYQT_EXECUTABLE}"
            "${_hnuct_windeployqt_config_arg}"
            --no-compiler-runtime
            --no-translations
            --dir "${_hnuct_qt_deploy_stage}"
            "$<TARGET_FILE:HNUCT>"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${_hnuct_qt_deploy_stage}"
            "$<TARGET_FILE_DIR:HNUCT>"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/qt.conf"
            "$<TARGET_FILE_DIR:HNUCT>/qt.conf"
    COMMENT "Deploying Qt runtime via an isolated staging directory..."
)

# 下面这段主要是 Qt 模板自带的 bundle 属性设置。
# 对当前 Windows 桌面程序影响不大，但保留后续跨平台扩展的空间。
if(${QT_VERSION} VERSION_LESS 6.1.0)
  set(BUNDLE_ID_OPTION MACOSX_BUNDLE_GUI_IDENTIFIER com.example.HNUCT)
endif()
set_target_properties(HNUCT PROPERTIES
    ${BUNDLE_ID_OPTION}
    MACOSX_BUNDLE_BUNDLE_VERSION ${PROJECT_VERSION}
    MACOSX_BUNDLE_SHORT_VERSION_STRING ${PROJECT_VERSION_MAJOR}.${PROJECT_VERSION_MINOR}
    MACOSX_BUNDLE TRUE
    WIN32_EXECUTABLE TRUE
)

# 安装规则：目前只安装主程序目标本身。
include(GNUInstallDirs)
install(TARGETS HNUCT
    BUNDLE DESTINATION .
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)

# Qt6 目标最后做一次 finalize，补齐自动生成的细节。
if(QT_VERSION_MAJOR EQUAL 6)
    qt_finalize_executable(HNUCT)
endif()
