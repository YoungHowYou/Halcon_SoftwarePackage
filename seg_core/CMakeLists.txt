#=============================================================================
#  seg_core/CMakeLists.txt — ResUNet34 语义分割推理核心库
#=============================================================================
# 形态：两个静态库，都可 install 后给任意工程复用（无需 HALCON）
#   seg_core  C++ API：seg::Model（OpenVINO，.xml/.bin）+ seg::TrtModel（TensorRT，.onnx）
#             （include/seg/seg.hpp），依赖 OpenCV + OpenVINO（+ 可选 TensorRT）
#   seg_capi  C   API：seg_openvino_load_model / seg_predict
#              + seg_trt_load_model / seg_trt_predict（include/seg/seg_capi.h），
#              接口形式与 HALCON 扩展包算子 1:1 一致，
#              字典用 Halcon_SoftwarePackage 的 hdict_core（DictPtr），实现已内嵌，
#              消费方不需要额外链接 hdict_core。
#
# Build options:
#    SEG_HDICT_DIR        hdict_core 源码目录（默认从 HALCONEXTENSIONS 里找 HDict/）
#    SEG_WITH_TENSORRT    ON/OFF：是否编 TensorRT 后端（找不到 SDK 自动降为 OFF，
#                         此时算子仍存在，只是调用时报"未启用 TensorRT 支持"）
#    TENSORRT_ROOT        TensorRT 根目录（含 include/ 与 lib/），找不到时自动搜索
# 本库不含单元测试：它的验证方式是扩展包里的 examples/*.hdev 例程
# （以及任意工程直接调 seg::Model / seg_capi 的端到端跑图）。
#=============================================================================

cmake_minimum_required(VERSION 3.21)
project(seg_core
  VERSION     1.0.0
  DESCRIPTION "ResUNet34 semantic segmentation inference core (OpenVINO + TensorRT, HALCON-free)"
  LANGUAGES   CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(OpenCV REQUIRED)
find_package(OpenVINO REQUIRED)

#-----------------------------------------------------------------------------
#  TensorRT（可选）：ONNX → engine 编译 + 缓存后端
#    只有头文件 + 导入库是编译期依赖；CUDA 运行时在 seg_trt.cpp 里 LoadLibrary
#    取（构建机不需要 CUDA Toolkit）。TensorRT 的 DLL 由宿主工程 /DELAYLOAD，
#    这样没装 TensorRT 的机器照样能加载扩展包。
#-----------------------------------------------------------------------------
option(SEG_WITH_TENSORRT "Build ResUNet34 TensorRT backend (ONNX -> engine)" ON)
set(TENSORRT_ROOT "" CACHE PATH "TensorRT 根目录（含 include/NvInfer.h 与 lib/nvinfer*.lib）")

set(SEG_TENSORRT_LINK_LIBS ""      PARENT_SCOPE)
set(SEG_TENSORRT_DELAYLOAD_DLLS "" PARENT_SCOPE)
if(SEG_WITH_TENSORRT)
  set(_trt_hints "${TENSORRT_ROOT}" "${TENSORRT_ROOT}/include" "$ENV{TENSORRT_ROOT}")
  find_path(TENSORRT_INCLUDE_DIR NvInfer.h
    HINTS ${_trt_hints} PATH_SUFFIXES include)
  # TensorRT 头自己 #include <cuda_runtime_api.h>：只需要 CUDA 的头（运行库在
  # seg_trt.cpp 里 LoadLibrary 取，不链 cudart.lib）
  set(_cuda_hints "${TENSORRT_CUDA_INCLUDE_DIR}" "$ENV{CUDA_PATH}/include"
      "$ENV{CUDA_HOME}/include" "$ENV{CUDA_PATH}" "${TENSORRT_ROOT}/include")
  find_path(TENSORRT_CUDA_INCLUDE_DIR cuda_runtime_api.h HINTS ${_cuda_hints})
  set(_trt_lib_hints "${TENSORRT_ROOT}" "${TENSORRT_ROOT}/lib" "$ENV{TENSORRT_ROOT}")
  find_library(TENSORRT_NVINFER_LIB NAMES nvinfer nvinfer_10 nvinfer_11 nvinfer_12
    HINTS ${_trt_lib_hints} PATH_SUFFIXES lib)
  find_library(TENSORRT_ONNXPARSER_LIB NAMES nvonnxparser nvonnxparser_10 nvonnxparser_11 nvonnxparser_12
    HINTS ${_trt_lib_hints} PATH_SUFFIXES lib)
endif()
if(NOT SEG_WITH_TENSORRT)
  message(STATUS "TensorRT           : OFF（-DSEG_WITH_TENSORRT=ON 可开启）")
elseif(TENSORRT_INCLUDE_DIR AND TENSORRT_NVINFER_LIB AND TENSORRT_ONNXPARSER_LIB
       AND TENSORRT_CUDA_INCLUDE_DIR)
  message(STATUS "TensorRT           : ${TENSORRT_INCLUDE_DIR}")
  message(STATUS "TensorRT CUDA inc  : ${TENSORRT_CUDA_INCLUDE_DIR}")
  message(STATUS "TensorRT libs      : ${TENSORRT_NVINFER_LIB};${TENSORRT_ONNXPARSER_LIB}")
  get_filename_component(_trt_infer_name "${TENSORRT_NVINFER_LIB}" NAME_WE)
  get_filename_component(_trt_parser_name "${TENSORRT_ONNXPARSER_LIB}" NAME_WE)
  set(SEG_TENSORRT_LINK_LIBS "${TENSORRT_NVINFER_LIB};${TENSORRT_ONNXPARSER_LIB}")
  set(SEG_TENSORRT_DELAYLOAD_DLLS "${_trt_infer_name}.dll;${_trt_parser_name}.dll")
  message(STATUS "TensorRT delayload : ${SEG_TENSORRT_DELAYLOAD_DLLS}")
  set(SEG_TENSORRT_LINK_LIBS "${SEG_TENSORRT_LINK_LIBS}" PARENT_SCOPE)
  set(SEG_TENSORRT_DELAYLOAD_DLLS "${SEG_TENSORRT_DELAYLOAD_DLLS}" PARENT_SCOPE)
  set(SEG_WITH_TENSORRT ON)
else()
  message(WARNING
    "SEG_WITH_TENSORRT=ON 但没找到 TensorRT（NvInfer.h / nvinfer*.lib / nvonnxparser*.lib /\n"
    "  cuda_runtime_api.h）。用 -DTENSORRT_ROOT=<TensorRT 解压目录> 指定 TensorRT，\n"
    "  CUDA 头默认从 CUDA_PATH 找（也可以用 -DTENSORRT_CUDA_INCLUDE_DIR=<CUDA>/include）；\n"
    "  本次按 OFF 处理（算子会报'未启用 TensorRT 支持'）。")
  set(SEG_WITH_TENSORRT OFF)
endif()

add_library(seg_core STATIC
  src/seg.cpp
  src/seg_trt.cpp
)

target_include_directories(seg_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(seg_core
  PUBLIC
    ${OpenCV_LIBS}
    openvino::runtime
)
# OpenCV 的导入目标自带接口头路径；仅构建期需要显式 include（安装消费方经由
# find_dependency(OpenCV) 获得）。不加 BUILD_INTERFACE 会导致 install(EXPORT) 报错。
target_include_directories(seg_core PUBLIC
  $<BUILD_INTERFACE:${OpenCV_INCLUDE_DIRS}>)
if(MSVC)
  # seg.cpp 含中文注释：必须 /utf-8，否则 MSVC 按 GBK 误读（注释吞下一行）
  target_compile_options(seg_core PRIVATE /utf-8)
  # delay-load 作为 INTERFACE 传播给消费方（宿主扩展包 + 独立工程）：
  #   openvino.dll —— 只用 TensorRT 后端时运行期不需要它
  #   nvinfer*/nvonnxparser* —— 见下面 SEG_WITH_TENSORRT 段
  # 静态库本身不产生导入表，/DELAYLOAD 只有在链接最终 exe/dll 时才生效。
  target_link_options(seg_core INTERFACE "/DELAYLOAD:openvino.dll")
  target_link_libraries(seg_core INTERFACE delayimp)
endif()

if(SEG_WITH_TENSORRT)
  target_compile_definitions(seg_core PRIVATE SEG_WITH_TENSORRT)
  target_include_directories(seg_core PRIVATE "${TENSORRT_INCLUDE_DIR}"
                                              "${TENSORRT_CUDA_INCLUDE_DIR}")
  # 绝对路径直接进链接行（TensorRT 没有 CMake config 包）
  target_link_libraries(seg_core PUBLIC ${TENSORRT_NVINFER_LIB} ${TENSORRT_ONNXPARSER_LIB})
  # 把 /DELAYLOAD 作为 INTERFACE 传播给**所有消费方**（宿主扩展包 + 独立工程）。
  # 静态库自己不产生导入表，delay-load 是链接最终 exe/dll 时才生效的选项；
  # 不传播的话，独立工程链接 seg_core 会把 TensorRT 符号变成普通导入 ⇒
  # 进程启动就必须找到 nvinfer_*.dll（缺了直接 0xC0000135），
  # 也就没有"第一次用才加载"和 seg_trt.cpp 里那层友好的 SEH 诊断了。
  if(MSVC AND SEG_TENSORRT_DELAYLOAD_DLLS)
    foreach(_dll IN LISTS SEG_TENSORRT_DELAYLOAD_DLLS)
      target_link_options(seg_core INTERFACE "/DELAYLOAD:${_dll}")
    endforeach()
    unset(_dll)
    target_link_libraries(seg_core INTERFACE delayimp)
  endif()
endif()

#=============================================================================
#  hdict_core：HALCON-free 字典容器（C 接口的字典句柄 = hdict 的 DictPtr）
#    ① 宿主包（Halcon_SoftwarePackage）构建：直接用包内的 hdict_core 目标（同一份实现，
#       符号不重复；该目标不进导出集，故用 BUILD_INTERFACE 包住链接）
#    ② 独立构建 seg_core：自己编一份（优先相邻的 ../HDict，或 -DSEG_HDICT_DIR=）
#=============================================================================
set(SEG_HDICT_DIR "" CACHE PATH "hdict_core 源码目录（含 hdict_core.h/.cpp/json.hpp）")
if(NOT SEG_HDICT_DIR)
  set(_seg_hdict_cand "${CMAKE_CURRENT_SOURCE_DIR}/../HDict")   # 宿主仓库内的 HDict/
  if(EXISTS "${_seg_hdict_cand}/hdict_core.cpp")
    set(SEG_HDICT_DIR "${_seg_hdict_cand}")
  endif()
  unset(_seg_hdict_cand)
endif()
if(NOT SEG_HDICT_DIR AND DEFINED ENV{HALCONEXTENSIONS})
  set(_halcon_ext_list "$ENV{HALCONEXTENSIONS}")
  foreach(_ext IN LISTS _halcon_ext_list)
    if(EXISTS "${_ext}/HDict/hdict_core.cpp")
      set(SEG_HDICT_DIR "${_ext}/HDict")
      break()
    endif()
  endforeach()
  unset(_ext)
  unset(_halcon_ext_list)
endif()
if(NOT EXISTS "${SEG_HDICT_DIR}/hdict_core.cpp")
  message(FATAL_ERROR
    "找不到 hdict_core 源码（seg_capi 用它当字典容器）。\n"
    "  请用 -DSEG_HDICT_DIR=<Halcon_SoftwarePackage>/HDict 指定。")
endif()
# 统一成正斜杠：该绝对路径会被写进 install 脚本，反斜杠会被当成转义字符（\d 非法）
file(TO_CMAKE_PATH "${SEG_HDICT_DIR}" SEG_HDICT_DIR)
message(STATUS "hdict_core source  : ${SEG_HDICT_DIR}")

if(TARGET hdict_core)
  set(_seg_hdict_tgt hdict_core)
elseif(TARGET hdict::hdict_core)
  set(_seg_hdict_tgt hdict::hdict_core)
else()
  set(_seg_hdict_tgt "")
endif()

if(_seg_hdict_tgt)
  # 宿主包构建：复用包内实现（外部构建无需内嵌）
  message(STATUS "hdict_core target  : ${_seg_hdict_tgt} (reuse)")
  set(_seg_hdict_link "$<BUILD_INTERFACE:${_seg_hdict_tgt}>")
  set(_seg_hdict_objs "")
else()
  # 独立构建：把实现编成 OBJECT 库内嵌进 seg_capi（消费方无需再链 hdict_core）
  add_library(seg_hdict OBJECT "${SEG_HDICT_DIR}/hdict_core.cpp")
  target_include_directories(seg_hdict PUBLIC "${SEG_HDICT_DIR}")
  target_compile_features(seg_hdict PUBLIC cxx_std_17)
  set_target_properties(seg_hdict PROPERTIES POSITION_INDEPENDENT_CODE ON)
  if(MSVC)
    # hdict_core.cpp 含中文注释：必须 /utf-8，否则 MSVC 按 GBK 误读
    target_compile_options(seg_hdict PRIVATE /utf-8)
  endif()
  set(_seg_hdict_link "")
  set(_seg_hdict_objs "$<TARGET_OBJECTS:seg_hdict>")
endif()

#=============================================================================
#  seg_capi：纯 C 接口（字典传参，与 HALCON 算子 1:1）
#=============================================================================
add_library(seg_capi STATIC
  src/seg_capi.cpp
  ${_seg_hdict_objs}
)
add_library(seg::seg_capi ALIAS seg_capi)

target_include_directories(seg_capi
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${SEG_HDICT_DIR}>   # 构建期：hdict_core.h（填字典要用）
    $<INSTALL_INTERFACE:include>           # 安装后：hdict_core.h 与 seg/ 同在前缀 include/
)
target_compile_features(seg_capi PUBLIC cxx_std_17)
set_target_properties(seg_capi PROPERTIES POSITION_INDEPENDENT_CODE ON)
if(MSVC)
  target_compile_options(seg_capi PRIVATE /utf-8)
endif()
target_link_libraries(seg_capi PUBLIC seg_core ${_seg_hdict_link})

#=============================================================================
#  Install & export — 外部 CMake 工程免 HALCON 复用：
#    find_package(seg_core CONFIG REQUIRED)  # 自动 find_dependency OpenCV/OpenVINO
#    target_link_libraries(app PRIVATE seg::seg_core)   # 只要 C++ API
#    target_link_libraries(app PRIVATE seg::seg_capi)   # 要字典式 C 接口
#=============================================================================
add_library(seg::seg_core ALIAS seg_core)
include(GNUInstallDirs)
install(TARGETS seg_core seg_capi
  EXPORT seg_core-targets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
)
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
# C 接口的字典是 hdict_core 的对象，消费方需要它的头（json.hpp 与它同目录，一并装）
install(FILES "${SEG_HDICT_DIR}/hdict_core.h" "${SEG_HDICT_DIR}/json.hpp"
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/seg_core-config.cmake"
[=[include(CMakeFindDependencyMacro)
find_dependency(OpenCV)
find_dependency(OpenVINO)
include("${CMAKE_CURRENT_LIST_DIR}/seg_core-targets.cmake")
]=])
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/seg_core-config.cmake"
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/seg_core")
install(EXPORT seg_core-targets
  FILE seg_core-targets.cmake
  NAMESPACE seg::
  DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/seg_core")
