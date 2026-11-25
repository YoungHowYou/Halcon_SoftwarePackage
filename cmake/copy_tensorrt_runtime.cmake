# 拷贝 TensorRT 运行时到扩展包输出目录下的 tensorrt/ 子目录，
# 目标是"装了 NVIDIA 驱动的全新机器把本目录加进 PATH 就能跑"。
#
# 为什么需要这么多文件（不是只拷 nvinfer.dll 就够）：
#   1. nvinfer_11.dll 里除了静态导入，还有一批**运行期按名字 LoadLibrary** 的依赖：
#        nvrtc64_120_0.dll           JIT 编译（编译期某些融合/PTX kernel 要用）
#        cublas64_12 / cublasLt64_12 MatMul / FC 类层必需（TRT 10+ 不再自带 GEMM）
#        nvinfer_plugin_11.dll       插件层（部分 ONNX 算子要它）
#        nvcuda.dll                  显卡驱动提供（不需要随包）
#   2. engine **编译**需要与目标显卡 SM 匹配的 nvinfer_builder_resource_*.dll；
#      只带本机 SM 的话，换一台显卡就编不出 engine（报错看起来很像"缺 DLL"）。
#      ⇒ 默认把全部 SM 变体 + PTX 都带上（体积大但保证任意显卡可用）。
#   3. nvrtc / nvrtc-builtins / cublas 的版本后缀必须与 CUDA 主版本一致（_120 / _12）。
#
# 期望变量：
#   TENSORRT_BIN    TensorRT 的 bin（或 lib）目录，含 nvinfer*.dll / nvonnxparser*.dll
#   TENSORRT_EXTRA_BIN  额外目录列表（分号分隔）：CUDA 的 bin、手动准备目录等，
#                   会从里面找 cudart64* / cublas64* / cublasLt64* / nvrtc64* / nvrtc-builtins*
#   TENSORRT_SM     "all"（默认）= 全拷 builder resource；给具体 SM 号（如 89）则只拷该 SM + PTX
#   REDIST_DIR      MSVC Redist 的 Microsoft.VC142.CRT 目录（可空）：把 VC 运行库也放进本目录
#   OUT_DIR         扩展包输出目录（bin/）

set(_dst "${OUT_DIR}/tensorrt")

if(NOT TENSORRT_BIN OR NOT EXISTS "${TENSORRT_BIN}")
    message(WARNING "TensorRT bin dir not found: '${TENSORRT_BIN}' — bin/tensorrt/ 未生成")
    return()
endif()

file(MAKE_DIRECTORY "${_dst}")
set(_picked "")

# ---- 1. TensorRT 本体：nvinfer*(含 builder resource / plugin) + nvonnxparser ----
file(GLOB _trt_dlls "${TENSORRT_BIN}/nvinfer*.dll" "${TENSORRT_BIN}/nvonnxparser*.dll")
foreach(_f ${_trt_dlls})
    get_filename_component(_n "${_f}" NAME)
    if(_n MATCHES "^nvinfer_builder_resource_")
        if(TENSORRT_SM AND NOT TENSORRT_SM STREQUAL "all")
            if(_n MATCHES "_sm${TENSORRT_SM}_" OR _n MATCHES "_ptx_")
                list(APPEND _picked "${_f}")
            endif()
        else()
            list(APPEND _picked "${_f}")
        endif()
    else()
        list(APPEND _picked "${_f}")
    endif()
endforeach()

# ---- 2. CUDA 侧运行库：cudart / cublas / cublasLt / nvrtc(+builtins) ----
foreach(_dir ${TENSORRT_EXTRA_BIN})
    if(NOT EXISTS "${_dir}")
        continue()
    endif()
    file(GLOB _cu
        "${_dir}/cudart64*.dll"
        "${_dir}/cublas64*.dll"
        "${_dir}/cublasLt64*.dll"
        "${_dir}/nvrtc64*.dll"
        "${_dir}/nvrtc-builtins*.dll")
    list(APPEND _picked ${_cu})
endforeach()

# ---- 3. MSVC 运行库（放在本目录，保证只加这一个 PATH 也能加载）----
if(REDIST_DIR AND EXISTS "${REDIST_DIR}")
    file(GLOB _crt
        "${REDIST_DIR}/concrt140.dll"
        "${REDIST_DIR}/msvcp140*.dll"
        "${REDIST_DIR}/vcruntime140*.dll")
    list(APPEND _picked ${_crt})
endif()

if(NOT _picked)
    message(WARNING "no DLL matched under ${TENSORRT_BIN} — bin/tensorrt/ 为空")
    return()
endif()

list(REMOVE_DUPLICATES _picked)
foreach(_f ${_picked})
    file(COPY "${_f}" DESTINATION "${_dst}")
endforeach()

list(LENGTH _picked _n)
message(STATUS "TensorRT runtime DLLs -> ${_dst}  (${_n} files, SM=${TENSORRT_SM})")
