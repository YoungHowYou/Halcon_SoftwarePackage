# 拷贝 OpenVINO 运行时到扩展包输出目录下的 openvino/ 子目录。
#
# 为什么要单独一个目录：OpenVINO 的 DLL 有近 20 个（openvino.dll + CPU/GPU/NPU 插件 +
# 前端），Release+Debug 合计 400+ MB，全铺在 bin/ 里既难分发也容易和别的东西混淆。
# 集中到 bin/openvino/ 后，部署时只要把这个目录加进 PATH 即可（也可整目录拷走）。
#
# 这些 DLL 不是链接期依赖（链接期只依赖 openvino.lib → openvino.dll，且已 /DELAYLOAD），
# 进程加载扩展包时不碰它们，第一次调用 OpenVINO 算子才按 PATH 去找。
#
# 期望变量：
#   CONFIG            当前构建配置（Debug / Release / ...）
#   VCPKG_BIN_RELEASE vcpkg installed/<triplet>/bin
#   VCPKG_BIN_DEBUG   vcpkg installed/<triplet>/debug/bin
#   OUT_DIR           扩展包输出目录（bin/）

if(CONFIG STREQUAL "Debug")
    set(_src "${VCPKG_BIN_DEBUG}")
else()
    set(_src "${VCPKG_BIN_RELEASE}")
endif()

set(_dst "${OUT_DIR}/openvino")

if(EXISTS "${_src}")
    file(MAKE_DIRECTORY "${_dst}")
    #   1. openvino*.dll  —— 宿主 + CPU/GPU/NPU 插件 + IR 前端
    #   2. 伴生依赖 —— tbb / hwloc：由 openvino.dll / 插件在运行期按 PATH 加载，
    #      同样不是链接期依赖，不拷过去插件会加载失败（报可用设备为空）
    file(GLOB _dlls
        "${_src}/openvino*.dll"
        "${_src}/tbb*.dll"
        "${_src}/hwloc*.dll")
    foreach(_dll ${_dlls})
        file(COPY "${_dll}" DESTINATION "${_dst}")
    endforeach()
    unset(_dlls)
    message(STATUS "OpenVINO runtime DLLs copied from ${_src} -> ${_dst}")
else()
    message(WARNING "vcpkg bin dir not found: ${_src}")
endif()
