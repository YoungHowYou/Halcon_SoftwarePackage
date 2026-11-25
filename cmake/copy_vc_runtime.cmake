# 拷贝 MSVC C/C++ 运行库到扩展包输出目录（app-local 部署）。
#
# 为什么需要：本包与多数三方库（OpenCV / exiv2 / fmt / abseil / TensorRT 的 lib）
# 都用 /MD 动态链接 VC 运行库。新机器如果没装 "Microsoft Visual C++ 2015-2022
# Redistributable (x64)"，加载包就会失败（缺 msvcp140.dll / vcruntime140.dll）。
# 微软明确允许随应用分发这些 DLL（app-local 部署），版本取构建机的即可。
#
# 期望变量：
#   REDIST_DIR   .../VC/Redist/MSVC/<ver>/x64/Microsoft.VC142.CRT（或 VCToolsRedistDir/x64/...）
#   OUT_DIR      扩展包输出目录（bin/）

if(NOT REDIST_DIR OR NOT EXISTS "${REDIST_DIR}")
    message(WARNING "MSVC redistributable dir not found: '${REDIST_DIR}' — VC 运行库未拷入 bin/")
    return()
endif()

file(GLOB _crts "${REDIST_DIR}/concrt140.dll"
                "${REDIST_DIR}/msvcp140*.dll"
                "${REDIST_DIR}/vcruntime140*.dll")
foreach(_f ${_crts})
    file(COPY "${_f}" DESTINATION "${OUT_DIR}")
endforeach()

list(LENGTH _crts _n)
message(STATUS "MSVC runtime DLLs copied from ${REDIST_DIR} -> ${OUT_DIR}  (${_n} files)")
