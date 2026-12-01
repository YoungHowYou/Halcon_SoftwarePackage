# TensorRT 推理部署说明（新机器）

本目录（`bin\tensorrt\`）是 **ResUNet34 语义分割 TensorRT 后端**所需的全部运行时文件。
目标机器只需：HALCON + 本扩展包目录 + 这里的 DLL 在 `PATH` 里，即可运行
`semseg_trt_load_model` / `semseg_trt_predict`。

---

## 1. 目录内容（完整清单，共 25 个文件 / ~4.0 GB）

| 文件 | 大小 | 作用 |
|---|---|---|
| `nvinfer_11.dll` | 394 MB | TensorRT 引擎本体 |
| `nvonnxparser_11.dll` | 2 MB | ONNX 解析器 |
| `nvinfer_plugin_11.dll` | 56 MB | 插件层（部分 ONNX 算子需要） |
| `nvinfer_builder_resource_sm75_11.dll` | 161 MB | engine 编译期资源：Turing（RTX 20xx / GTX 16xx / T4） |
| `nvinfer_builder_resource_sm80_11.dll` | 258 MB | … A100 |
| `nvinfer_builder_resource_sm86_11.dll` | 243 MB | … RTX 30xx / A 系列（GA10x） |
| `nvinfer_builder_resource_sm89_11.dll` | 256 MB | … RTX 40xx（AD10x） |
| `nvinfer_builder_resource_sm90_11.dll` | 646 MB | … H100 |
| `nvinfer_builder_resource_sm100_11.dll` | 417 MB | … B200（Blackwell 数据中心） |
| `nvinfer_builder_resource_sm120_11.dll` | 384 MB | … RTX 50xx（Blackwell 消费级） |
| `nvinfer_builder_resource_ptx_11.dll` | 482 MB | PTX 形式资源（**不能替代**上面的 SM 专用文件，见下） |
| `cudart64_12.dll` | 0.6 MB | CUDA 运行时（本包用 LoadLibrary 取，不静态链接） |
| `cublas64_12.dll` | 98 MB | cuBLAS（MatMul / FC 类层必需，TRT 10+ 不再自带 GEMM） |
| `cublasLt64_12.dll` | 638 MB | cuBLASLt（同上） |
| `nvrtc64_120_0.dll` | 86 MB | NVRTC（JIT 编译，部分融合 kernel 需要） |
| `nvrtc-builtins64_129.dll` | 7 MB | NVRTC 内建函数库 |
| `msvcp140.dll` / `msvcp140_1` / `msvcp140_2` / `msvcp140_atomic_wait` / `msvcp140_codecvt_ids` / `vcruntime140.dll` / `vcruntime140_1.dll` / `concrt140.dll` | 1.3 MB | MSVC 运行库（app-local，新机器免装 VC++ Redistributable） |

> 文件名里的 `_11` / `_12` / `_120` 是 TensorRT 主版本与 CUDA 主版本，**必须与
> `bin\Halcon_SoftwarePackage.dll` 编译时用的版本一致**（构建日志 `TensorRT delayload: ...` 可查）。

### 1.1 为什么必须带齐所有 SM 的 builder resource（实测结论）

TensorRT 的 `IBuilder` 会**按名字**动态加载 `nvinfer_builder_resource_sm<CC>_<TRT主版本>.dll`，
并且 **PTX 版本不兜底**。实测把 `sm89` 文件移走后编译直接失败：

```
engine 编译失败：IBuilder::buildSerializedNetwork: Error Code 6: API Usage Error
(Unable to load library: nvinfer_builder_resource_sm89_11.dll: 126
 In nvinfer1::rt::DynamicLibrary::Impl::Impl at .../libLoader.cpp:302)
```

所以"一台新电脑部署后报缺 DLL / 编不出 engine"最常见的真因就是**缺该机器显卡 SM 的那个文件**。
本包已默认把 TensorRT 11.5 支持的全部架构（sm75~sm120 + ptx）都带上。
（本程序会先自查，缺文件时直接点名，见第 7 节。）

**想瘦身**：只为固定机型做包时，构建时加 `-DTENSORRT_SM_FILTER=ON`，只拷本机 SM。
手工裁也行 —— 删掉用不到的 `nvinfer_builder_resource_sm*_11.dll` 即可；
**但目标机若已有现成 `.engine` 缓存，builder resource 全都可以不部署**（推理不需要它）。

---

## 2. 目标机器要求

| 项 | 要求 |
|---|---|
| 操作系统 | Windows x64 |
| HALCON | 24.11（安装并配置好 `HALCONROOT`；需要 license） |
| 显卡 | NVIDIA GPU，**计算能力 ≥ 7.5（Turing 及以后）**，驱动能让 `nvidia-smi` 正常工作 |
| VC 运行库 | **不需要单独安装** —— `bin\` 和 `bin\tensorrt\` 里都带了 app-local 的 MSVC 运行库 |
| CUDA Toolkit | **不需要** —— `cudart` / `cublas` / `cublasLt` / `nvrtc` 都在本目录里 |
| OpenVINO | **不需要**（OpenVINO 是独立的 `bin\openvino\`，只用 TensorRT 时可以不部署） |
| TensorRT 安装包 | **不需要** —— 运行时全在 `bin\tensorrt\`，`TENSORRT_ROOT` 只是构建期用 |

### 显卡 ↔ SM 对照（决定 engine 编译用哪个 builder resource）

| 显卡 | SM | 需要的文件 |
|---|---|---|
| RTX 20xx / GTX 16xx / T4 / Quadro RTX | 75 | `..._sm75_11.dll` |
| A100 | 80 | `..._sm80_11.dll` |
| RTX 30xx / A10 / A40 / A2000 / A4000 | 86 | `..._sm86_11.dll` |
| RTX 40xx / L4 / L40 / RTX 6000 Ada | 89 | `..._sm89_11.dll` |
| H100 / H200 | 90 | `..._sm90_11.dll` |
| B200 / GB200 | 100 | `..._sm100_11.dll` |
| RTX 50xx（Blackwell 消费级） | 120 | `..._sm120_11.dll` |

不确定时在目标机跑：`nvidia-smi --query-gpu=name,compute_cap --format=csv`

---

## 3. 部署步骤

### 3.1 拷贝目录

把整个包目录（含 `bin\`、`help\`、`doc\`）拷到目标机器，例如 `D:\HalconExt\Halcon_SoftwarePackage\`：

```
D:\HalconExt\Halcon_SoftwarePackage\
├── bin\
│   ├── Halcon_SoftwarePackage.dll      ← 包本体（还有 c / cpp / dotnet 变体）
│   ├── msvcp140.dll / vcruntime140*.dll / concrt140.dll   ← VC 运行库（app-local）
│   ├── opencv_*.dll 等                 ← OpenCV 及第三方运行库
│   ├── openvino\                       ← 只用 TensorRT 时可不拷
│   └── tensorrt\                       ← 本说明所在目录
├── help\
└── doc\html\
```

### 3.2 设置环境变量

本目录已带齐 MSVC 运行库，所以**只需要**把 `bin` 与 `bin\tensorrt` 两个目录加进 `PATH`
（`bin` 里有包本体依赖的 OpenCV 等第三方库）：

```powershell
# 1) HALCON 扩展包搜索路径（必须反斜杠，值为"含 bin 的那一层"）
[Environment]::SetEnvironmentVariable(
  "HALCONEXTENSIONS", "D:\HalconExt\Halcon_SoftwarePackage", "User")

# 2) 运行时 DLL 目录（TensorRT 运行时 + 包依赖的第三方库）
$p = [Environment]::GetEnvironmentVariable("PATH", "User")
[Environment]::SetEnvironmentVariable(
  "PATH", "D:\HalconExt\Halcon_SoftwarePackage\bin\tensorrt;D:\HalconExt\Halcon_SoftwarePackage\bin;$p", "User")
```

> - 改完**必须重开终端 / HDevelop**（进程启动时读一次环境变量）。
> - 同时用 OpenVINO 的机器再加 `...\bin\openvino`。
> - 不想改系统 PATH 也可以：在 HDevelop/宿主进程启动前临时 `set PATH=...;%PATH%`。
> - **不需要**装 CUDA Toolkit、不需要装 TensorRT、不需要装 VC++ Redistributable。

### 3.3 前置自检（可选，建议新机器先跑一次）

```powershell
# 1) 显卡与计算能力（决定用哪个 builder resource）
nvidia-smi --query-gpu=name,compute_cap,driver_version --format=csv

# 2) 本目录所有 DLL 能否独立加载（任一 FAIL 说明依赖没带齐）
Get-ChildItem "D:\HalconExt\Halcon_SoftwarePackage\bin\tensorrt\*.dll" | ForEach-Object {
  try { [void][Runtime.InteropServices.NativeLibrary]::Load($_.FullName); "OK   $($_.Name)" }
  catch { "FAIL $($_.Name)  $($_.Exception.Message)" }
}
```

### 3.4 验证

```powershell
# 进入包目录的 examples\，跑自带例程（首次会编译 engine，几十秒）
hrun -v semseg_trt_demo.hdev
```

看到退出码 0 即部署成功。想确认真的走了 GPU，可在 HDevelop 里看算子的
`'引擎文件'`（写回字典）与 `'引擎新建'`（1 = 本次新编译）。

---

## 4. 独立使用（不吃 HALCON）

`seg_core` 是**完全 HALCON-free** 的静态库，TensorRT 后端可以直接用：

```cmake
# 方式一：把本仓库的 seg_core 目录加进来
add_subdirectory(<repo>/seg_core seg_core_build)
target_link_libraries(app PRIVATE seg_core)

# 方式二：install 后 find_package
#   cmake --install build --prefix C:/deps/hsp
find_package(seg_core CONFIG REQUIRED)
target_link_libraries(app PRIVATE seg::seg_core)
```

```cpp
#include "seg/seg.hpp"

seg::TrtModel model;
seg::TrtOptions opt;                       // 精度/引擎路径/重建/工作空间
std::string err;
if (!model.load("best.onnx", "GPU", opt, 64, 0, err)) { /* err 是可读原因 */ }
cv::Mat label;
model.predict(bgr, {0.6f, 0.6f, 0.6f}, label, err);   // CV_16UC1，0=背景
```

（C 接口同理：`seg_trt_load_model` / `seg_trt_predict`，字典用 `hdict_core` 的 `DictPtr`。）

### 4.1 独立工程**也是"第一次用才加载 DLL"**

这一点容易被忽略：**delay-load 是链接方（最终 exe/dll）的链接选项**，静态库自己不会产生
导入表。`seg_core` 已经把下面这些作为 **INTERFACE** 传播给所有消费方（宿主扩展包 +
任何 `target_link_libraries(app seg_core)` 的工程），所以独立工程**不需要自己写
`/DELAYLOAD`**：

```
/DELAYLOAD:openvino.dll /DELAYLOAD:nvinfer_<ver>.dll /DELAYLOAD:nvonnxparser_<ver>.dll  + delayimp.lib
```

实测（独立控制台程序，`PATH` 里没有任何推理 DLL）：

```
[standalone] process started (TensorRT/OpenVINO DLLs are NOT load-time deps)
[standalone] load failed (expected when TensorRT is not on PATH)：找不到 TensorRT 运行时 nvinfer_*.dll…
   exit=3
```

即：**进程能正常启动**，只在真正调用 `load()` 时报可读错误（而不是启动时
`0xC0000135` 直接崩）。再补上 `bin\tensorrt` 到 `PATH` 后同一程序跑通：

```
[standalone] load OK  engine=…_544x544_sm89_FP32_trt11.5.0.engine (built=1) input=544x544 classes=3
[standalone] predict OK  label=400x300  fg_pixels=…
[standalone] RESULT: ok
```

> 注意区分**链接期**与**运行期**依赖：独立工程即使只用 TensorRT，链接期仍需
> `openvino.lib`（`seg.cpp` 里的 OpenVINO 后端与 TrtModel 在同一个库里），
> 但**运行期不需要** `openvino.dll` —— 不调用 `seg::Model` 就不会加载它。
> 上面的实测里 `PATH` 没有 OpenVINO，TensorRT 路径完整跑通。
>
> 若你的工程**故意**不要让 delay-load 生效（希望启动即校验 DLL），在链接时加
> `/DELAYLOAD:NO` 之类做不到；改为不要用 `seg_core` 这个 target 的 INTERFACE，
> 而是直接链 `seg_core.lib` + `nvinfer.lib`（不推荐，会失去友好诊断）。

---

## 5. 首次运行：engine 编译与缓存（重要）

TensorRT 的 engine 与 **显卡型号（SM）+ TensorRT 版本 + 精度 + 输入尺寸** 强绑定，
所以 ONNX 不能直接跑，必须先编译一次：

1. 第一次 `semseg_trt_load_model` → 编译 engine（本机 RTX 4060 / 544×544 / FP32 实测约 30 秒）
2. 编译成功后自动存到 **ONNX 同目录**，文件名：

   ```
   <onnx 主名>.<模型内容指纹12位>_<W>x<H>_sm<SM>_<精度>_trt<主>.<次>.<修订>.engine
   例：best..651e93670a23_544x544_sm89_FP32_trt11.5.0.engine
   ```

3. 之后每次加载命中该文件 → 直接反序列化（毫秒级），`'引擎新建'` = 0
4. 换显卡 / 换 TensorRT 版本 / 改模型 → 自动不命中并重新编译（不会误用旧 engine）
5. 写盘是"临时文件 + rename"，编译中途崩溃不会留下坏文件；ONNX 目录只读时会
   每次重编（功能正常，只是慢）

**部署提速建议**：在构建机（同型号显卡）上先跑一次 `semseg_trt_demo.hdev`，
把生成的 `.engine` 一起拷到目标机器（放在 ONNX 同目录），目标机首次运行就是秒级。
`'重建'`=1 可强制重编。
---

## 6. 字典键（与 OpenVINO 版对照）

| 键 | 类型 | 说明 |
|---|---|---|
| `'工程路径'` | string | **`.onnx`** 路径（TensorRT 直接吃 ONNX） |
| `'使用设备'` | string | **只支持 GPU**：`'GPU'` / `'GPU:0'` / `'CUDA:1'` / `'0'`；写 `'CPU'`/`'NPU'` 会直接报错 |
| `'Halo'` / `'Stride'` | int | 滑窗参数（默认 32 / 512，上限 = 模型输入宽 − Halo），加载后固化 |
| `'阈值'` | real / tuple | 逐类阈值，默认 0.6 |
| `'精度'` | string | `FP32`（默认）；`FP16`/`INT8` 仅 TensorRT 10 及更早可用 |
| `'引擎路径'` | string | 指定 engine 文件（默认自动放 ONNX 同目录并自动命名） |
| `'重建'` | int | 1 = 忽略已有 engine 强制重编 |
| `'工作空间'` | int | builder workspace 上限 MB（默认 1024） |
| `'宽'` / `'高'` | int | 动态尺寸 ONNX 必填（同时作为编译优化尺寸） |

输出：`'宽' '高' '类别数' '类别名' '类号' '阈值' '引擎文件' '引擎新建'`；
推理后 `'LabelImage'`（uint2，0=背景，像素值=类号）。

---

## 7. 常见问题

| 现象 / 报错 | 原因 | 处理 |
|---|---|---|
| `找不到 TensorRT 运行时 nvinfer_*.dll（本包按 TensorRT 11.5.0 编译）` | `bin\tensorrt` 不在 `PATH` | 按 3.2 设置 `PATH`，重开终端 |
| `PATH 里的 nvinfer_*.dll 与 TensorRT 11.5.0 不匹配（缺少导出符号）` | 装了别的 TensorRT 大版本，且其目录在 `PATH` 里排前面 | 把 `bin\tensorrt` 放到 `PATH` 最前，或卸载冲突版本 |
| `找不到 TensorRT 的 ONNX 解析器 nvonnxparser_*.dll` | 该 DLL 缺失 | 从构建机 `bin\tensorrt` 补齐 |
| **`缺少 nvinfer_builder_resource_sm89_11.dll（本机显卡计算能力 SM=89…PTX 不能替代）`** | 本目录缺该显卡 SM 对应的编译资源 | 从本目录已有的其它 SM 文件同源补齐（TensorRT wheel 的 `tensorrt_libs/`），或按 1.1 用 `-DTENSORRT_SM_FILTER=OFF` 重建；也可直接把已编好的 `.engine` 放到 ONNX 同目录（推理不需要它） |
| `engine 编译失败：… Unable to load library: nvinfer_builder_resource_smNN_11.dll: 126` | 同上（旧版本包没有前置自查，才会见到这条原始报文） | 同上 |
| 首次运行很慢（30 秒+），之后正常 | 正在编译 engine（正常） | 之后走缓存；或按第 5 节预生成 `.engine` |
| `Halo 非法：需要 0 <= halo < 窗口尺寸` | `'Halo'` 给大了 | 减小 `'Halo'`（544 输入建议 ≤ 32） |
| `TensorRT 只支持 GPU，'使用设备' 不能是 'CPU'` | 传了 CPU/NPU | 改成 `'GPU'` |
| `本机 TensorRT 11 起不再有 FP16/INT8 的 builder flag` | 传了 `'精度'='FP16'/'INT8'` 且运行时是 TRT 11+ | 改 `'FP32'`，或在导出侧直接把模型转成 FP16 |
| `本机没有可见的 NVIDIA GPU` | 驱动未装 / 显卡被禁用 | 装驱动，`nvidia-smi` 验证 |
| 程序**启动**就报 `0xc0000135` / `0xc000007b` | 缺 MSVC 运行库或 DLL 位数不对 | 本目录已带 `msvcp140*` / `vcruntime140*`；确认没有 32 位同名 DLL 混在 `PATH` |
| HDevelop 直接闪退（不报错） | 极少见：TensorRT 内部崩溃 | 检查是否有旧版 TensorRT DLL 混在 `PATH`；`'重建'`=1 重编 |

> 本包的 TensorRT 算子**绝不会因为缺 DLL 而让整个扩展包加载失败**：这些 DLL 是
> delay-load，只有调用 `semseg_trt_*` 时才加载；其它算子（OpenCV / Region / 数据库 …）
> 在没装 TensorRT 的机器上照常工作。
>
> 另外新增了一处**前置自查**：命中缓存不需要编译时不检查；一旦要编译 engine，
> 先确认本机 SM 的 `nvinfer_builder_resource_sm<SM>_11.dll` 能否加载，
> 缺了就直接点名该文件（而不是抛 TensorRT 那句晦涩的 `Error Code 6`）。

---

## 8. 与 OpenVINO 的关系

两者完全独立，可以只部署其中一个：

| 部署形态 | 需要 `bin\openvino` | 需要 `bin\tensorrt` |
|---|---|---|
| 只用 OpenVINO（`OpenvinoLoadModel` / `semseg_load_model`） | ✅ | ❌ |
| 只用 TensorRT（`semseg_trt_*`） | ❌ | ✅ |
| 两者都用 | ✅ | ✅ |

推理策略（Halo 滑窗 / 概率累加平均 / argmax / 逐类阈值 / 预处理归一化）两个后端
**共用同一份实现**，同一模型同一输入的结果差异只在浮点实现的正常量级
（实测 max|Δprobs| ≈ 0.0027，argmax 一致率 99.99%）。
