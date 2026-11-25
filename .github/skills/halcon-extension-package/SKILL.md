---
name: halcon-extension-package
description: 'HALCON 扩展包算子开发与排错指南：覆盖新算子分流（有流程/多步算法先做进 cv_region 静态库再封装，该库已是单头 cvr.hpp + 单 cpp、非必要不新增文件；无流程的薄单算子直接写 supply 层；**薄封装算子一律按原库接口 1:1 照抄**：参数名/个数/顺序/默认语义跟原库一致，不发明新模式与别名、不做额外收紧，见 §1）、DEF 语法规则、参数声明顺序、supply 层 C/C++ 约定（region/图像/tuple/混合 tuple/handle/dict 的输入输出读写配方）、CH 包装与三层命名、hcomp、CMake 整包构建、help 签名数据库同步、hrun/.hdev 例程测试。当创建、修改、调试、测试 HALCON 扩展包算子（.def 文件、supply 层、Halcon_SoftwarePackage、cv_region / hdict_core / hparams_core / parm_ui 静态库与子工程）时使用；当 HALCON 算子加载不上、被静默跳过、崩溃、返回空值或错误结果时使用；当 hrun/hdev 例程行为异常、参数配置窗口（parm_ui / parmsetting）接入异常、hcomp 报错、扩展包构建失败（LNK1104）、DEF 解析报错时使用。'
---

# HALCON Extension Package — 项目专用技能

## 1. 架构与目录（cv_region 是**静态库**且已合并为**单头 + 单 cpp**）

```
cv_region/                          → 算法本体（C++17）：region 运算 + ransac 拟合
  ├─ add_library(cvr_core STATIC)   → 静态库 cvr_core，直接链入扩展包
  │    src/cvr.cpp                  → **全部实现**（含原内部头 model_expression.h /
  │                                     optimizer.h / ransac_core.h 与 OpenCV 桥、遗留 C ABI 段）
  │    include/cvr/cvr.hpp          → **全部声明**（唯一公开头，带 #pragma once）
  ├─ 依赖：STL + **Eigen3::Eigen**（header-only，无 .lib/.dll）。
  │    Eigen 在 2026-10-13 因 `cv_shape_trans_ex`（2x2 相似变换 SVD + 最小二乘）**重新引入**
  │    —— 之前 ransac/measure 迁去 cv_flow 时它被移除过；muparser 已不在本库。
  │    引入连带改 3 处：`cv_region/CMakeLists.txt`（find_package + PUBLIC 链出）、
  │    install config（`find_dependency(Eigen3 CONFIG)`）、`cv_region/python/CMakeLists.txt`
  │    （它直接编 `../src/cvr.cpp` ⇒ 构建时要给 `CMAKE_PREFIX_PATH=<包根>/build/vcpkg_installed/x64-windows`）。
  │    OpenCV 桥折在 cvr.hpp/cvr.cpp 末尾的 #ifdef CVR_WITH_OPENCV 段（子项目构建默认 OFF）
  └─ cv_region/tests/test_m1..m9     → 可独立构建跑单测（测试文件另算，不进单头单 cpp）
```

**⚠️ 文件数铁律（2026-09 起）：非必要不新增文件。**
- cv_region 里新增算子/函数：**写进既有的 `src/cvr.cpp` + `include/cvr/cvr.hpp` 对应段落**，不要新建 .hpp/.cpp（连 CMakeLists 都不用改）。
- 段落划分见两文件头部的映射表（原文件 → 段落），新代码放进语义最接近的段落即可。
- 只有「真正独立的新库/新模块」才建新文件（例如将来另起一个与 cv_region 无关的库）。
- 扩展包侧同理：仍是「每模块一个 DEF + 一个 supply cpp」，新增算子加进既有文件，不新建模块文件。

**把 cvr 给其它项目用（已实测，2026-09）**：拷 `include/cvr/cvr.hpp` + `src/cvr.cpp` **两个文件**即可（保持 `cvr/` 子目录，或改掉 cpp 里那行 `#include "cvr/cvr.hpp"`），但必须自备：
- 编译期 **Eigen3**（`<Eigen/Dense>` + `<unsupported/Eigen/LevenbergMarquardt>`）+ **muparser 头**（`<muParser.h>`）——缺了直接 `error C1083`（ransac 段在同一 TU 里且无开关，没法只编 region 部分）；
- 链接 **muparser** 库 + 运行期 **`muparser.dll`**（muparser 是 SHARED）；
- **不需要 OpenCV**（`<opencv2/core.hpp>` 在 `#ifdef CVR_WITH_OPENCV` 段内，只有用 region↔mask 互转才要）；
- 实测做法：外部工程 CMake 只 `find_package(Eigen3/muparser)` + `target_link_libraries(app PRIVATE Eigen3::Eigen muparser::muparser)` + 把 `cvr/cvr.cpp` 加进源列表，则 **C++ API / ransac / 遗留 C ABI 三层都可用可跑**（示例输出：`outer_radius=40.1295`、`ransac a=3.0 b=2.0`、`C ABI area=200`）。
- 两个坑：① **调用方自己的含中文源文件必须 UTF-8 with BOM 或加 `/utf-8`**，否则 MSVC 按 936 解码会「注释吞掉下一行」并报一堆莫名错误（伴 `warning C4819`）；两个拷走的文件本身带 BOM 没问题。② `cvr_*` C ABI 是 **1 = 成功 / 0 = 失败**，而 `ransac_*` 是 **0 = 成功 / 负错误码**，两套约定不同（已写进 cvr.hpp 注释）。

Halcon_SoftwarePackage/             → 扩展包（沿用现有包，勿新建）
  ├── def/Halcon_<Module>.def       → 算子注册（每模块一个文件）
  ├── source/Halcon_<Module>.cpp    → supply 层（参数读取 + 调核心/第三方库 + 输出）
  ├── source/Halcon_SoftwarePackage.c → CH<op> 包装函数（H<op> → supply）
  ├── include/Halcon_SoftwarePackage.h → H<op> 声明
  ├── HDict/                        → 独立静态库 hdict_core（dict 句柄容器，见本节末）
  ├── Params/                       → 独立静态库 hparams_core（hdev LoadParams 复刻，见本节末）
  └── parmsetting/                  → 独立子工程 parm_ui（ImGui+GLFW 参数配置窗口，见本节末）
```

**模块 ↔ 实现位置（现状，新增算子时照此对齐；分流判据见 §7）**：

| 模块 | 算子数 | 实现位置 |
|---|---|---|
| `Halcon_CVRegion.def` | 38 | 算法在 `cvr_core`（`cvr::`，59 处调用），supply 只做参数搬运（2026-10-13 新增 `cv_shape_trans_ex`） |
| `Halcon_Ransac.def` | 1 | 算法在 `cvr_core`（`ransac::ransac_run`） |
| `Halcon_OpenCV.def` | 43 | 直接写在 supply（`cv::`）；唯一例外 `cv_measure_*` 复用 `cvr::cvr_measure_pos` |
| `Halcon_Math` / `Sqlite` / `Modbus` / `Spdlog` / `Mysql` | 11/5/14/20/3 | 直接写在 supply（muparser+Eigen+armadillo / sqlite3 / libmodbus / spdlog / libmysql） |
| `Halcon_Dict.def` | 15 | `hdict_core`（`HDict` 句柄，11 个 `hdict_*`）+ `hparams_core`（`HParam` 句柄，`param_*` / `load_param` / `json_to_param`），supply 只做参数搬运；例程 `examples/hdict_demo.hdev` |
| `Halcon_ParmUI.def` | 1 | `parm_ui`（`parmsetting/` 子工程：ImGui+GLFW 参数配置模态窗口），直接写在 supply（`Hparm_ui_show` 只包 `parm_ui_json()`）；例程 `examples/parm_ui_show.hdev` |
| `Halcon_OpenVino.def` | 4 | `yolo_core`（`OpenvinoLoadModel`/`yolo_seg_detect`）+ `seg_core`（`semseg_load_model`/`semseg_predict`），supply 只搬字典（**HALCON 原生 dict**，边界桥 `HDictObj::NativeDict`） |
| `Halcon_TensorRT.def` | 2 | `seg_core` 的 TensorRT 后端（`seg::TrtModel` / `seg_capi` 的 `seg_trt_*`）：ONNX → engine 编译 + 同目录缓存（文件名带模型指纹/显卡 CC/精度/TRT 版本）；推理策略与 OpenVINO 后端共用 `seg::predict_with`。例程 `examples/semseg_trt_demo.hdev`。TAG `0xC0FFEF00`，TensorRT DLL 走 `/DELAYLOAD` |

**「cv_region 合并成单头 + 单 cpp」——已于 2026-09-27 执行完成（实测数据存档，勿重复测量）**：

- **结果**：`include/cvr/cvr.hpp`（945 行，唯一公开头）+ `src/cvr.cpp`（4463 行，唯一实现），旧 12 头 + 15 源全部删除；`add_library(cvr_core STATIC src/cvr.cpp)`；扩展包/测试的 include 统一为 `#include "cvr/cvr.hpp"`。合并方式：脚本机械拼接（去 `#pragma once`/内部 include、顶层标准头提到文件头、条件块内 include 原地保留、每段加「原 xxx 文件」横幅）。
- **校验做法（改这个库时必须复用）**：① 新旧文件「全部 `cvr_*` 标识符集合」做 `comm` 比对，必须**零丢失**；② `#if/#endif` 配对数必须与旧集合相等（本次 10/10）；③ 全量例程回归 + 独立单测 + DLL 体积对比，三者与合并前一致才算过。
- **实测代价**：① 增量编译 **1s → 整 TU 重编**（单 TU 编译约 14s，整包构建 17s）；② 单 TU 的 `cvr.obj` **10,352 KB**（旧 11 个 obj 合计仅 2010 KB），`cvr_core.lib` **2.3 MB → 15.2 MB**（单 obj + 库索引），但**最终 DLL 1,085,952 字节（比合并前还小 1.5 KB）**——链接期 `/OPT:REF` 仍会剔除未引用函数，`cvr_c_api` 死代码探针依旧为 0；③ 曾试加 `/Gy`：obj/lib/DLL **完全无变化**，故不需要（结论已写进 `cv_region/CMakeLists.txt`）；④ Eigen/muParser 现在进入 region 部分的每个编译单元；⑤ OpenCV 桥折成 `#ifdef CVR_WITH_OPENCV` 段（`cvr.hpp` 里 `<opencv2/core.hpp>` 在该段内，不定义宏时头文件不依赖 OpenCV——**这条必须守住**，否则所有 consumer 被强制要求 OpenCV 头）。
- **踩过的坑（改单文件库时会再遇到）**：
  1. `ransac::ExprInvalid` / `ExprBudgetExceeded` 原本是经 `ransac_core.h → model_expression.h` **传递**给 supply 的（供 `catch` 按类型映射错误码），折叠成单头时若只搬 `CoreOptions/CoreResult/ransac_run` 就会编译失败 → 消费端要用的异常类型**必须放公开头**（它们不依赖 muparser，无害）。
  2. 内部头（`optimizer.h` 等）里的 `#include "cvr/..."` 必须删掉，否则指向已不存在的小头。
  3. 判定「条件编译里的 include 是否安全」要按 `#if` 嵌套深度处理，不能把所有 `#include <...>` 都提到文件头（`<opencv2/core.hpp>` 一旦被提出 `#ifdef` 就破坏可选依赖）。

**同一份 `cvr.cpp`/`cvr.hpp` 还编了一个 Python 包（`cv_region/python/`，pybind11 + scikit-build-core，`import cv_region`）** ⇒ **改核心库后两边都要验**：

- `python -m pytest cv_region/python/tests`（42 项，关键数值与 C++ 侧同一套口径；`contlength` / `shape_trans('convex')` 的口径变更都钉在这里，跑在仓库根目录）
- 重出 wheel：`pip wheel --no-build-isolation -w cv_region/python/dist ./cv_region/python`（本机已装：工作区 `.venv`、系统 Python 3.10/3.14）
- 该包**与 HALCON 无关**（不需要 license、不需要 HALCON 安装），是本仓库里唯一能在命令行完整跑通测试的消费方 —— 核心库改动后先靠它回归。翻译场景的用法见 skill `halcon-extension-operators` §3.5。

**三层命名**（缺一不可，名字必须对应）：DEF 物理名 `CHcv_union2`（`cv_union2<- CHcv_union2[...]`）→ 包装函数 `CHcv_union2`（.c 中 `return Hcv_union2(ph);`）→ 实现函数 `Hcv_union2`（模块 cpp；OpenCV 模块实现函数带 C 前缀 `HCcv_xxx`，对应 `Ccv_xxx`）。

**参数全开放约定**：算子可调参数尽量全开放（默认值与底层库一致）。图像/滤波/矩阵类用控制参数按位传满；特征检测/匹配/变换估计类（orb/sift/akaze/bf_knn/affine_partial/rigid）**参数多（≥5 个可选）时用 dict 键传入**，未设键取默认（写法见 §3「dict 输入输出约定」）。

**基础算子一律「原本原封装」（1:1，2026-10 起强制）**：只要算子是一个库函数/原生算子的**薄封装**（`cv::sepFilter2D`、`cv::getGaussianKernel`、`cv::threshold` 这类单调用算法），就**照抄原接口**，不要自由发挥：
- 参数**名字、个数、顺序、默认语义跟原库一致**（OpenCV 模块用 OpenCV 的名字：`ksize`/`sigma`/`ddepth`/`kernelX`/`kernelY`/`delta`/`borderType`；HALCON 域算子用 HALCON 的名字，如 `measure_pos` 的 `Sigma`/`Transition`）。把 Point 按包内既有惯例拆成 `anchorX`/`anchorY` 是允许的（一致性优先）。
- **不发明新模式/枚举/别名**：别给 `getGaussianKernel` 加 `KernelShape='row'|'col'|'2d'`，别内置外积/镜像/归一化等"顺手增强"；库没有的取值就不要编进 `value_list`。
- **不额外收紧**：库接受的合法用法就要能跑（例：`sepFilter2D` 两个核可以都传同一个列向量——这是 OpenCV 惯用法，别加"kernelX 必须 1×N"的限制）。只保留两类校验：① HALCON 类型系统强制的映射（核只能以 `real` 图像传入、深度要映射到 HALCON 图像类型）；② 库会**静默出错**的误用（如给 sepFilter2D 传二维核）。报错取值范围也要跟库一致。
- 想要更强能力（行向量核、二维核、预计算……）就用**包内已有算子组合**（如 `cv_reshape`）或另开新算子，不要在原算子里加开关；要改已有算子的行为必须先问用户。
- 一句话判据：**读 OpenCV/HALCON 官方文档的人能 1:1 对上参数**；对不上就是自由发挥，要重做。

### 复用积木：`hdict_core` / `hparams_core`（2026-10-10 接入，**完全脱离 HALCON 可独立用**）

两块纯 C++17 静态库，只依赖 STL / nlohmann，**已 `target_link_libraries` 进扩展包** ⇒ supply 层直接 `#include` 就能用，
不必绕任何 `cv_*` 算子；同时各自是独立子项目（根 `CMakeLists.txt` 里 `add_subdirectory`），可单独构建 + `install`，
外部工程 `find_package` 复用。

| 库（ALIAS） | 目录 | 头 | 干什么 | 单测 |
|---|---|---|---|---|
| `hdict_core`（`hdict::hdict_core`） | `HDict/` | `hdict_core.h` | 复刻 HALCON `dict` 的**句柄语义**键值容器：`DictPtr`、`set/get_dict_tuple`、`set/get_dict_object`（对象走 `std::any`）、子 dict、`key_exists` / `get_dict_param_keys`。`Dict` 内嵌 `std::shared_mutex`（写 `unique_lock` / 读 `shared_lock`）**天然线程安全** | `HDict/tests/test_hdict.cpp` |
| `hparams_core`（`hparams::hparams_core`） | `Params/` | `hparams_core.h` | 复刻 hdev `LoadParams` 的**递归 JSON 参数装载**：`LoadParam(parmSetting, level, defaultValue, competence, type, limit)` ——「查不到就写默认值并自注册」，含 bool 纠偏、`int[]/float[]/string[]` 切分与 dict 展平 | `Params/tests/test_params.cpp` |

- **选型**：要「dict 句柄 / 线程安全键值容器」→ `hdict_core`；要「hdev 那套参数装载语义」→ `hparams_core`。
- **零拷贝要点（hdict_core）**：大对象一律装 `std::shared_ptr<T>`（写 `set_dict_object_shared`，读回 `get_dict_object_as<std::shared_ptr<T>>`），set/get 只动引用计数；手上有右值就用 `nlohmann::json&&` / `std::any&&` 重载 move 进去；`take_dict_object` 可零拷贝取走所有权。⚠️ **`Dict` 含 mutex 不可拷贝**，值拷贝必须走 `copy_dict()`；`get_dict_tuple` 遇「子 dict 当 tuple 取」**抛异常**（不再静默返回空 json）。
- **并发边界**：单次调用是线程安全的，但「先 `key_exists` 再 `set`」这类**组合**仍有 TOCTOU，需要调用方自己再加锁。
- **产物**：整包构建时一并编出 `bin/hdict_core.lib` / `bin/hparams_core.lib`（跟 `cvr_core` 一样随包走）。
- **整包跑测试**：根工程默认 `HALCON_PACKAGE_LIB_TESTS=ON`（顶层 `enable_testing()`）⇒ 整包构建会连带编出 `bin/test_hdict.exe` / `bin/test_params.exe`，直接 `ctest --test-dir build -C Release`（实测 2/2 passed）。不想要就 `cmake -DHALCON_PACKAGE_LIB_TESTS=OFF`。
- **单独验证 / 复用到别的工程**：`cmake -S HDict -B <tmp> -DHDICT_BUILD_TESTS=ON`（`Params` 用 `-DHPARAMS_BUILD_TESTS=ON`）→ 跑 `test_hdict` / `test_params`；`cmake --install <build> --prefix <pfx>` 后外部 `find_package(hdict_core CONFIG REQUIRED)` / `find_package(hparams_core CONFIG REQUIRED)`，头在 `include/hdict/hdict_core.h`、`include/hparams/hparams_core.h`（`json.hpp` 随库一起装）。
- 铁律适用：**新增独立库才新建目录**；这两块的改动**不要**塞进 `cvr.cpp`（与 `cvr_core` 无依赖关系）。
- **已在扩展包里封装为算子**（2026-10-10，模块 `Dict`：`def/Halcon_Dict.def` + `source/Halcon_Dict.cpp`，共 12 个）：
  `hdict_create/copy/set_tuple/get_tuple/set_object/get_object/set_subdict/get_keys/key_exists/key_kind/remove_key`（`HDict` 句柄，TAG `0xC0FFEEE0`）
  + `param_create/load_param/json_to_param/param_to_json`（`HParam` 句柄 = json 参数树，TAG `0xC0FFEEF0`；`json_to_param` = `ParamTree(json)` 构造、`param_to_json` = `to_json()`，一对双向搬运）；例程 `examples/hdict_demo.hdev`（`hrun -P` 通过）。
  两个句柄持有的容器（`Dict` / `ParamTree`）都内嵌 `std::shared_mutex` ⇒ **多线程共享同一句柄安全**（但"先查后写"这类复合操作仍非原子）。
  `hparams_core` 提供了两个入口：无状态纯函数 `LoadParam(json&, ...)`（调用方保证 json 独占）与带锁的 `ParamTree`（`load` 写锁 / `snapshot`·`to_json` 读锁）。

### 子工程：`parm_ui`（`parmsetting/`，参数配置窗口）

独立 CMake 子工程（Dear ImGui v1.92.9b + GLFW 3.4 静态链入，纯 C 接口 `include/parm_ui.h`，**与 HALCON 无关**）：
传一份参数 JSON + 当前权限等级 → 弹**模态配置窗口**（按节点 `Type` 自动生成控件）→ 返回改完的 JSON。

- **接入主包**：根 `CMakeLists.txt` 里 `set(PARM_UI_FETCH_DEPS/PARM_UI_BUILD_DEMO/PARM_UI_BUILD_TESTS OFF)`
  + `set(PARM_UI_DEPS_DIR <包根>/parmsetting/third_party)` + `add_subdirectory(parmsetting)`；
  include 加 `parmsetting/include`、链 `parm_ui`、POST_BUILD 拷 `parm_ui.dll` 到包输出目录。
  三方源码离线放 `parmsetting/third_party/`（`glfw/`+`imgui/`，被它的 `.gitignore` 忽略；离线来源 = `parmsetting/build/msvc/_deps/{glfw,imgui}-src`）。
- **选入口**：只包 `parm_ui_json()`（内部自建 UI 线程 / 任意线程可调 / 只有当前线程阻塞到关窗）。
  `parm_ui_json_inline()` 要求调用线程自己跑完整 UI 循环、`parm_ui_json_async()` 是回调语义 ⇒ 都不适合算子。
- **算子** `parm_ui_show (::Json,Competence:JsonOut,Cancelled)`（薄封装 1:1：`in_json`→`Json`、`competence`→`Competence`、
  返回串→`JsonOut`、`*cancelled`→`Cancelled`）：`Json` 走 `HGetPElemS(CONV_NONE)` **零拷贝**读（长 JSON 别用 HGetSPar 的定长拷贝路径）；
  错误码 `31000`（失败，文本取 `parm_ui_last_error()`）/ `31001`（Json 非单串）；DEF `process_mutual: true`。
- **行为（实测）**：保存 → `JsonOut` 是改完的 JSON（**空白按 JSON 语义规范化**，值与键顺序不变）、`Cancelled=0`；
  取消 / × → `JsonOut` 是**输入原文副本**（原文空白保留）、`Cancelled=1`（别写回文件）。
- **无人值守测试**：库自带环境变量 `PARM_UI_SMOKE_MS=1200`（窗口 N ms 后自动关闭，默认等同取消）、
  `PARM_UI_SMOKE_SAVE=1`（自动关闭时走【保存并关闭】）⇒ `hrun` 里能跑通全流程。

## 2. DEF 文件规则（出错率最高的地方）
   > **value_list 不要写双引号**：`value_list: a,b,c;`（带引号虽能过 hcomp，但 HDevelop 的建议值提示会带上引号，也与 HALCON 官方 .ref 写法不一致）。

**编码**：UTF-8 **无 BOM**、首行不能是空行（否则 hcomp 报 "operator declaration expected"）。
**签名格式**：`算子名<- CH物理名[输入对象:输出对象:输入控制:输出控制]`；全控制参数（无对象）用 `[::In1,In2:Out1,Out2]`（两个冒号开头）。
**参数声明块顺序必须严格 = 签名顺序**：全部输入对象 → 全部输出对象 → 全部输入控制 → 全部输出控制。新参数追加在段末尾。
**控制参数必填**：`default_type`（handle/integer/real/string）、`sem_type`、`multivalue`；tuple 用 `multivalue: true`。
**枚举/宏参数（两条路线，择一）**：
- **能拿到符号名就透传字符串**：底层 SDK/协议本身用符号名（GenICam 节点名、SDK 的 `SetXxxByString`）时，DEF 写 `type_list: string` + `value_list: Mono8,Mono10,Mono12;`，supply 把字符串原样交给 SDK（海康 MVS：`MV_CC_SetEnumValueByString(handle, strKey, strValue)`，`MvCameraControl.lib` 已导出该符号，配套 `MV_CC_GetEnumEntrySymbolic` 可列举符号名），**不自建映射表**。HDevelop 参数窗口据此给出下拉选择，用户直接选中符号名。
- **底层只认整数**（OpenCV flags 等）：DEF 写 `type_list: string,integer`，supply 用 `read_enum_param`（先按字符串取，表映射失败再按数值字符串/整数解析）。映射用小表线性查找（≤16 项，比哈希表快），大小写不敏感；Threshold 类可 "|" 组合（"binary|otsu"）。实现样例：`source/Halcon_OpenCV.cpp` 的 `enum_from_string`/`fetch_str`/`fetch_long`/`read_enum_param`。
- **两条路线别混用**：一旦写了 `value_list`，HALCON 在校验层就强制取值集合，supply 的大小写不敏感/别名/"|" 组合全部失效（见下）。

**`values` vs `value_list`（HALCON 24.11 实测）**：
- `values:`（**建议值**）**不校验**：`dyn_threshold` 的 `Offset` 传列表外的 `6.0` → 接受。
- `value_list:`（**完整允许值**）**强制校验且区分大小写**：`LightDark` 传 `'bogus'` → `1302 / 21000 Wrong value of control parameter 2`；`'Dark'` 同样被拒，只有 `'dark'` 通过。
- `type_list` 里没有 `string` 时传字符串一律报错：`Offset`（`type_list: integer,real`）传 `'6.0'` → `1201 Wrong type of control parameter 1`。**HALCON 不做字符串→数值自动转换**，所以"用字符串选择"的前提是该参数 `type_list` 含 `string`。
- `read_enum_param` 的双分支必须保留：`type_list: string,integer` 时整数可能以 `INT_PAR` 到达（`HGetSPar(STRING_PAR)` 失败 → 回落整数分支），数值形式的字符串也要用 `strtol` 兜住。
- `get_param_info` 在 24.11 仍存在但**返回空 tuple**，别指望它读 DEF 槽位做校验或生成文档。

**tuple 类型**：坐标/数值 tuple 参数若声明 `type_list: real`，传整数 tuple 会报 1203「Wrong type of control parameter」（HALCON 在校验层就拒）。要兼容整数字面量：DEF 用 `type_list: real,integer`，supply 用 `HGetPElemD(ph, par, CONV_CAST, ...)`（CONV_NONE 不转整型）。
**默认值**：`default_value` 仅供 C/C++/Python 接口，HDevelop 调用必须传满全部参数（见 §6）。
**multivalue 三态**（手册 §2.3.5）：`false` = 恰好 1 个值；`true` = 必须传 tuple；`optional` = 两者皆可。**输出参数可能返回 0 个值时（如 select 类可能空结果）必须 `true`/`optional`**。
**图像对象参数**也要写 `type_list`：支持的像素类型清单 `byte,int1,int2,int4,real,uint2,int8,cyclic,direction,complex,any`（控制参数的 type_list 是允许的 C 类型）。不匹配 type_list 的图像应返回 `H_ERR_WIT`。
**value_number / assertion 槽**（手册 §2.3.15/16）：可写参数个数/取值约束表达式（运算符 `== != < <= > >= && || + - * / %`，函数 `odd even length number width height`），如 `value_number: Param2 == 3;`、`assertion: 0 <= Param2 && Param2 <= 255;`——这是把「参数个数/取值校验」前置到 DEF 层的唯一手段，配合 §8 的 .num 库能减少静默跳过。
**parallelization 槽**（手册 §2.2.13）：**不写时的默认假设 = 算子可重入、必须在调用线程本地执行、不做自动并行化**。supply 里有 static/全局状态（spdlog logger、连接缓存等）**不可重入**时，必须声明 `process_mutual: true;`（同算子互斥，防并发重入）；只有真能被自动并行且补了 `costs_weight`（每个输入控制）/`postprocessing`（每个输出控制）时才写 `method: split_tuple` 之类。本项目 spdlog/sqlite/modbus/mysql 模块一律按不可重入对待。
**文本规则**（手册 §2.4）：槽内 ASCII `;` 官方转义法是反斜杠 `\;`（全角；也行，二者取一全文统一）；`'string'`= 代码串、`` ``text'' ``= 一般引用；`\OpRef{算子名}` / `\ParRef{参数名}` / `\ValRef{值}` 在 HTML/PDF 里生成超链接（ASCII 版忽略），写跨算子引用时优先用。
**sem_type 用标准值**（手册 §2.3.3 + 附录 B）：坐标/几何组合类型有规定参数顺序（如 `rectangle2.center.y/.center.x/.angle.rad/.hwidth/.hheigth`、`circle.center.y/.center.x/.radius`），自定义 sem_type 会丢掉 HDevelop 的语义提示。
**帮助文档**：①每个参数块可加 `description.english: 描述;` 槽（hcomp 生成 HTML 参数说明；**每块至多一条**，重复会让 hcomp 静默跳过整页生成）；②`short.english` 渲染在 F1 帮助页 Name 节——写 2~4 句详细用法（功能+对应库函数/输入约束/关键参数/注意事项），这是短头格式下唯一可用的"长说明"渠道；③算子级 `description.english`/`example.trias`/`attention`/`see_also` 槽在短头格式下 hcomp 不接受或不在 HTML 渲染，别用。

## 3. Supply 层约定（`source/Halcon_<Module>.cpp`）

**关键规则**：
1. `HGetXxx`/`HNewRegion`/`HCopyObj` 等宏是语句不是表达式（内部带 `return Herror`），只能用在返回 `Herror` 的函数里；返回指针/bool 的 helper 一律直接调 `HP*` 函数（`HPGetObj`、`HPGetComp`、`HPGetFRL`、`HPGetCPar`、`HPGetCParNum`）。
2. 读 region：`HGetComp(ph, obj_key, REGION, &region_key)` + `HPGetFRL(ph, region_key, &hrl)`（零拷贝指针，只读）。注意区分（手册 §5.1.3/5.2.1）：`HGetRL`/`HGetDRL` 是**拷贝**语义，必须先 `HAllocRLTmp`/`HAllocRLNumTmp` 分配（数据可改写，`H_ERR_WRRLN2` = 弦数不够，需 `HIncrRL` 扩容后重分配）；`HPGetFRL`/`HGetFDRL` 是零拷贝只读。别混用——对没分配的 Hrlregion 调 HGetRL 直接溢出。
   **读图像通道**（手册 §5.1.4/5.2）：`HGetComp(ph, obj_key, IMAGE1, &img_key)`（`IMAGE_INDEX`=1、`IMAGE2`=2…，`REGION`=0）+ `HGetImage(ph, img_key, &img)` → `img` 是 `Himage`：`kind`（像素类型宏 `BYTE_IMAGE/FLOAT_IMAGE/INT2_IMAGE/UINT2_IMAGE/INT4_IMAGE/INT1_IMAGE/CYCLIC_IMAGE/DIR_IMAGE/COMPLEX_IMAGE/INT8_IMAGE/VF_IMAGE`）、`width/height`、`pixel.b/.f/.s/.l/.u` 联合体（**只读指针**）。按像素类型 `switch(img.kind)` 分派；不支持的类型返回 `H_ERR_WIT`。
   **按域遍历像素**（只处理 domain 内像素，手册 §3.8 要求）：`for (i=0; i<region->num; i++) for (l=CB(region->rl,i,img.width); l<=CE(region->rl,i,img.width); l++)` 访问 `img.pixel.b[l]`（`l` 是线性坐标，宏 `HLinCoor(row,col,width)` 换算）。
   **多通道**：`HNumOfChannels(ph, obj_index, &nch)`（首参数专用，已 HCkP）或 `HPNumOfChannels(ph, par, o, &nch)`；`HAllComp(ph, obj_key, img_key, img, i){...}` 宏循环所有通道（只读指针，**region 处理放通道循环外**，否则每通道重复算一遍，手册 §5.3.2 警告）。泛型逐像素读写可用 `HDFImage(val, img, l)` / `HImageFD(img, val, l)`（double 中转，性能差，见手册 §6.1.3）。
3. 写 region：`HAllocRLNumTmp(ph, &hrl, n)` + 填 `is_compl/num/num_max/rl[]` + `HPNewRegion(ph, hrl)` + `HFreeRLTmp(ph, hrl)`。`HNewRegion` 宏 = `HCkP(HPNewRegion(...))`（自动查错）；`HPNewRegion` 是裸函数要自己处理返回值。**循环里每调一次就往输出参数 append 一个对象，输出对象 tuple 就是这么产生的**（region 算子配合 `HAllObj/HAllReg` 遍历输入 tuple）。
   **写图像**（输出图像对象，手册 §5.4/§6.1.3）：滤波类——循环内 `HCkP(HCrImage(ph, img_key_in, 1, img_in.kind, w, h, &key_out, &img_out))`（建输出矩阵并与输入关联去重，index=1，一个输入要出多个矩阵时递增）→ 填 `img_out.pixel`（只填域内，域外未定义）→ `HCopyObj(ph, obj_key_in, par, &obj_out)` → `HDefObj(ph, obj_out, key_out, IMAGE1)`（region 随输入继承）。从零生成类——`HCrObj(ph, par, &obj_key)`（建空对象：region 为空、无通道）→ `HNewImage(ph, &img, BYTE_IMAGE, w, h)`/`HCrImage` 填像素 → `HDefObj` 装通道 → `HPutRect(ph, obj_key, w, h)`（全图矩形域）或 `HPutDRL(ph, obj_key, region, &k)`（自定义域）。像素数据在 temp buffer 里时 `HPutImage/HPutDImage` 必须 `copy=true`；`copy=false` 塞进去的内存必须是 `HAlloc` 来的，否则释放时崩溃。
4. 读数值 tuple：`HGetPElemD(ph, par, CONV_CAST, &ptr, &n)`（CONV_CAST=1 接受整数字面量）。四个转换档（手册 §5.5.1）：`CONV_NONE` 不转 / `CONV_CAST` 强转（小数直接截断）/ `CONV_IDNT` 仅当 double 无小数部分才转 long（可逆，**读整数参数最安全的档**）/ `CONV_RND` +0.5 取整。整数版 `HGetPElemL`。
   **混合类型 tuple**（HDevelop 里 `[1, 2.5, 'x']`，MIXED_PAR）：`HGetPPar(ph, par, &hcarr, &n)` → `Hcpar` 数组，每项 `.type`（LONG_PAR/DOUBLE_PAR/STRING_PAR）+ `.par.l/.d/.s`；或通用 `HGetPElem(ph, par, &e, &n, &type)` 拿到 `void*` + 类型码再 switch（手册 figure 5.27）。**固定个数单值**：`HGetSPar(ph, par, DOUBLE_PAR/LONG_PAR/STRING_PAR, &val, 1)`（个数不符直接报错退出；Hcpar 版 `HGetCPar`）。
5. 读字符串 tuple：`HGetPElemS(ph, par, CONV_NONE, &arr, &n)`；**读字符串参数前必须先 `HAllocStringMem(ph, 1024)`**（且每算子只调一次，多次调用会泄漏 temp memory）。
   **handle 参数**：`HGetCElemH1`（单个）/`HGetCElemH`（全部）/`HGetCElemHN`（指定 N 个，不符即报错）——返回 handle 内数据指针数组，算子结束自动释放。
6. 读全局变量：`HAccessGlVar(ph, HGWidth, GV_READ_INFO, &ival, 0.0, nullptr, 0, 0)`——整型全局必须用 `INT4_8` 缓冲接。
7. 写输出 tuple：`HPutElem(ph, par, ptr, n, DOUBLE_PAR/LONG_PAR)`（拷贝语义）；整数用 `INT4_8`。注意 `HPutPElem`/`HPutPPar` 是**引用语义**：数组必须 `HAlloc` 永久分配、传完不许释放。混合类型输出用 `HPutCPar`（Hcpar 数组，每项自带类型）；**handle 数组输出**用 `HPutElemH(ph, par, arr, n, HHandleInfo)`——所有权转给输出参数，出错也**不要**自己清，HALCON 清输出变量时自动释放。
8. 写字符串输出：`HPutElem(ph, par, &msgOut, 1, STRING_PAR)`——必须 `char**`（`char* msgOut = buf; &msgOut`）。
9. 错误码：优先返回标准宏（手册附录 A）——类型错 `H_ERR_WIPTn`（1201 起，n=参数号）、个数错 `H_ERR_WIPNn`、取值错 `H_ERR_WIPVn`（1301 起）、图像类型错 `H_ERR_WIT`；都不够用时自定义 > 10000 且返回前 `HSetErrText`（消息会在下次 get_error_text 后被重置）。包装第三方库错误文本用 **`HSetExtendedErrorInfo(F)`**（`HError.h`，手册 §3.7.2）：线程局部、可带第三方错误码、经 `get_extended_error_info` 查询、会拷消息副本——比 HSetErrText 更适合 sqlite/modbus/mysql 的 errmsg。
10. 无输入对象的生成类算子（gen_*）不调 `HCkNoObj`。
11. **参数编号**：每类参数（输入对象/输出对象/输入控制/输出控制）各自从 1 开始编号，supply 里的 `par` 都是类内序号。
12. **HCkP 宏族别再包 HCkP**（手册对每个接口都有警告）：`HGetObj/HGetComp/HGetImage/HGetRL/HNewRegion/HCopyObj/HCrObj/HDefObj/HPutDRL/HDupObj/HGetPElemX/HGetCPar/HGetSPar/HGetCParNum/HGetObjNum/HAllocStringMem` 宏内部已查错；**例外**：`HCrImage/HRLDecomp/HIncrRL/HP*` 裸函数必须自己 `HCkP`。
13. **HCkP 中途退出不释放 `HAlloc`（永久）内存**（手册 §5.6.1 警告）——大缓冲一律用 `HAllocTmp`/`HAllocLocal`，出错也自动回收。
14. tuple 输入对象循环可用宏（手册 §5.3/6.1）：`HAllObj(ph, par, obj_key, i){...}`（按参数号遍历对象）/`HAllReg(ph, &rl, i){...}`（region-only）/`HAllSegm`（region+通道）；select 类「原样转发选中对象」用 `HDupObj(ph, i)`（只加引用计数，几乎零成本，优于 HCopyObj）。图像输出类算子（滤波等）用 `HAllFilter` + `HCrImage`（自动建输出矩阵并与输入对象去重关联）。
15. 包级初始化：可选 `extern HUserExport Herror HXPkgMain(Hproc_handle)`（手册 §3.4）——包加载时被 HALCON 调用一次，用于建 mutex、初始化第三方库（OpenCL 等扩展也要求在其中做加载期初始化）。16. **supply 绝不能让 C++ 异常穿出 C ABI**：只要用了 halconcpp（`GetDictObject` / `SetDictTuple` / `GetImagePointer1` / `GenImage1` / `SetDictObject` …）或任何会抛的库，就给整个算子加 **function-try-block**（`Herror f(...)\ntry { … } catch (…)`；**不改函数体缩进、diff 极小**）：
    ```cpp
    catch (HalconCpp::HException &e) { const Herror c = e.ErrorCode(); return (c == H_MSG_TRUE) ? 30050 : c; }
    catch (const std::exception &e) { HSetErrText(const_cast<char *>(e.what())); return 30051; }
    catch (...)                       { HSetErrText(const_cast<char *>("<op>: unknown C++ exception")); return 30052; }
    ```
    **原因（2026-10-15 实测血泪）**：`cv_orb_detect` 裸调 halconcpp，输入不对时抛 `HException`（`_ThrowInfo` 在 halconcpp.dll）；
    **hrun/CLI 宿主兜得住**（12 条错误输入全不崩），但 **HDevelop 下异常会逃到 GUI 层 → `std::terminate` → `abort()` → 闪退**
    （事件日志 `0xe06d7363` + `0xc0000409`，故障模块是 hcanvas.dll / halcon.dll，**根本不是我们的 DLL，极易误判**）。
    已按此加固：`Halcon_OpenCV.cpp` 的 remap / orb / akaze / sift / bf_knn / affine_partial2d / rigid_2d + `Halcon_Dict.cpp` 的 json_to_param。
**dict 输入输出约定**（2026-11-25 起：算子接 **HALCON 原生 dict**，与 halconLite 扩展包接口一致；样例 `source/Halcon_OpenCV.cpp` 的 `HCcv_orb_detect` / `HCremap`）：

DEF 侧：算子退化为**只有一个 handle 控制参数** `[::DictHandle:]`（`default_type: handle; sem_type: handle; type_list: handle; multivalue: false;`），键清单不写进签名。

Supply 侧：用 `include/Halcon_DictObject.h` 的 **`HDictObj::NativeDict`** 边界桥（原生 dict ⇄ 内部 `hdict_core::Dict`），**不要**再手搓 `HGetPPar` + `HTuple` 那套：
```cpp
HDictObj::NativeDict native(proc_handle, 1);   // 1 = 字典输入控制参数号
if (!native.ok()) return H__LINE__ * 10000;    // 非 handle / 不是 dict 句柄
DictPtr d = native.dict();                     // 之后照常用 hdict_core API 读写
// ... 算法本体（cv_flow / yolo_capi / seg_capi 都吃 DictPtr）
return H_MSG_TRUE;                             // native 析构时把新增/改动的键回写进调用方 dict
```
- **桥的语义**：进入时把原生 dict 的键搬成内部 Dict（元组 ⇄ json，对象 ⇄ `shared_ptr<HObject>`，子 dict / 句柄值不搬）；退出时只回写**新增的键**与**值被改过的键**（`tupleSnap_` 比对 json 文本），调用方原样塞进来的对象键不重复写，`HDictObj::WriteObject` 产出的对象（`HDictNativeObjectRef`）一定回写。
- **坑（实测）**：① `HTuple` 空值参与拼接**仍是空**（`HTuple() += HTuple("x")` → 长度 0），构造字符串数组必须首元素直接赋值，再 `TupleConcat`；② `get_dict_param(dict,'keys',[],Keys)` 可用，但 `'key_kind'` / `'key_dim'` / `'default_view'` 在 24.11 **不支持**（报 1302）——判类型就靠 `GetDictTuple` / `GetDictObject` 谁抛异常；③ 算子产出的 Region 数组经 `SetDictObject` 写进**调用方 dict** 后确实跨调用存活（已用 `yolo_seg_detect` 的 `BoundingBoxes`/`ClassLabelImage` 实测）。
- **适用判据**：可选参数多且全开放（≥5 个，如 orb/sift/akaze 的 8 个检测参数）、或要一次传多张图（remap 的 InputImage/OutputImage/MapX/MapY 4 张）。参数少仍用普通控制参数按位传。
- **收益**：签名不随开放参数膨胀；键可后加（向后兼容）；输入输出合一，HDevelop 端一个 dict 变量往返；图像经 dict 传 → `GetImagePointer1` 拿指针直接包 `cv::Mat` 零拷贝（输出图也可以这样反向写回）。
- **代价（必须知道）**：① **键名写错不报错**——try/catch 兜底后静默取默认，不会变成无效行，§6 那套 `hrun -P` 定位手段对 dict 键失灵，排错只能靠 supply 日志；② 失去 HDevelop 参数静态校验和 F1 参数表，键清单/默认值必须写全在 `short.english` 里；③ `.L()` 取整、`.D()` 取实数，类型不符抛异常；④ 中文键名虽能编译（`u8"..."`，源文件须 UTF-8 BOM），但**一律用英文键**（`InputImage`/`OutputImage` 这类），便于迁移到别的容器和外部语言调用；⑤ 借包的 HTuple 只在当前算子调用内有效，别存进 static/helper 跨越调用边界。

**新增句柄类型步骤（TAG 编码，照抄 `include/Halcon_Def.h` 现有四个模块）**：
1. **先查 `README.md` 末尾「句柄 TAG 分配表」领一个空号**——TAG 池（0xC0FFEE 主区段 + 0xDEADBE/0xBAADF00D/0xCAFEBABE/0xFEEDFACE 备用区段）**公司内跨扩展包共用**，领号后立刻把用途记回表里。
2. 在 `include/Halcon_Def.h` 仿照现有 `#pragma region` 加一组：`H_<模块>_TAG`（领的号）/ `H_<模块>_SEM_TYPE`（类型名字符串）宏 → `<模块>HUserHandleData` 结构体 → 静态析构函数（关连接/释放资源 + `HFree(ph, data)`）→ `const HHandleInfo <模块>HandleTypeUser = HANDLE_INFO_INITIALIZER_NOSER(TAG, SEM_TYPE, 析构, NULL, NULL)` → `Def_IN/Def_OUT<模块>Object` 宏对（输入 = `HGetCElemH1` 按 HHandleInfo 校验类型；输出 = `HAllocOutputHandle` + `HAlloc`）。
3. DEF 参数：`default_type: handle; type_list: handle; sem_type: <模块>`；supply 里用 `Def_IN<模块>Object(1, data)` / `Def_OUT<模块>Object(1, data)`。
4. ⚠️ **TAG 撞号的后果**：`HGetCElemH1` 按 TAG 校验，撞号后 A 模块句柄会被 B 模块算子接受 → 按错误结构体解释 → 野指针崩溃。**血泪实例**：Modbus 曾与 sqlite 同号 0xC0FFEE40、Spdlog 曾占大恒相机的 0xC0FFEE80（2026-09 已按表纠正为 0xC0FFEEC0 / 0xC0FFEEA0）——改 TAG 只影响新句柄，handles 不序列化（NOSER）、不跨会话，老 hdev 无需改动。
5. dict 模式（见上）传的是 HALCON 内建 dict 句柄，**不需要**用户 TAG。

## 4. 高频踩坑清单

| 坑 | 现象 | 解决 |
|---|---|---|
| 源文件含中文注释无 BOM | 大量诡异语法错误（C2059/C2614） | 所有 .h/.cpp 保存为 UTF-8 BOM；DEF/hdev 无 BOM |
| 读字符串参数前没 `HAllocStringMem` | 0xC0000005 闪退 | 读字符串前 `HAllocStringMem(ph, 1024)` |
| `HPutElem STRING_PAR` 传 `char*` | 0xC0000005 | 传 `char**`（`&msgOut`） |
| 整数全局用 `double*` 接 | 读到 denormal 垃圾 | 用 `INT4_8` 缓冲 |
| HDevelop 少传参数 | 该行**静默跳过**，输出为空且断言**假性通过** | 传满全部参数；`-d` dump 确认变量真被赋值 |
| 变量类型冲突（同名既 iconic 又 control） | 相关行整段判为无效 | iconic/control 变量名分开 |
| 对象 tuple 字面量 `[R1,R2]` | hrun 判为无效 | 对象 tuple 用 `concat_obj` |
| DEF 用了 BOM / 空行开头 | "operator declaration expected" | 无 BOM、去首空行 |
| 包目录名 ≠ 包名 | 算子加载不到 | 目录名必须等于包名 |
| `HALCONEXTENSIONS` 用正斜杠 | 包加载不到 | Windows 下必须用反斜杠路径 |
| 重建时 DLL 被进程占用 | LNK1104 | 先杀掉残留 hrun/hdevelop 进程 |
| 形态学 SE 参考点当坐标原点 | closing 破坏扩展性 | HALCON 参考点 = SE 质心四舍五入；膨胀用居中 SE 的反射；矩形 SE 从 0 生成再居中 |
| `pow(x,2)` 表达式解析失败 | muparser "Unexpected token pow" | `DefineFun("pow", &my_pow)` 注册 |
| supply 泄漏 temp memory | hrun 弹窗「after procedure X: number of still allocated temp memory blocks: N」，X 会变；阻塞时批量脚本莫名超时 | 两个来源：①`HAllocTmp` 不 `HFreeTmp(proc,ptr)`（**只有 2 个参数**，HALCON 24.11 实测签名；且 HAllocTmp 是栈式，**必须逆序释放**，乱序/提前放后面的块会炸——要任意顺序就用 `HAllocLocal`/`HFreeLocal`；`HFreeUpToTmp(proc,ptr)` 可一次释放到某块为止，**错误返回路径也要释放**）；②**同一算子里多次 `HAllocStringMem`**（proc 只自动释放一块）。每算子开头统一分配一次 |
| `HCkP` 包裹的调用中途出错 | `HAlloc` 永久分配的内存没人释放 → 慢泄漏 | 大缓冲别用 `HAlloc`（出错即漏），用 `HAllocTmp`/`HAllocLocal`（算子结束自动回收，见 §3 规则 13） |
| 对未分配的 `Hrlregion` 调 `HGetRL`/`HGetDRL`/`HGetURL` | 栈/堆损坏、闪退 | 这三个是**拷贝**语义，先 `HAllocRLTmp`/`HAllocRLNumTmp`；只想只读就改用零拷贝的 `HPGetFRL`/`HGetFDRL`（见 §3 规则 2） |
| PS5.1 `Set-Content -Encoding UTF8` 写 DEF | 文件头被加 BOM → hcomp 报 "operator declaration expected" | DEF/无 BOM 文件一律用 `[System.IO.File]::WriteAllLines(path, lines, (New-Object System.Text.UTF8Encoding($false)))` |
| bash 管道里写中文 `-match`/` -ceq` 字面量 | 匹配恒失败（命令文本编码在管道中被损坏） | 中文脚本写成 **.ps1 文件（Write 工具写 UTF-8 再加 BOM）+ `powershell -ExecutionPolicy Bypass -File` 执行**；脚本内中文匹配可靠 |
| PowerShell 函数命名 `FL`/`gp`/`sl` 等 | 函数被内置别名遮蔽（如 `fl`=Format-List），调用返回空 | 函数名避开别名：FindX/GetX 等；赋值前 `Get-Alias <name>` 查一下 |
| `cv::kmeans` 传 flags=1 (PP_CENTERS) | OpenCV 4.12 内部断言 | flags=0 (RANDOM_CENTERS) 稳定；PP 在该版本有此问题 |
| `BFMatcher(crossCheck=true)` 仍调 `knnMatch` | 匹配数恒为 0 | crossCheck 必须走 `bf.match()` |
| 对 object 用 `\|Conn\|` 求长度（`\|...\|` 只对 tuple 有效） | **该变量涉及的所有行**（含赋值它的那行）一并判为无效行、静默 no-op；`hrun -v` 只报「Control variable is not instantiated」，看不出真凶 | 数对象用 `count_obj(Conn, N)`；用 `hrun -P` 列出全部无效行 |
| 用了 24.11 里不存在的 `tuple_strstr` | 该行判无效行（“Error loading … invalid program line”），输出全空 | 字符串查找用 **`strstr(Str, Sub)`**（返回索引 / -1）；HALCON 里并不是所有 `tuple_*` 都有对应名 |
| 想用字符串符号名选枚举，但 DEF 仍是 `type_list: integer` | `1201`/`1302` Wrong type of control parameter，supply 根本收不到 | `type_list: string,integer`（或 `string`）+ 可选 `value_list`；HALCON 不会把字符串转数值 |
| 既写 `value_list` 又指望 supply 里大小写不敏感/别名生效 | 大小写不符直接 `1302`，supply 收不到值 | 二选一：要宽松映射（别名、管道符组合）就别写 `value_list` |
| supply 里裸调 halconcpp（dict 类算子）而输入不对 | **HDevelop 闪退**（事件日志 `0xe06d7363` / `0xc0000409`，故障模块 hcanvas.dll / halcon.dll）；**hrun 下只报错不崩** ⇒ 极难复现、极易误判 | 给算子加 function-try-block（见 §3 规则 16） |
| `Halcon_SoftwarePackage_html` 目标在 MSBuild 里报 `Access violation`（error MSB8066 / warning MSB8065） | 整包构建“失败”，但主库与 help 库其实已生成 | **既有问题**（手工跑同一条 `hcomp -u -R` 命令 exit=0）⇒ 手工 `hcomp -u -R -p<包> -len_US <全部 def>` + robocopy 同步 `doc/html` 即可 |
| dict 里数值类型与算子预期不符（如 `load_param` 返回 **real** 而算子用 `.L()` 读整数） | `cv_orb_detect` 报 `30050` / “unknown extension error”（hrun 下不崩，HDevelop 同样报错） | dict 读整数键统一用 `(int)X.D()`（`L()` 只认整数）；写回时整数必须用 `LONG_PAR`（别用 `is_number()` 一把抓成 `DOUBLE_PAR`，见 §3） |
| HDevelop 实参顺序写错（把**输出**控制参数放到**输入**控制参数前） | 该行判无效、静默跳过、输出为空 → 断言假性通过 | 线性顺序 = `输入对象, 输出对象, 输入控制, 输出控制`；全控制参数算子 = `(输入对象, 输入控制, 输出控制)`，如 `cv_region_features(Regions, Features, Values)`（`Values` 在最后） |
| 无效行「传染」 | 一个变量被非法使用后，所有赋值/使用它的行都判无效，故障面远大于一行 | 先 `hrun -P` 拿到完整无效行清单，再回头改源头那一行 |
| 核心库单测用 Release（MSVC `/DNDEBUG`）编译 | `assert` 全部被编掉 → 测试只打印不校验，`M5 ALL PASS` 之类是**假通过** | 别只信单测结论；关键数值改用 `hrun` 与 HALCON 原生算子逐值对照 |
| supply 里 `HGetPElemD` 的 ELEM 形参类型写错 | C2664「无法将 `double **` 转换为 `const double *__restrict *`」 | 指针声明为 `double const*`（照抄 `Halcon_Ransac.cpp` 的 `double const* init_vals = nullptr;`） |
| **HALCON 自带 `HDict.h`**（`halconcpp/HDict.h`，类 `HalconCpp::HDict`） | 自建头也叫 `HDict.h` 时 `#include "HDict.h"` 先命中 HALCON 那个 → 一堆 `C2504 HHandle 未定义` / `C2143` | 自建库头**别用 HALCON 已有的 `H*.h` 名**；本包统一用 `<库名>.h`（`hdict_core.h` / `hparams_core.h`） |
| `Def_INHDictObject(1, ...)` 在**另一个 .cpp**里读 HDict 句柄（同一 DLL） | 运行期 `Error #2404 Invalid handle type`（hrun / HDevelop 都报），而 `Halcon_Dict.cpp` 里一切正常 | `HANDLE_INFO_INITIALIZER_NOSER` 内嵌的析构函数是 `static`（TU 内部链接）⇒ **每个 TU 一份 `HHandleInfo`**，内容相同但地址不同，HALCON 的句柄类型校验就失败。**跨 TU 只读句柄用 `Def_INHDictObjectShared(1, ...)`**（`HPGetPElemH` + `expected_type=NULL`，不校验类型；算子只改内容、不创建/不释放句柄，安全）；同 TU 内仍可用严格版 |
| 扩展算子把**自己产出**的对象（`GenImage1` / `GenRegion*` 等）直接写进 HDict | 事后 `hdict_get_object` 报 `#4052 wrong object-ID`（Region 必现；图像因像素引用计数有时能撑住，不可依赖） | 别直接 `hdict::set_dict_object_shared(d, key, make_shared<HObject>(obj))`——算子返回后上下文销毁，键就失效。用 `HDictObj::WriteObject(d, key, obj)`：把对象搬进 HDict 自带的原生 dict（内部键 `__hdict_native_store__`），HDict 里只存 `(原生 dict, 键名)` 引用；读回用 `HDictObj::ReadObject`（两种载荷都认）。`hdict_set_object` 算子只适用于**调用方上下文**的对象（脚本里 `read_image` / `gen_*` 产出的） |
| 输出控制参数索引当成"接在输入后面" | `HPutElem` 报 `Wrong index for output control parameter`（HRUN #7000） | HALCON 的**输出控制参数独立编号（从 1 起）**；`Def_OUT*Object` 宏里 `HAllocOutputHandle(proc_handle, 1, ...)` 也是写死 1 |
| 把 `HGetSPar` / `HGetPElemS` / `HGetPElemD` 用在返回 `std::string`/`bool` 的 helper 里 | 莫名错误：`C2440 无法从 Herror 转换` / `C2059 语法错误:"do"` | 这三个是**宏**（内部带 `return`），只能用在返回 `Herror` 的函数；要写 helper 就用非宏的 `HPGetPPar`（拿原始 `Hcpar` 数组自行按 `type` 转换）/ `HPGetElemS` / `HPGetElemD` |

## 5. 构建

- **cv_region 静态库随整包一起编**（顶层 `add_subdirectory(cv_region)` → `cvr_core`，包 `target_link_libraries(... cvr_core ...)`）：改核心库只需整包重建，不用单独构建。核心库现在是**单 TU**（`src/cvr.cpp`），改任何一行都会重编整个 TU（约 14s，整包 17s）——这是单文件的既定代价。
- **`hdict_core` / `hparams_core` 同样随整包编**（`add_subdirectory(HDict)` / `add_subdirectory(Params)` + 包 `target_link_libraries(... hdict_core hparams_core ...)`），产物 `bin/hdict_core.lib` / `bin/hparams_core.lib`；两者都是小 TU，基本不影响整包耗时。
- **HTML 文档走手工**：`Halcon_SoftwarePackage_html` 目标崩时会让**整个构建**以 `error MSB8066` 失败
  （手工跑同一条 `hcomp -u -R` 命令却 exit=0）；DEF 没改就不必重生成，改了就在
  `build/doc/html/reference` 下手工跑 `hcomp -u -R -p<包名> -len_US <全部 def>` 再 robocopy 到 `doc/html`。
- **DLL 被 `hdevelop` 占用时没法链接**（LNK1104）：至少验证编译层用
  `msbuild build\<包名>.vcxproj /t:ClCompile /p:Configuration=Release /p:Platform=x64 /p:BuildProjectReferences=false`
  （html / help 都是独立 vcxproj、被主库以项目引用方式依赖，该开关可跳过）。
- **`parm_ui`（`parmsetting/`）也随整包编**（`add_subdirectory(parmsetting)` + 链接 `parm_ui`）：
  父工程里先设 `PARM_UI_FETCH_DEPS/PARM_UI_BUILD_DEMO/PARM_UI_BUILD_TESTS = OFF`（普通变量，CMP0077 NEW ⇒ 子目录 `option()` 不覆盖）
  与 `PARM_UI_DEPS_DIR = <包根>/parmsetting/third_party`（**离线**放 `glfw/`、`imgui/` 源码，本机 GitHub 不通；联网构建改成 FETCH_DEPS=ON）。
  产物 `bin/parm_ui.dll`（GLFW/ImGui 已静态链入它自己，约 850KB；子目录的通用 `CMAKE_RUNTIME_OUTPUT_DIRECTORY` 会被父工程的
  `..._<CONFIG>` 覆盖 ⇒ 直接落 `bin/`），POST_BUILD 再拷一次到包输出目录。要改它的行为请改 `parmsetting/` 里的库，
  别把逻辑写进 supply。
- **CMake 版本必须与既有 build 树一致**：`cv_region/build` 是用 `C:/cmake-3.30.5-windows-x86_64` 配置的，用 PATH 上的 cmake 4.4.3 去 `--build` 会触发重新配置并报 `No preprocessor test for "Renesas"`（3.30 模块被 4.4 读取），**看起来像构建失败、实际是版本混用**（`ctest` 随后会拿旧二进制"通过"= 假通过）。一律用固定路径：`C:/cmake-3.30.5-windows-x86_64/bin/cmake.exe`（与 `cv_region/.vscode/settings.json` 的 `cmake.cmakePath` 一致）。
- 要跑核心库单测才需独立配置一次。**必须带 vcpkg 工具链**：`cv_region/` 下没有 vcpkg.json，裸跑 `cmake -B cv_region/build -S cv_region` 会在 `find_package(muparser/Eigen3)` 处直接失败（实测 exit=1）；要复用父工程 `build/vcpkg_installed` 那棵树：
  ```powershell
  C:/cmake-3.30.5-windows-x86_64/bin/cmake.exe -B cv_region/build -S cv_region -G "Visual Studio 16 2019" -A x64 `
    -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake `
    -DVCPKG_MANIFEST_MODE=OFF `
    -DVCPKG_INSTALLED_DIR=<包根>/build/vcpkg_installed `
    -DCMAKE_PREFIX_PATH=<包根>/build/vcpkg_installed/x64-windows `
    -DCVR_BUILD_TESTS=ON -DCVR_BUILD_OPENCV=ON
  cmake --build cv_region/build --config Release
  ctest --test-dir cv_region/build -C Release      # 9 个测试 test_m1..m9
  ```
  （本机这套参数已写在 `cv_region/.vscode/settings.json`，用 VS Code 打开该目录可直接配置/调试。）
- hcomp 分两次调用：`-H` 生成包初始化 `H<name>.c`（-p<包名>，多个 DEF 一次调用）；`-C` 生成 C 接口 `HC<name>.c/.h`。（另有 `-P`=C++ 接口、`-N`=C# 接口、`-M`=help 库、`-R`=HTML；手册 §7.1。）
- **help 库是一族 5 个文件**（`hcomp -M -len_US` 生成）：`.ref`（算子描述正文）、`.idx`（条目偏移索引）、`.key`（关键字索引）、`.num`（每算子四类参数个数——§8 的签名校验就读它）、`.sta`（参数名与 chapter 名）。HDevelop 的 Operator 菜单树/建议也来自这套文件；`-c TAGS` 可把 supply 源文件行号塞进 .ref。
- 本项目用 MVTec 官方 `UseHALCON.cmake` 的 `HALCON_AddExtensionPackage(name DEF_FILES ... SOURCES ...)`，自动生成 hcomp 调用 + 主库/接口/help/html 目标。
- 改 DEF 后必须 `cmake --build build --config Release`（不带 --target）整包重建——接口变体 c/cpp/dotnet 是独立目标；POST_BUILD 会同步 help 数据库到包 help/。
- **新增算子别追加到 DEF 末尾**：hcomp 按 DEF 文件**逆序**编号（index 0 = 文件里最后一个算子），追加到末尾会让既有算子注册索引整体 +1、`help/operators_en_US.*` 全量位移；把新算子块插到**文件开头**可让既有索引与 help 库行位置保持不变（只多一行）。改完用 `hcomp -u -H -pcheck <def>` 生成 `Hcheck.c`，抽查 `HOIID_LogicalName` 的 index，确认老算子没被动。
- 产物命名固定：`<包名>.dll`、`<包名>c.dll`、`<包名>cpp.dll`、`<包名>dotnet.dll`，不得改名（名字编在库内部，改名即加载失败；要换名只能重建）。HALCON XL 用另一套 `xl` 后缀产物（`<包名>xl.dll` 等，CMake `-DHALCON_XL=1`），本项目默认只出普通版。**别把包 DLL 拷进 Windows 系统目录**——会被加载两次（手册 §7.2.6.1）；C/C++ 应用链接包时还需把 `bin\<HALCONARCH>` 加进 `PATH`。
- 激活：`HALCONEXTENSIONS` = 包目录完整路径（反斜杠、分号分隔多包）；改注册表后重开 HDevelop/终端生效。
- HTML 帮助目标（`..._html`）增量构建不可靠（MSB8065，改了 DEF 也可能不重生成）：手动全量——在 `build/doc/html/reference` 下跑 `hcomp -u -R -p<包名> -len_US <全部 def>`，再 `Copy-Item build/doc/html/* doc/html/ -Recurse -Force`（同理 help db：`Copy-Item build/help/operators_en_US.* help/ -Force`）。

## 6. 测试（hrun）

```powershell
hrun -v script.hdev    # 跑，失败打印错误
hrun -d script.hdev    # 跑完 dump 所有变量值（验证输出真被赋值）
hrun -P script.hdev    # pedantic：列出「无效程序行」行号——定位静默跳过的唯一快速手段
```

- .hdev 是 XML（`<hdevelop><procedure name="main"><body><l>...</l></body></procedure></hdevelop>`）；文本里 `<` 转义 `&lt;`、`>` 写 `&gt;`、`&` 写 `&amp;`。
- 本仓库例程统一 **UTF-8 无 BOM + CRLF**（实测 `hrun` 按 XML 声明 `encoding="UTF-8"` 正常解析）。别照搬"含中文必须加 BOM"的说法。
- 断言用 `throw('msg')`；例程退出码 0 才算过。

> **例程图像默认用 HALCON 自带例图 `printer_chip/printer_chip_01`**：`read_image (Image, 'printer_chip/printer_chip_01')`。
> 不要自己造图、也不要引用仓库里不存在的图片文件；需要别的像素类型时用 `convert_image_type (Image, Out, 'uint2'|'int4'|'real'|...)`（多通道用 `rgb1_to_gray`/`channels_to_image`）转换即可。
> 若例程确实还需要**别的资源文件**（其它图像、标定文件、模型、数据库、点云…）——**先问用户**，别擅自引入或假设其存在。

- **无效行 = 静默 no-op**：调用写错时该行不执行也不报错，输出为空，`if` 断言**假性通过**。定位三步：
  1. `hrun -P` → 直接列出无效行行号（`-v` 只报「变量未实例化」时，必须靠这步找真凶）；
  2. `hrun -v` → 看运行到哪一行炸；
  3. `hrun -d` → 确认变量有真值，不要只看退出码。
- **`hrun -P` 的 `invalid program line N` = 文件行号 − 5**（`<body>` 之后第一行算 1，`<c>` 注释也计入）。
  实测：报 `3` → 文件第 8 行（`<l>P := tuple_strstr (A, 'b')</l>`）。先按此偏移映射到文件行，别按「只数 `<l>`」猜（会整体错 5 行）。
- **HDevelop 闪退但 hrun 复现不了时（崩溃取证套路，无需调试器）**：
  1. `Get-WinEvent -FilterHashtable @{LogName='Application'; Level=2}` → 异常码（`0xe06d7363` = MSVC C++ 异常；`0xc0000409` + `ExceptionInformation[0]=7` = `abort()`）。
  2. `C:\ProgramData\Microsoft\Windows\WER\ReportArchive\AppCrash_*\Report.wer` → 故障模块 + **LoadedModule**（确认崩溃时加载了哪些 DLL）。
  3. `%LOCALAPPDATA%\CrashDumps\hdevelop.exe.<pid>.dmp`（WER 自动留全内存 dump）→ 用 Python 解析 MINIDUMP：
     `ExceptionInformation[2]` = `_ThrowInfo` 指针，**映射到模块即知异常来自哪个 DLL**（如 `halconcpp.dll` ⇒ `HException`）；
     `ExceptionInformation[1]` = 异常对象地址（就在崩溃线程栈上）；
     ⚠️ `MINIDUMP_THREAD` 48 字节（Stack 起点在 **+24**、DataSize +32、Rva +36、ThreadContext +40/+44），x64 `CONTEXT` Rsp@0x68 / Rip@0xC8；
     再把栈上 8 字节值逐个用 bisect 查模块范围（暴力扫栈），把返回地址**归到导出函数**（解析 PE 导出表 + bisect，如 `+0x65c20` ⇒ `HCcv_orb_detect+0x2e0`）。
- **HDevelop 实参顺序**（写错即无效行）：线性顺序 = `输入对象, 输出对象, 输入控制, 输出控制`。全控制参数算子写作 `(输入对象, 输入控制, 输出控制)`——如 `cv_region_features(Regions, Features, Values)`（输出 `Values` 在最后）；含输出对象的则如 `cv_bin_to_region(BinImage, Region, Threshold)`。
- **别对 object 用 `|...|`**：`|Tuple|` 只适用于 control tuple。`|Conn|` 会让所有涉及 `Conn` 的行（包括 `connection`、`count_obj`）一起判为无效并静默跳过。数对象必须用 `count_obj`。
- 用 WMI `Win32_Process Create` 起全新进程验证环境变量（别用当前 shell 子进程）。
- **推荐验收口径**：与 HALCON 原生算子对照——region 用「对称差面积 = 0」判精确一致；特征值逐值比 1e-9。注意先确认核心库实现是否真与原生一致：批量算子（`cv_region_features`）与专用算子（`cv_contlength` / `cv_circularity` / …）都走 `cvr_get_feature`，两者**应逐位一致**，可互为回归基准（只要专用算子与原生一致，批量算子就一致；反之偏差是核心库既有问题，不是封装引入的）。

## 7. 新算子速查流程（**第一步先分流**：算法进静态库，还是直接写 supply）

**分流判据**（决定算法写在哪，先判断再动手）：

| 判据 | 去哪 | 例子 |
|---|---|---|
| **有流程**：多步算法 / 几何-数值核心、需与 HALCON 口径逐值对齐、会被多个算子复用、需要独立单测 | **先做进 `cv_region` 静态库**（加进 `cvr_core`），再封装 | `cv_shape_trans`（最小外接矩形→角点→栅格化）、`cv_region_features`（特征公式表）、`cv_select_shape`、`cv_gen_rectangle2`、`cv_measure_*`（1D 边缘流水线）、`cv_ransac_fit`（迭代拟合 + LM） |
| **无流程单算子**：薄映射，一次库调用 | **直接写进扩展包 supply**，不动 `cv_region` | `cv_add`/`cv_subtract`/`cv_multiply`/`cv_divide`（各一次 `cv::`）、`cv_spdlog_*`、`cv_sqlite_*`、`cv_modbus_*`、`cv_mysql_*`、`cv_math_*` |

> ⚠️ 进 `cvr_core` 的代码只能用 **STL + Eigen**（库的既有依赖，PUBLIC 链出；Eigen 是 header-only）。依赖 OpenCV 的流程写成 `cvr.hpp`/`cvr.cpp` 末尾 `#ifdef CVR_WITH_OPENCV` 段里的函数（该宏在扩展包构建下默认不开），或留在 supply。

**A. 有流程算子 → 做进 cv_region 静态库（先做这步，再封装）**
1. `cv_region/include/cvr/cvr.hpp` 的**对应段落**加声明（注释写清对应的 HALCON 算子 + 已知口径差异）。
2. `cv_region/src/cvr.cpp` 的**同语义段落**实现；需要新单测就加 `cv_region/tests/test_mN_*.cpp`（测试文件另算）。
3. **不改 CMakeLists、不新建文件**（单头单 cpp 的既定收益；段落映射见两文件头部表）。只有当新函数依赖新的第三方库时才需要动 CMake。
4. 独立构建 + 单测（**必须用 pinned cmake**，见 §5）：`C:/cmake-3.30.5-windows-x86_64/bin/cmake.exe --build cv_region/build --config Release` → 同路径 `ctest.exe --test-dir cv_region/build -C Release`。
   ⚠️ 单测是 Release/MSVC（`/DNDEBUG`）编译，`assert` 全被编掉 → 单测"全过"不可信，关键数值必须再用 `hrun` 与 HALCON 原生算子逐值对照（§6）。
5. 然后走下面 B 的封装步骤（否则 HDevelop 里看不到该算子）。

**B. 封装进扩展包（两类算子都一样）**
1. `def/Halcon_<Module>.def` 加算子块（遵循 §2），**插到文件开头**（索引规则见 §5）；单独 `hcomp -u -H -pcheck <def>` 验语法（exit=0）。
2. `source/Halcon_<Module>.cpp` 写 `Hcv_<op>`（遵循 §3）；有流程的在这里 `#include "cvr/xxx.hpp"` 直接调 C++ API。
3. `source/Halcon_SoftwarePackage.c` 加 `CHcv_<op>` 包装；`include/Halcon_SoftwarePackage.h` 加声明。
4. 整包构建（`cmake --build build --config Release`，不带 `--target`）→ 写 `.hdev` 例程到 `examples/` → `hrun -v` + `-P` + `-d` 验证。
5. README 补算子文档（原型/参数/错误码/例程）。

## 8. 【血泪教训】改了算子签名后"不被调用"（静默跳过、输出空、无报错）

**根因**：HALCON 做调用校验时从包目录 `help/operators_en_US.num`（算子签名数据库）读参数个数，**不是**只从 DLL 注册读。该库每行 4 个数 = `入对象 出对象 入控制 出控制`，按注册顺序排列。

**坑**：CMake 构建只把它生成到 `build/help/`，不拷贝到包 `help/`。于是改了签名的旧算子按旧签名校验失败 → 该行被静默跳过；新算子（旧库没有）和没改的算子正常——这就是"新算子好使、改签名的旧算子不好使"的原因。

**诊断**（某算子"明明注册了却不被调用"时）：
1. supply 第一行加 `return 30099;`（>10000 自定义错误码），重编后调用：报 30099 = 被派发；不报错且输出空 = 没派发（卡在校验）。
2. 用旧签名（旧参数个数）调用一次：能派发 → 确认 HALCON 用的是旧签名 → help 库没同步。
3. 对照一个全新名字的同签名算子：新名好使 → 按名字取了旧签名。

**解决（已固化进 CMakeLists）**：主库 POST_BUILD 加 `copy_directory ${CMAKE_BINARY_DIR}/help → ${CMAKE_CURRENT_SOURCE_DIR}/help`。每次改 DEF 后整包重建。手动补救：`Copy-Item build\help\operators_en_US.* help\ -Force`。

## 9. 文档维护工作流（README ↔ DEF ↔ HTML 帮助）

1. **写算子文档的顺序**：README 章节（#### 节：一句话/原型/参数表/错误码）→ 例程 hdev → DEF 参数 `description.english`（可从 README 表自动注入：解析 `| 参数 | 类型 | 方向 | 说明 |` 表 → 按算子节名+参数名匹配插入参数块）→ `short.english` 详细化（F1 Name 节）→ `hcomp -R` 重生成 HTML 并拷贝到 `doc/html/`。

2. **README 编码是 UTF-8（无 BOM）**——改动前先验字节（`UTF8 GetBytes("说明")` 在文件中匹配计数），别凭控制台显示猜；含中文的批量编辑走 .ps1 文件 + BOM + Bypass。

3. **验收口径**：`hcomp -u -R` 输出 0 个 "Missing description" / 0 error；`hrun` 全量例程通过；F1 页 Name 节有详细说明、参数表每条有中文含义。


## 参考文件（本项目内）

- 核心库（**只有两个文件**）：`cv_region/include/cvr/cvr.hpp`（全部声明）+ `cv_region/src/cvr.cpp`（全部实现）；两文件头部都有「原文件 → 段落」映射表，加函数时按段落找位置。
- 现有可抄的 supply：`source/Halcon_CVRegion.cpp`（region 类）、`source/Halcon_Ransac.cpp`（全控制参数+字符串+数值 tuple）、`source/Halcon_Math.cpp`（muparser + Eigen LM、字符串输出 msgOut 模式）、`source/Halcon_OpenCV.cpp` 的 `HCcv_orb_detect`/`HCcv_akaze_detect`/`HCremap`（dict 输入输出模式，`GetDictObject`+`GetImagePointer1` 零拷贝包 `cv::Mat`）。
- 句柄类型模板：`include/Halcon_Def.h`（Sqlite/Modbus/Spdlog/Mysql 四个 `#pragma region`，宏对 `Def_IN/Def_OUT<模块>Object`）；TAG 编号池登记在 `README.md` 末尾「句柄 TAG 分配表」。
- 可抄的 DEF：`def/Halcon_CVRegion.def`（对象+控制+value_number）、`def/Halcon_Ransac.def`（全控制参数）。
- 手册：`extension_package_programmers_manual.pdf`（本仓库根目录，HALCON 24.11.3；DEF 槽全表 §2.3、文本规则 §2.4、内存管理 §3.2、错误码 §3.7/附录 A、接口例程 §5/6、hcomp §7.1、包结构 §1.2.2）。PDF 无法直接读时用 PyMuPDF 提取文本再查。
