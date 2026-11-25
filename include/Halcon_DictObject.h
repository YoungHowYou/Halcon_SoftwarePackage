/*****************************************************************************
 * Halcon_DictObject.h — 字典参数的边界搬运（HALCON 原生 dict ⇄ hdict_core）
 *****************************************************************************
 * 对外接口（与 halconLite 扩展包一致）：**收字典参数的 13 个算子**一律用
 * **HALCON 原生 dict**（HDevelop 里 create_dict / set_dict_tuple / set_dict_object
 * 建的那个）。本包自建的 `hdict_*` 句柄算子（`def/Halcon_Dict.def`）仍然保留，
 * 但与本文件这套边界搬运无关、也不接受原生 dict。
 *
 * 内部实现仍然是 hdict_core 的 Dict（yolo_capi / seg_capi / cv_flow 都吃这套
 * API），所以每个算子在边界上做一次双向搬运（NativeDict，见文件末尾）：
 *   进入：原生 dict → Dict（元组转 json，对象转 shared_ptr<HObject>）
 *   退出：Dict → 原生 dict（只回写新增/改动过的键；原样读出的键不回写，
 *         避免 json 往返破坏原生 tuple 的元素类型与文本）
 *
 * 对象载荷的处理：
 *   * 调用方塞进来的对象：键属于调用方上下文，读进来就是 shared_ptr<HObject>；
 *   * **扩展算子内部产出**的对象（GenImage1 / GenRectangle1 …）：这些键是在
 *     本次调用上下文里建的，算子一返回上下文销毁就会变成死键（下次取用报
 *     #4052 "wrong object-ID"）。因此约定先写进一个**原生 dict** 保活
 *     （HDictObj::WriteObject / 句柄自带的 Keeper：CreateDict + SetDictObject），
 *     Dict 里只放 (原生 dict 句柄, 键名) 这个引用；NativeDict 回写时再
 *     GetDictObject + SetDictObject 搬进调用方的 dict，对象就真存活了。
 *****************************************************************************/
#pragma once

#include "HalconCpp.h"
#include "hdict_core.h"

#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

struct HDictNativeObjectRef
{
    HalconCpp::HTuple dict;   // 原生 dict 句柄（CreateDict 创建，由算子句柄长期持有）
    std::string       key;    // 原生 dict 里的键名
};

typedef std::shared_ptr<HDictNativeObjectRef> HDictNativeObjectRefPtr;

/*****************************************************************************
 * 原生对象仓库
 *****************************************************************************
 * 内部 Dict 自己持有一个原生 dict（懒创建，存在内部键 __hdict_native_store__
 * 下），扩展算子产出的对象先搬进去保活，Dict 里只留 (dict, 键) 这个引用。
 * 这样算子返回、上下文销毁后对象仍然可读（图像 / 区域都一样）。
 *****************************************************************************/
struct HDictNativeStore
{
    HalconCpp::HTuple dict;   // CreateDict 创建，随 HDict 一起存活
};

typedef std::shared_ptr<HDictNativeStore> HDictNativeStorePtr;

/*****************************************************************************
 * HDictObj —— 供 supply 层 / 扩展算子共用的对象与元组小工具
 *****************************************************************************/
namespace HDictObj {

using MLIQMetrics::hdict::DictPtr;

// 内部键：`__` 开头的键不参与 hdict_get_keys 输出（过滤在 supply 层做）
constexpr const char* kInternalPrefix = "__";
constexpr const char* kNativeStoreKey = "__hdict_native_store__";

// ------------------------------------------------- 原生对象仓库（懒创建）
inline HDictNativeStorePtr GetNativeStore(const DictPtr& dict, bool create)
{
    if (!dict) return nullptr;

    try
    {
        HDictNativeStorePtr store =
            MLIQMetrics::hdict::get_dict_object_as<HDictNativeStorePtr>(dict, kNativeStoreKey);
        if (store) return store;
    }
    catch (...)
    {
    }
    if (!create) return nullptr;

    try
    {
        HDictNativeStorePtr store = std::make_shared<HDictNativeStore>();
        HalconCpp::CreateDict(&store->dict);
        MLIQMetrics::hdict::set_dict_object_shared(dict, kNativeStoreKey, store);
        return store;
    }
    catch (...)
    {
        return nullptr;
    }
}

// ------------------------------------------------- 读对象（两种载荷都认）
//   ① shared_ptr<HObject>   —— hdict_set_object 存的调用方上下文对象
//   ② HDictNativeObjectRef  —— 扩展算子产出、寄存在原生 dict 里的对象
inline bool ReadObject(const DictPtr& dict, const std::string& key, HalconCpp::HObject& out)
{
    if (!dict) return false;

    try
    {
        std::shared_ptr<HalconCpp::HObject> p =
            MLIQMetrics::hdict::get_dict_object_as<std::shared_ptr<HalconCpp::HObject>>(dict, key);
        if (p && p->IsInitialized())
        {
            out = *p;
            if (out.IsInitialized()) return true;
        }
    }
    catch (...)
    {
    }

    try
    {
        HDictNativeObjectRefPtr ref =
            MLIQMetrics::hdict::get_dict_object_as<HDictNativeObjectRefPtr>(dict, key);
        if (ref)
        {
            HalconCpp::GetDictObject(&out, ref->dict, HalconCpp::HTuple(ref->key.c_str()));
            return out.IsInitialized();
        }
    }
    catch (...)
    {
    }
    return false;
}

// ------------------------------------------------- 写对象（搬进原生 dict 保活）
inline bool WriteObject(const DictPtr& dict, const std::string& key, const HalconCpp::HObject& obj)
{
    if (!dict || !obj.IsInitialized()) return false;

    HDictNativeStorePtr store = GetNativeStore(dict, true);
    if (!store) return false;

    try
    {
        HalconCpp::SetDictObject(obj, store->dict, HalconCpp::HTuple(key.c_str()));

        HDictNativeObjectRefPtr ref = std::make_shared<HDictNativeObjectRef>();
        ref->dict = store->dict;
        ref->key  = key;
        MLIQMetrics::hdict::set_dict_object_shared(dict, key, ref);
    }
    catch (...)
    {
        return false;
    }
    return true;
}

// ------------------------------------------------- 元组（json）小工具

// 该键的载荷是否是「算子产出、寄存在原生 dict 里」的对象引用
inline bool IsNativeRef(const DictPtr& dict, const std::string& key)
{
    if (!dict) return false;
    try
    {
        return (bool)MLIQMetrics::hdict::get_dict_object_as<HDictNativeObjectRefPtr>(dict, key);
    }
    catch (...)
    {
        return false;
    }
}

// 数值容错：json 可能是 int / uint / double / string / bool / 单元素数组
inline double JsonNum(const nlohmann::json& v, double def)
{
    try
    {
        if (v.is_number())  return v.get<double>();
        if (v.is_boolean()) return v.get<bool>() ? 1.0 : 0.0;
        if (v.is_string())  return std::stod(v.get<std::string>());
        if (v.is_array())   return v.empty() ? def : JsonNum(v[0], def);
    }
    catch (...)
    {
    }
    return def;
}

inline int JsonInt(const nlohmann::json& v, int def)
{
    return (int)JsonNum(v, (double)def);
}

inline std::vector<double> JsonToVec(const nlohmann::json& v)
{
    std::vector<double> out;
    if (v.is_array())
    {
        out.reserve(v.size());
        for (const auto& e : v) out.push_back(JsonNum(e, 0.0));
    }
    else if (!v.is_null())
    {
        out.push_back(JsonNum(v, 0.0));
    }
    return out;
}

inline nlohmann::json VecToJson(const std::vector<double>& v)
{
    nlohmann::json a = nlohmann::json::array();
    for (double x : v) a.push_back(x);
    return a;
}

// 整数元组：必须保持 JSON 整数（脚本侧 tuple_select 等算子要求整数索引）
inline nlohmann::json IntVecToJson(const std::vector<long long>& v)
{
    nlohmann::json a = nlohmann::json::array();
    for (long long x : v) a.push_back(x);
    return a;
}

// 读键，缺键 / 不是元组时返回默认值（等价于原生 GetDictTuple 的 try/catch 兜底）
inline nlohmann::json GetTupleOr(const DictPtr& dict, const std::string& key,
                                 const nlohmann::json& def)
{
    if (!dict) return def;
    try
    {
        return MLIQMetrics::hdict::get_dict_tuple(dict, key);
    }
    catch (...)
    {
        return def;
    }
}

// ------------------------------------------------- HTuple ⇄ json（边界转换）
// 单元素 → 标量，多元素 → 数组（与 hdict_set_tuple 的存取语义一致）
inline bool TupleToJson(const HalconCpp::HTuple& tuple, nlohmann::json& out)
{
    auto elem = [](const HalconCpp::HTupleElement& e, nlohmann::json& j) -> bool
    {
        switch (e.Type())
        {
        case HalconCpp::eElementTypeLong:   j = (long long)e.L();            return true;
        case HalconCpp::eElementTypeDouble: j = e.D();                       return true;
        case HalconCpp::eElementTypeString: j = std::string(e.S().Text());   return true;
        default:                            return false;   // 句柄等：json 表示不了
        }
    };

    const Hlong num = tuple.Length();
    if (num < 1)
    {
        out = nlohmann::json::array();
        return true;
    }
    if (num == 1) return elem(tuple[0], out);

    nlohmann::json arr = nlohmann::json::array();
    for (Hlong i = 0; i < num; ++i)
    {
        nlohmann::json v;
        if (!elem(tuple[i], v)) return false;
        arr.push_back(std::move(v));
    }
    out = std::move(arr);
    return true;
}

inline HalconCpp::HTuple JsonToTuple(const nlohmann::json& value)
{
    using HalconCpp::HTuple;

    if (value.is_boolean())         return HTuple((Hlong)(value.get<bool>() ? 1 : 0));
    if (value.is_number_unsigned()) return HTuple((Hlong)value.get<unsigned long long>());
    if (value.is_number_integer())  return HTuple((Hlong)value.get<long long>());
    if (value.is_number_float())    return HTuple(value.get<double>());
    if (value.is_string())          return HTuple(value.get_ref<const std::string&>().c_str());

    if (value.is_array())
    {
        bool allLong = true, allNum = true, allStr = true;
        for (const auto& e : value)
        {
            const bool isInt = e.is_boolean() || e.is_number_integer() || e.is_number_unsigned();
            allLong = allLong && isInt;
            allNum  = allNum && (isInt || e.is_number_float());
            allStr  = allStr && e.is_string();
        }

        if (allLong)
        {
            std::vector<Hlong> v;
            v.reserve(value.size());
            for (const auto& e : value)
                v.push_back(e.is_boolean() ? (Hlong)(e.get<bool>() ? 1 : 0)
                          : e.is_number_unsigned() ? (Hlong)e.get<unsigned long long>()
                                                   : (Hlong)e.get<long long>());
            return HTuple(v.data(), (Hlong)v.size());
        }
        if (allNum)
        {
            std::vector<double> v;
            v.reserve(value.size());
            for (const auto& e : value) v.push_back(e.get<double>());
            return HTuple(v.data(), (Hlong)v.size());
        }
        // 注意：空 HTuple 参与拼接仍为空（HALCON 语义），所以首个元素直接赋值
        auto append = [](HalconCpp::HTuple& acc, bool& first, const HalconCpp::HTuple& one)
        {
            if (first)
            {
                acc   = one;
                first = false;
            }
            else
            {
                acc = acc.TupleConcat(one);
            }
        };

        if (allStr)
        {
            // HTuple 没有 (const char**, n) 构造：字符串逐个追加
            HalconCpp::HTuple out;
            bool first = true;
            for (const auto& e : value)
                append(out, first, HTuple(e.get_ref<const std::string&>().c_str()));
            return out;
        }

        HalconCpp::HTuple out;           // 混合类型：逐个 concat（元素自带类型）
        bool first = true;
        for (const auto& e : value) append(out, first, JsonToTuple(e));
        return out;
    }

    return HTuple();                     // null 等：空 tuple
}

/*****************************************************************************
 * NativeDict —— 原生 HALCON dict ⇄ hdict::Dict 的边界桥
 *****************************************************************************
 * 用法（supply 层，全程不用管类型校验——dict 句柄由 HALCON 自己管）：
 *
 *     HDictObj::NativeDict native(proc_handle, 1);   // 1 = 字典输入控制参数号
 *     if (!native.ok()) return 10000 * H__LINE__;
 *     DictPtr d = native.dict();
 *     ...                                          // 原有逻辑一字不改
 *     return H_MSG_TRUE;                           // native 析构时自动回写
 *
 * 回写规则：只写「新增的键」与「值被改过的键」；对象载荷一律回写
 * （调用方塞进来的对象键不重复写）。回写失败不改变算子返回码。
 *****************************************************************************/
class NativeDict
{
public:
    NativeDict(Hproc_handle proc_handle, INT4_8 pos)
    {
        Hcpar const *pars = nullptr;
        INT4_8 n = 0;
        if (HPGetPPar(proc_handle, (int)pos, &pars, &n) != H_MSG_TRUE || pars == nullptr || n < 1)
            return;
        if (pars[0].type != HANDLE_PAR) return;

        try
        {
            handle_ = HalconCpp::HTuple(const_cast<Hcpar *>(pars), 1);
            dict_   = MLIQMetrics::hdict::create_dict();
            Load();
            ok_ = true;
        }
        catch (...)
        {
            ok_ = false;
        }
    }

    ~NativeDict()
    {
        if (ok_) MirrorBack();
    }

    NativeDict(const NativeDict &) = delete;
    NativeDict &operator=(const NativeDict &) = delete;

    bool ok() const { return ok_; }
    DictPtr dict() const { return dict_; }

private:
    void Load()
    {
        HalconCpp::HTuple keys;
        HalconCpp::GetDictParam(handle_, "keys", HalconCpp::HTuple(), &keys);

        for (Hlong i = 0; i < keys.Length(); ++i)
        {
            const std::string key = keys[i].S().Text();
            const HalconCpp::HTuple hkey(key.c_str());

            try                                 // ① 对象载荷
            {
                HalconCpp::HObject obj;
                HalconCpp::GetDictObject(&obj, handle_, hkey);
                MLIQMetrics::hdict::set_dict_object_shared(
                    dict_, key, std::make_shared<HalconCpp::HObject>(obj));
                objectKeys_.insert(key);
                continue;
            }
            catch (...)
            {
            }

            try                                 // ② 元组载荷
            {
                HalconCpp::HTuple tuple;
                HalconCpp::GetDictTuple(handle_, hkey, &tuple);
                nlohmann::json j;
                if (!TupleToJson(tuple, j)) continue;
                MLIQMetrics::hdict::set_dict_tuple(dict_, key, j);
                tupleSnap_[key] = j.dump();
            }
            catch (...)
            {
            }                                   // ③ 子 dict / 句柄值：不搬，留原样
        }
    }

    void MirrorBack()
    {
        try
        {
            for (const auto &key : MLIQMetrics::hdict::get_dict_param_keys(dict_))
            {
                if (key.compare(0, 2, kInternalPrefix) == 0) continue;
                const HalconCpp::HTuple hkey(key.c_str());

                HalconCpp::HObject obj;
                if (ReadObject(dict_, key, obj) && obj.IsInitialized())
                {
                    // 调用方上下文里的对象原样不动；改动过的 / 新产出的才回写
                    if (!objectKeys_.count(key) || IsNativeRef(dict_, key))
                        HalconCpp::SetDictObject(obj, handle_, hkey);
                    continue;
                }

                nlohmann::json j;
                try
                {
                    j = MLIQMetrics::hdict::get_dict_tuple(dict_, key);
                }
                catch (...)
                {
                    continue;                   // 子 dict 等非元组载荷
                }
                const auto snap = tupleSnap_.find(key);
                if (snap != tupleSnap_.end() && snap->second == j.dump()) continue;
                HalconCpp::SetDictTuple(handle_, hkey, JsonToTuple(j));
            }
        }
        catch (...)
        {
        }
    }

    HalconCpp::HTuple                  handle_;
    DictPtr                            dict_;
    std::map<std::string, std::string> tupleSnap_;    // 入口时的元组快照（json 文本）
    std::set<std::string>              objectKeys_;   // 入口时原样读出的对象键
    bool                               ok_ = false;
};

}  // namespace HDictObj
