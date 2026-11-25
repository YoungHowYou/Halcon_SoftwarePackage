# -*- coding: utf-8 -*-
# export_model.py — 从 MMSegmentation_young mc3 checkpoint 导出部署模型
#
# 用法: python export_model.py <ckpt> <out_dir>
#
# 产物（写到 <out_dir>）：
#   semseg_640.onnx      — 1x4x640x640，softmax 输出（通道 0=背景, 1=crack, 2=chip, 3=notch）
#   semseg_640.xml/.bin  — OpenVINO FP32 IR
#   semseg_640_int8.xml/.bin — NNCF INT8 IR（用 tr_data 真实缺陷中心 640 patch 校准）
#   metadata.yaml        — seg_core 的类别/滑窗元数据（class_names 只列前景类）
#
# 与训练侧（scratch_seg/tools/export_onnx.py）的差异：
#   多分类 mc3 → softmax 取代 sigmoid；导出尺寸 640（部署窗口，有效区 640-2*halo=512
#   与训练 patch 512 一致）；校准沿用 quantize_int8.py 的"真实缺陷中心 patch"铁律。
import os
import sys

import numpy as np
import torch

ROOT = r"C:\Users\haoyu.yang\Desktop\source\MMSegmentation_young"
CKPT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    ROOT, r"scratch_seg\work_dirs\resunet34_512_mc3\best_mIoU_iter_8000.pth")
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.dirname(os.path.abspath(__file__))
SIZE = 640

sys.path.insert(0, os.path.join(ROOT, "scratch_seg"))
from mmengine.config import Config          # noqa: E402
from mmengine.registry import init_default_scope  # noqa: E402
from mmseg.registry import MODELS           # noqa: E402

CKPT = os.path.abspath(CKPT)
CFG = os.path.join(ROOT, r"scratch_seg\configs\resunet34_512_mc3.py")

CLASS_NAMES = ["crack", "chip", "notch"]   # 前景类（通道 1..3），通道 0 = 背景


class ExportWrapper(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, x):
        feats = self.model.extract_feat(x)
        logits = self.model.decode_head.forward(feats)
        logits = torch.nn.functional.interpolate(
            logits, size=x.shape[-2:], mode="bilinear", align_corners=False)
        return torch.softmax(logits, dim=1)


def export_onnx():
    cfg = Config.fromfile(CFG)
    init_default_scope("mmseg")
    model = MODELS.build(cfg.model).cuda().eval()
    sd = torch.load(CKPT, map_location="cpu")["state_dict"]
    model.load_state_dict(sd)
    wrap = ExportWrapper(model).cuda().eval()

    x = torch.randn(1, 3, SIZE, SIZE, device="cuda")
    out = os.path.join(OUT, "semseg_640.onnx")
    with torch.no_grad():
        torch.onnx.export(
            wrap, x, out, opset_version=17,
            input_names=["input"], output_names=["output"], dynamic_axes=None)
    print("exported:", out)
    return out


def to_ir(onnx_path):
    from openvino.tools import ovc
    model = ovc.convert_model(onnx_path, input=[1, 3, SIZE, SIZE])
    import openvino as ov
    fp32_xml = os.path.join(OUT, "semseg_640.xml")
    ov.serialize(model, fp32_xml, fp32_xml.replace(".xml", ".bin"))
    print("FP32 IR:", fp32_xml)
    return fp32_xml


def quantize_int8(fp32_xml):
    import cv2
    import openvino as ov
    from nncf import Dataset, QuantizationPreset, quantize

    core = ov.Core()
    model = core.read_model(fp32_xml)

    splits = open(os.path.join(ROOT, r"scratch_seg\data\splits\train.txt")).read().split()
    rng = np.random.default_rng(0)
    img_dir = os.path.join(ROOT, "tr_data", "images")
    mask_dir = os.path.join(ROOT, "tr_data", "masks")
    mean = np.array([123.675, 116.28, 103.53], np.float32)
    std = np.array([58.395, 57.12, 57.375], np.float32)

    calib = []
    for sid in rng.choice(splits, 64, replace=False):
        cands = [fn for fn in os.listdir(img_dir) if os.path.splitext(fn)[0] == sid]
        if not cands:
            continue
        img = cv2.imdecode(np.fromfile(os.path.join(img_dir, cands[0]), np.uint8), 0)
        ann = cv2.imread(os.path.join(mask_dir, sid + ".png"), 0)
        ys, xs = np.where(ann > 0)
        if len(xs) == 0:
            continue
        k = rng.integers(len(xs))
        cy, cx = int(ys[k]), int(xs[k])
        half = SIZE // 2
        y0 = int(np.clip(cy - half, 0, img.shape[0] - SIZE))
        x0 = int(np.clip(cx - half, 0, img.shape[1] - SIZE))
        patch = img[y0:y0 + SIZE, x0:x0 + SIZE]
        x = np.repeat(patch[:, :, None], 3, axis=2).astype(np.float32)
        calib.append(((x[:, :, ::-1] - mean) / std).transpose(2, 0, 1)[None])

    quantized = quantize(model, calibration_dataset=Dataset(calib, lambda d: {"input": d}),
                         preset=QuantizationPreset.PERFORMANCE)
    int8_xml = os.path.join(OUT, "semseg_640_int8.xml")
    ov.serialize(quantized, int8_xml, int8_xml.replace(".xml", ".bin"))
    print("INT8 IR:", int8_xml)


def write_metadata():
    meta = f"""task: semseg
arch: resunet34_mc3
mode: multiclass
num_classes: {len(CLASS_NAMES) + 1}
imgsz: {SIZE}
precision: INT8
model_file: semseg_640_int8.xml
window: {SIZE}
stride: 480
threshold: 0.6
input_layout: NCHW
input_range: 0-255
mean: [123.675, 116.28, 103.53]
std: [58.395, 57.12, 57.375]
bgr_to_rgb: true
output: softmax_probability_channels
quantization: nncf_ptq
class_names: {CLASS_NAMES}
"""
    with open(os.path.join(OUT, "metadata.yaml"), "w", encoding="utf-8") as f:
        f.write(meta)
    print("metadata.yaml written")


if __name__ == "__main__":
    onnx = export_onnx()
    fp32 = to_ir(onnx)
    quantize_int8(fp32)
    write_metadata()
    print("ALL DONE")
