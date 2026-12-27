#!/usr/bin/env python3
"""
YOLO-World 推理测试脚本（离线版）
- 自动检测 GPU/CPU，优先使用 GPU
- 传入 palette='coco' 给 init_detector，绕过 LVIS 数据集初始化
- 支持自定义检测词汇（开放词汇检测）
- 结果保存为图片并打印到终端

用法:
    python3 check_yolo_world.py
    python3 check_yolo_world.py --image demo/sample_images/bus.jpg --texts "person,bus,car"
    python3 check_yolo_world.py --image demo/sample_images/zidane.jpg --texts "person,tie"
"""

import argparse
import os.path as osp
import os
import time
import warnings

warnings.filterwarnings("ignore", category=FutureWarning)

import cv2
import torch
from mmengine.config import Config
from mmengine.dataset import Compose
from mmdet.apis import init_detector
from mmdet.utils import get_test_pipeline_cfg


# ─── 配置 ────────────────────────────────────────────────────────────────────

DEFAULT_CONFIG  = "configs/pretrain/yolo_world_v2_s_vlpan_bn_2e-3_100e_4x8gpus_obj365v1_goldg_train_lvis_minival.py"
DEFAULT_WEIGHTS = "weights/yolo_world_v2_s_stage1.pth"
DEFAULT_IMAGE   = "demo/sample_images/bus.jpg"
DEFAULT_TEXTS   = "person,bus,car,truck,bicycle"
DEFAULT_OUTPUT_DIR = "outputs"
SCORE_THR       = 0.25
MAX_DETS        = 100

PALETTE = [
    (56, 135, 255), (255, 112, 56), (56, 255, 135),
    (255, 56, 135),  (135, 56, 255), (255, 230, 56),
    (56, 230, 255),  (200, 56, 255),
]


# ─── 推理 ─────────────────────────────────────────────────────────────────────

def build_texts(raw: str) -> list:
    categories = [c.strip() for c in raw.split(",") if c.strip()]
    return [[cat] for cat in categories] + [[" "]]


def run_inference(model, image_path: str, texts: list, pipeline):
    data_info = dict(img_id=0, img_path=image_path, texts=texts)
    data_info = pipeline(data_info)
    data_batch = dict(
        inputs=data_info["inputs"].unsqueeze(0),
        data_samples=[data_info["data_samples"]],
    )

    t0 = time.perf_counter()
    with torch.no_grad():
        output = model.test_step(data_batch)[0]
    elapsed_ms = (time.perf_counter() - t0) * 1000

    pred = output.pred_instances
    pred = pred[pred.scores.float() > SCORE_THR]
    if len(pred.scores) > MAX_DETS:
        indices = pred.scores.float().topk(MAX_DETS)[1]
        pred = pred[indices]

    pred = pred.cpu().numpy()
    return pred["bboxes"], pred["labels"], pred["scores"], elapsed_ms


def draw_results(image_bgr, boxes, labels, scores, texts):
    out = image_bgr.copy()
    for box, label, score in zip(boxes, labels, scores):
        x1, y1, x2, y2 = map(int, box)
        color = PALETTE[label % len(PALETTE)]
        cv2.rectangle(out, (x1, y1), (x2, y2), color, 2)
        category = texts[label][0] if label < len(texts) else str(label)
        tag = f"{category} {score:.2f}"
        (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.55, 1)
        cv2.rectangle(out, (x1, y1 - th - 6), (x1 + tw + 4, y1), color, -1)
        cv2.putText(out, tag, (x1 + 2, y1 - 4),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1,
                    cv2.LINE_AA)
    return out


# ─── 主流程 ──────────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description="YOLO-World 推理测试")
    parser.add_argument("--config",    default=DEFAULT_CONFIG)
    parser.add_argument("--weights",   default=DEFAULT_WEIGHTS)
    parser.add_argument("--image",     default=DEFAULT_IMAGE)
    parser.add_argument("--texts",     default=DEFAULT_TEXTS,
                        help="逗号分隔的检测类别，例如 'person,car,drone'")
    parser.add_argument("--score-thr", type=float, default=SCORE_THR)
    parser.add_argument("--output-dir", default=DEFAULT_OUTPUT_DIR,
                        help="结果图片输出目录")
    args = parser.parse_args()

    device = "cuda:0" if torch.cuda.is_available() else "cpu"

    print(f"\n{'='*55}")
    print(f"  YOLO-World 推理测试")
    print(f"{'='*55}")
    print(f"  设备    : {device.upper()}")
    print(f"  图片    : {args.image}")
    print(f"  类别    : {args.texts}")
    print(f"  置信阈值: {args.score_thr}")
    print(f"{'='*55}\n")

    if not osp.exists(args.weights):
        print(f"[ERROR] 权重文件不存在: {args.weights}")
        return

    # ── 加载模型（palette='coco' 跳过 LVIS 数据集加载） ───────────────────────
    print("[1/3] 加载模型...")
    cfg = Config.fromfile(args.config)
    cfg.work_dir = "./work_dirs"
    cfg.load_from = args.weights

    # 指向本地 CLIP tokenizer / 模型，避免运行时联网
    local_clip = osp.join(os.getcwd(), "clip_tokenizer")
    if osp.exists(local_clip):
        cfg.model.backbone.text_model.model_name = local_clip

    # palette='coco' 让 init_detector 跳过构建 LVIS 测试集的流程
    model = init_detector(cfg, checkpoint=args.weights, device=device, palette='coco')
    print(f"      模型加载完成 (device={device})")

    # ── 构建推理 pipeline ─────────────────────────────────────────────────────
    test_pipeline_cfg = get_test_pipeline_cfg(cfg=cfg)
    pipeline = Compose(test_pipeline_cfg)

    # ── 执行推理 ──────────────────────────────────────────────────────────────
    texts = build_texts(args.texts)
    print(f"[2/3] 推理中... 词汇表: {[t[0] for t in texts if t[0].strip()]}")

    image_bgr = cv2.imread(args.image)
    if image_bgr is None:
        print(f"[ERROR] 找不到图片: {args.image}")
        return

    boxes, labels, scores, elapsed_ms = run_inference(model, args.image, texts, pipeline)

    # ── 打印结果 ──────────────────────────────────────────────────────────────
    print(f"\n[3/3] 检测结果 (推理耗时: {elapsed_ms:.1f} ms)")
    print(f"  共检测到 {len(boxes)} 个目标:\n")
    for i, (box, label, score) in enumerate(zip(boxes, labels, scores)):
        category = texts[label][0] if label < len(texts) else str(label)
        x1, y1, x2, y2 = map(int, box)
        print(f"  [{i:02d}] {category:<15} score={score:.3f}  bbox=[{x1},{y1},{x2},{y2}]")

    # ── 保存可视化图片 ─────────────────────────────────────────────────────────
    import os
    os.makedirs(args.output_dir, exist_ok=True)
    out_filename = osp.splitext(osp.basename(args.image))[0] + "_result.jpg"
    out_path = osp.join(args.output_dir, out_filename)
    result_img = draw_results(image_bgr, boxes, labels, scores, texts)
    cv2.imwrite(out_path, result_img)
    print(f"\n  结果图片已保存至: {osp.abspath(out_path)}")
    print(f"\n{'='*55}\n")


if __name__ == "__main__":
    main()
