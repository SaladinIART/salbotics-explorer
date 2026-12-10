"""YOLOX-Nano pre- and post-processing in plain numpy (no ROS), so it can be tested anywhere.

Model: yolox_nano.onnx, Megvii-BaseDetection/YOLOX release 0.1.1rc0, Apache-2.0, COCO 80 classes.
Input 'images' [1, 3, 416, 416] float, BGR, 0-255, letterboxed with grey 114 (the YOLOX demo's preproc).
Output [1, 3549, 85]: per anchor point x, y, w, h (raw, decoded here on strides 8/16/32), objectness, 80 class scores.
"""
import numpy as np

INPUT = 416
STRIDES = (8, 16, 32)

COCO = ("person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck", "boat", "traffic light",
        "fire hydrant", "stop sign", "parking meter", "bench", "bird", "cat", "dog", "horse", "sheep", "cow",
        "elephant", "bear", "zebra", "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
        "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove", "skateboard", "surfboard",
        "tennis racket", "bottle", "wine glass", "cup", "fork", "knife", "spoon", "bowl", "banana", "apple",
        "sandwich", "orange", "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
        "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse", "remote", "keyboard", "cell phone",
        "microwave", "oven", "toaster", "sink", "refrigerator", "book", "clock", "vase", "scissors", "teddy bear",
        "hair drier", "toothbrush")


def letterbox(bgr, size=INPUT):
    """Image (h, w, 3) uint8 BGR -> (tensor [1, 3, size, size] float32, scale). Boxes / scale = image pixels."""
    h, w = bgr.shape[:2]
    r = min(size / h, size / w)
    nh, nw = int(round(h * r)), int(round(w * r))
    ys = (np.arange(nh) / r).astype(int).clip(0, h - 1)          # nearest-neighbour resize, numpy only
    xs = (np.arange(nw) / r).astype(int).clip(0, w - 1)
    out = np.full((size, size, 3), 114, np.uint8)
    out[:nh, :nw] = bgr[ys][:, xs]
    return out.transpose(2, 0, 1)[None].astype(np.float32), r


def grids(size=INPUT, strides=STRIDES):
    """Anchor-point grid (N, 2) and stride (N, 1) for the decode, in the model's output order."""
    g, s = [], []
    for st in strides:
        n = size // st
        yv, xv = np.meshgrid(np.arange(n), np.arange(n), indexing="ij")
        g.append(np.stack((xv, yv), 2).reshape(-1, 2))
        s.append(np.full((n * n, 1), st))
    return np.concatenate(g).astype(np.float32), np.concatenate(s).astype(np.float32)


_GRID, _STRIDE = grids()


def decode(raw):
    """Raw output (N, 85) -> boxes (N, 4) as x1, y1, x2, y2 in model pixels, and scores (N, 80) = obj x class."""
    xy = (raw[:, :2] + _GRID) * _STRIDE
    wh = np.exp(np.clip(raw[:, 2:4], -10, 10)) * _STRIDE
    boxes = np.concatenate((xy - wh / 2, xy + wh / 2), 1)
    return boxes, raw[:, 4:5] * raw[:, 5:]


def nms(boxes, scores, iou=0.45):
    """Greedy non-maximum suppression; returns kept indices, best first."""
    order = scores.argsort()[::-1]
    keep = []
    area = (boxes[:, 2] - boxes[:, 0]).clip(0) * (boxes[:, 3] - boxes[:, 1]).clip(0)
    while order.size:
        i = order[0]
        keep.append(int(i))
        xx1 = np.maximum(boxes[i, 0], boxes[order[1:], 0])
        yy1 = np.maximum(boxes[i, 1], boxes[order[1:], 1])
        xx2 = np.minimum(boxes[i, 2], boxes[order[1:], 2])
        yy2 = np.minimum(boxes[i, 3], boxes[order[1:], 3])
        inter = (xx2 - xx1).clip(0) * (yy2 - yy1).clip(0)
        ov = inter / (area[i] + area[order[1:]] - inter + 1e-9)
        order = order[1:][ov <= iou]
    return keep


def postprocess(raw, scale, score_min=0.4, iou=0.45, max_det=20):
    """Raw output (N, 85) -> list of (label, score, x1, y1, x2, y2) in image pixels, per class NMS, best first."""
    boxes, scores = decode(raw)
    cls = scores.argmax(1)
    best = scores[np.arange(len(cls)), cls]
    m = best >= score_min
    boxes, cls, best = boxes[m] / scale, cls[m], best[m]
    out = []
    for c in np.unique(cls):
        k = np.where(cls == c)[0]
        for j in nms(boxes[k], best[k], iou):
            i = k[j]
            out.append((COCO[c], float(best[i]), *map(float, boxes[i])))
    out.sort(key=lambda d: -d[1])
    return out[:max_det]
