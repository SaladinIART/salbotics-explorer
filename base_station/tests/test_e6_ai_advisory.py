"""CP-14 (design study): the AI example's detector is advisory only. Checks the YOLOX-Nano maths (no model needed),
the advice rules, that the node can publish only its three topics (never /cmd_vel, /setup or /knees), and the model
fetch script. The node itself runs in WSL (ros2/salbotics_explorer_ai; product/rover/ROS2.md section 2g)."""
import ast
import importlib.util
import re
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
AI = ROOT / "ros2" / "salbotics_explorer_ai"
SRC = AI / "salbotics_explorer_ai"


def load(name):
    spec = importlib.util.spec_from_file_location(name, SRC / f"{name}.py")
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


Y = load("yolox")
A = load("advice")


def test_letterbox_keeps_the_aspect_and_pads_grey():
    img = np.zeros((480, 640, 3), np.uint8)
    x, r = Y.letterbox(img)
    assert x.shape == (1, 3, 416, 416) and x.dtype == np.float32
    assert abs(r - 0.65) < 1e-9                               # 416 / 640
    assert x[0, :, 0, 0].tolist() == [0, 0, 0]                 # image corner
    assert x[0, :, 415, 0].tolist() == [114, 114, 114]        # padding below the 312-row image


def test_the_grid_matches_the_models_3549_outputs():
    g, s = Y.grids()
    assert g.shape == (3549, 2) and s.shape == (3549, 1)      # 52x52 + 26x26 + 13x13
    assert s[0, 0] == 8 and s[-1, 0] == 32


def raw_with(index, label, obj=0.9, cls=0.95, wh_log=(1.0, 1.5)):
    raw = np.zeros((3549, 85), np.float32)
    raw[index, 2:4] = wh_log
    raw[index, 4] = obj
    raw[index, 5 + Y.COCO.index(label)] = cls
    return raw


def test_one_strong_anchor_becomes_one_box_in_image_pixels():
    g, s = Y.grids()
    i = 52 * 52 + 26 * 10 + 13                                # stride 16, column 13, row 10
    dets = Y.postprocess(raw_with(i, "person"), scale=0.65)
    assert len(dets) == 1
    label, score, x1, y1, x2, y2 = dets[0]
    assert label == "person" and abs(score - 0.855) < 1e-3
    assert abs((x1 + x2) / 2 - 13 * 16 / 0.65) < 1e-3 and abs((y1 + y2) / 2 - 10 * 16 / 0.65) < 1e-3
    assert abs((x2 - x1) - np.exp(1.0) * 16 / 0.65) < 1e-3


def test_weak_scores_are_dropped_and_overlaps_merged():
    raw = raw_with(100, "chair", obj=0.5, cls=0.5)            # 0.25 < 0.4
    assert Y.postprocess(raw, 1.0) == []
    raw = raw_with(500, "person") + raw_with(501, "person", obj=0.8)   # neighbours, same size: one box
    assert len(Y.postprocess(raw, 1.0)) == 1


def test_advice_rules():
    assert A.advise([], 640, 480) == "AI: nothing recognised"
    assert "no fresh image" in A.advise([("person", 0.9, 0, 0, 10, 10)], 640, 480, age_s=0.6)
    far = A.advise([("person", 0.8, 100, 0, 200, 150)], 640, 480)
    assert "person left (0.80)" in far and "no action suggested" in far
    near = A.advise([("person", 0.7, 260, 100, 380, 400)], 640, 480)
    assert "person ahead close" in near and "slow down (advice only" in near
    assert "no action" in A.advise([("chair", 0.9, 260, 100, 380, 400)], 640, 480)   # close, but not a moving class


def topics_published(path):
    """Every topic name given to create_publisher in a file (as literal strings or a PUBLISHES[...] lookup)."""
    tree = ast.parse(path.read_text(encoding="utf-8"))
    consts = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign) and isinstance(node.value, ast.Tuple):
            for t in node.targets:
                if isinstance(t, ast.Name):
                    consts[t.id] = [e.value for e in node.value.elts if isinstance(e, ast.Constant)]
    out = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, "attr", "") == "create_publisher":
            arg = node.args[1]
            if isinstance(arg, ast.Constant):
                out.append(arg.value)
            elif isinstance(arg, ast.Subscript) and isinstance(arg.value, ast.Name):
                out.append(consts[arg.value.id][arg.slice.value])
            else:
                raise AssertionError(f"{path.name}: publisher topic not a literal")
    return out


def test_the_node_publishes_only_advice_never_motion():
    pubs = []
    for f in sorted(SRC.glob("*.py")):
        pubs += topics_published(f)
    assert sorted(pubs) == ["ai/advice", "detections", "detections/image"]
    text = "\n".join(f.read_text(encoding="utf-8") for f in AI.rglob("*.py"))
    for bad in ("cmd_vel", "setup", "knees", "Twist"):          # not even mentioned in code, bar this docstring line
        hits = [ln for ln in text.splitlines() if re.search(rf"\b{bad}\b", ln) and "never" not in ln
                and "setuptools" not in ln and "setup(" not in ln and "import setup" not in ln]
        assert not hits, (bad, hits)
    assert "remappings" not in (AI / "launch" / "ai.launch.py").read_text(encoding="utf-8")


def test_the_model_is_fetched_and_checked_not_committed():
    sh = (ROOT / "sim" / "fetch_ai_model.sh").read_text(encoding="utf-8")
    assert "releases/download/0.1.1rc0/yolox_nano.onnx" in sh and "Apache-2.0" in sh
    assert re.search(r"SHA=[0-9a-f]{64}\n", sh) and "sha256sum -c" in sh
    assert not list(ROOT.rglob("*.onnx"))
