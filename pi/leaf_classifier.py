"""
PMR - Generic leaf disease classifier (NCNN, no torch/ultralytics)
--------------------------------------------------------------------------
Works with any Ultralytics *classify* model exported to NCNN (tomato,
eggplant/brinjal, ...). Class names, image size and task are read from the
model folder's own metadata.yaml, so switching plants = changing MODEL_DIR.

Needs only: ncnn, opencv-python, numpy.

Preprocessing matches Ultralytics' classify pipeline:
  BGR -> RGB, resize shortest side to imgsz (bilinear), center-crop,
  scale to 0..1, channels-first. Exported output = softmax probabilities.

Usage:
    python3 leaf_classifier.py leaf.jpg     # test on an image file
    python3 leaf_classifier.py              # test on one webcam frame

In other code:
    from leaf_classifier import classify
    name, confidence = classify(frame_bgr)
"""

import os
import sys
import numpy as np
import cv2
import ncnn

# ---- Which model to use: change this (or set the LEAF_MODEL_DIR env var) ----
MODEL_DIR = os.path.expanduser(
    os.environ.get("LEAF_MODEL_DIR", "~/eggplant_ncnn_model")
)
# Tomato model: "~/best_ncnn_model"

_net = None
_meta = None


def _read_metadata(model_dir):
    """Minimal metadata.yaml reader (no PyYAML needed)."""
    path = os.path.join(model_dir, "metadata.yaml")
    task, imgsz, names = None, [], {}
    section = None
    with open(path) as f:
        for raw in f:
            line = raw.rstrip("\n")
            if not line.strip():
                continue
            if not line.startswith((" ", "-")):          # top-level key
                key = line.split(":", 1)[0].strip()
                value = line.split(":", 1)[1].strip() if ":" in line else ""
                section = key
                if key == "task":
                    task = value
                continue
            stripped = line.strip()
            if section == "imgsz" and stripped.startswith("-"):
                imgsz.append(int(stripped[1:].strip()))
            elif section == "names" and ":" in stripped:
                idx, name = stripped.split(":", 1)
                names[int(idx.strip())] = name.strip().strip("'\"")
    if task != "classify":
        raise RuntimeError(
            f"{path} says task='{task}', but this module only handles 'classify' models."
        )
    class_names = [names[i] for i in range(len(names))]
    size = imgsz[0] if imgsz else 224
    return class_names, size


def _load():
    global _net, _meta
    if _net is None:
        class_names, size = _read_metadata(MODEL_DIR)
        net = ncnn.Net()
        net.opt.num_threads = 4
        net.load_param(os.path.join(MODEL_DIR, "model.ncnn.param"))
        net.load_model(os.path.join(MODEL_DIR, "model.ncnn.bin"))
        _net, _meta = net, (class_names, size)
    return _net, _meta


def preprocess(frame_bgr, size):
    rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
    h, w = rgb.shape[:2]
    scale = size / min(h, w)
    new_h, new_w = max(size, round(h * scale)), max(size, round(w * scale))
    rgb = cv2.resize(rgb, (new_w, new_h), interpolation=cv2.INTER_LINEAR)
    top = (new_h - size) // 2
    left = (new_w - size) // 2
    rgb = rgb[top:top + size, left:left + size]
    arr = rgb.astype(np.float32) / 255.0
    return np.ascontiguousarray(arr.transpose(2, 0, 1))  # CHW


def _probs(frame_bgr):
    net, (class_names, size) = _load()
    arr = preprocess(frame_bgr, size)
    with net.create_extractor() as ex:
        ex.input("in0", ncnn.Mat(arr).clone())
        _, out0 = ex.extract("out0")
        probs = np.array(out0).flatten()
    return class_names, probs


def classify(frame_bgr):
    """Returns (class_name, confidence) for a BGR image."""
    class_names, probs = _probs(frame_bgr)
    idx = int(np.argmax(probs))
    return class_names[idx], float(probs[idx])


def classify_top3(frame_bgr):
    class_names, probs = _probs(frame_bgr)
    order = np.argsort(probs)[::-1][:3]
    return [(class_names[i], float(probs[i])) for i in order]


if __name__ == "__main__":
    import time

    if len(sys.argv) > 1:
        frame = cv2.imread(sys.argv[1])
        if frame is None:
            sys.exit(f"Could not read image: {sys.argv[1]}")
    else:
        cam = cv2.VideoCapture(0)
        cam.read()
        ok, frame = cam.read()
        cam.release()
        if not ok:
            sys.exit("Could not capture a webcam frame")

    print(f"Model: {MODEL_DIR}")
    t0 = time.time()
    results = classify_top3(frame)
    print(f"Inference took {time.time() - t0:.2f}s")
    for name, conf in results:
        print(f"  {name}: {conf:.3f}")
