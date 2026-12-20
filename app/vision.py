"""Wrist camera snapshots (sim or real) and cup detection.

Detection: dark-red paper cup on a white table.
- Colour detector (free, no API): red-dominant pixels -> largest blob -> bbox.
- OpenAI vision (optional, when OPENAI_API_KEY is set): asks for the cup bbox as JSON.
"""
import base64
import math
import io
import json
import os
import subprocess
import time
from pathlib import Path

import numpy as np
from PIL import Image

SIM_DIR = Path("/tmp/hebbian-server")
REAL_CAMERA = "host4_arm1_wrist"


def is_sim() -> bool:
    return os.environ.get("RUA_LOCAL") == "1"


def snapshot(out: Path, camera: str = "wrist") -> Image.Image:
    """Grab one wrist frame. Sim: the plant renders on request. Real: `rua camera snapshot`."""
    out.parent.mkdir(parents=True, exist_ok=True)
    if is_sim():
        (SIM_DIR / "wrist.jpg").unlink(missing_ok=True)
        (SIM_DIR / "snap.req").write_text(camera)
        for _ in range(100):
            if (SIM_DIR / "wrist.jpg").exists():
                out.write_bytes((SIM_DIR / "wrist.jpg").read_bytes())
                break
            time.sleep(0.1)
        else:
            raise TimeoutError("sim did not render a wrist frame")
    else:
        subprocess.run(["rua", "camera", "snapshot", REAL_CAMERA, "--out", str(out)], check=True,
                       capture_output=True)
    return Image.open(out).convert("RGB")


def detect_red_cup(img: Image.Image) -> dict | None:
    """Return {'bbox': [x0,y0,x1,y1], 'center': [u,v], 'bottom': [u,v], 'px': n} in pixels."""
    a = np.asarray(img).astype(np.int16)
    r, g, b = a[..., 0], a[..., 1], a[..., 2]
    mask = (r > 60) & (r > g + 35) & (r > b + 30)  # dark red / maroon, not white, not grey
    if mask.sum() < 40:
        return None
    # Largest connected blob (4-neighbour flood fill on a downsampled mask keeps it cheap).
    step = max(1, img.width // 160)
    m = mask[::step, ::step]
    seen = np.zeros_like(m, dtype=bool)
    best = []
    for y0, x0 in zip(*np.nonzero(m)):
        if seen[y0, x0]:
            continue
        stack, blob = [(y0, x0)], []
        seen[y0, x0] = True
        while stack:
            y, x = stack.pop()
            blob.append((y, x))
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                ny, nx = y + dy, x + dx
                if 0 <= ny < m.shape[0] and 0 <= nx < m.shape[1] and m[ny, nx] and not seen[ny, nx]:
                    seen[ny, nx] = True
                    stack.append((ny, nx))
        if len(blob) > len(best):
            best = blob
    ys = np.array([p[0] for p in best]) * step
    xs = np.array([p[1] for p in best]) * step
    x0, x1, y0, y1 = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
    return {"bbox": [x0, y0, x1, y1], "center": [(x0 + x1) / 2, (y0 + y1) / 2],
            "bottom": [(x0 + x1) / 2, y1], "px": len(best) * step * step, "source": "colour"}


def detect_openai(img: Image.Image, model: str | None = None) -> dict | None:
    """One cheap vision call: low-detail image, JSON bbox. Returns None if no key or no cup."""
    if not os.environ.get("OPENAI_API_KEY"):
        return None
    from openai import OpenAI

    buf = io.BytesIO()
    img.save(buf, format="JPEG", quality=80)
    url = "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode()
    resp = OpenAI().responses.create(
        model=model or os.environ.get("OPENAI_VISION_MODEL", "gpt-6.3-astra"),
        input=[{"role": "user", "content": [
            {"type": "input_text", "text":
                f"Image is {img.width}x{img.height}. Find the paper cup. Reply ONLY JSON: "
                '{"found": bool, "bbox": [x0,y0,x1,y1]} in pixels.'},
            {"type": "input_image", "image_url": url, "detail": "low"},
        ]}],
    )
    try:
        d = json.loads(resp.output_text.strip().strip("`").removeprefix("json"))
    except json.JSONDecodeError:
        return None
    if not d.get("found"):
        return None
    x0, y0, x1, y1 = d["bbox"]
    return {"bbox": [x0, y0, x1, y1], "center": [(x0 + x1) / 2, (y0 + y1) / 2],
            "bottom": [(x0 + x1) / 2, y1], "source": "openai"}


def detect_cup(img: Image.Image) -> dict | None:
    return detect_openai(img) or detect_red_cup(img)


def annotate(img: Image.Image, det: dict | None, out: Path) -> None:
    from PIL import ImageDraw

    im = img.copy()
    if det:
        d = ImageDraw.Draw(im)
        d.rectangle(det["bbox"], outline=(0, 255, 0), width=3)
        u, v = det["center"]
        d.ellipse([u - 4, v - 4, u + 4, v + 4], fill=(0, 255, 0))
    im.save(out)


CAMERA = json.loads((Path(__file__).resolve().parent.parent / "sim/home_camera.json").read_text())


def pixel_to_world(u: float, v: float, width: int, height: int, plane_z: float) -> list[float]:
    """Cast the ray through pixel (u, v) of the wrist camera at HOME onto the plane z = plane_z.
    MuJoCo camera frame: +x right, +y up, looks along -z. Same model is assumed for the real arm
    (no optical calibration is provided), so treat real results as a first estimate."""
    f = (height / 2) / math.tan(math.radians(CAMERA["fovy_deg"]) / 2)
    ray_cam = np.array([(u - width / 2) / f, -(v - height / 2) / f, -1.0])
    R = np.array(CAMERA["xmat"]).reshape(3, 3)
    ray = R @ ray_cam
    origin = np.array(CAMERA["pos"])
    t = (plane_z - origin[2]) / ray[2]
    return (origin + t * ray).round(4).tolist()
