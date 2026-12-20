"""External USB webcam ("Streaming Webcams") watching the real arm: ground-truth feedback.

    uv run python app/extcam.py snap                 # one frame -> runs/real/extcam.jpg
    uv run python app/extcam.py record --seconds 60  # video     -> runs/real/extcam_<time>.mp4

From code:  rec = extcam.start("runs/real/x.mp4"); ...; extcam.stop(rec)
Device is found by name so it survives the index changing when cameras are plugged in.
"""
import re
import subprocess
import time
from pathlib import Path

from cyclopts import App

NAME = "Streaming Webcams"
OUT = Path(__file__).resolve().parent.parent / "runs" / "real"
app = App(help="Snapshot / record the external camera.", version_flags=())


def device() -> str:
    out = subprocess.run(["ffmpeg", "-hide_banner", "-f", "avfoundation", "-list_devices", "true", "-i", ""],
                         capture_output=True, text=True).stderr
    video = out.split("audio devices")[0]
    m = re.search(r"\[(\d+)\] " + re.escape(NAME), video)
    if not m:
        raise SystemExit(f"Camera '{NAME}' not found. Plugged in?")
    return m.group(1)


def _input() -> list[str]:
    return ["ffmpeg", "-hide_banner", "-loglevel", "error", "-f", "avfoundation",
            "-framerate", "30", "-video_size", "1280x720", "-pixel_format", "nv12", "-i", device()]


def snapshot(path: Path = OUT / "extcam.jpg") -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run([*_input(), "-frames:v", "1", "-y", str(path)], check=True)
    return path


def start(path: Path) -> subprocess.Popen:
    path.parent.mkdir(parents=True, exist_ok=True)
    return subprocess.Popen([*_input(), "-c:v", "h264_videotoolbox", "-b:v", "3M", "-y", str(path)],
                            stdin=subprocess.PIPE)


def stop(proc: subprocess.Popen) -> None:
    proc.communicate(b"q", timeout=10)  # 'q' lets ffmpeg finish the mp4 properly


@app.command
def snap():
    print(snapshot())


@app.command
def record(*, seconds: float = 30.0):
    path = OUT / f"extcam_{time.strftime('%H%M%S')}.mp4"
    rec = start(path)
    try:
        time.sleep(seconds)
    except KeyboardInterrupt:
        pass
    stop(rec)
    print(path)


if __name__ == "__main__":
    app()
