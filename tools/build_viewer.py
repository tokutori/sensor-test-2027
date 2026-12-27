"""Build the web viewer with the source commit and its calendar date."""
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
ASSETS = (
    "index.html", "style.css", "app.js", "log.js", "live.js", "klee.woff2", "OFL.txt",
    "model.js", "floor.js", "coach.js", "qr.js", "sweep.js", "records.js", "river.js",
    "video.js", "waves.js", "three.js", "three-license.txt",
)
STAMP = b"$Format:%H %cs$"


def git_stamp(root):
    # Never inherit a parent repository when building an extracted archive.
    if not (root / ".git").exists():
        return b""
    try:
        stamp = subprocess.check_output(
            ["git", "log", "-1", "--no-show-signature", "--format=%H %cs", "HEAD"],
            cwd=root, stderr=subprocess.DEVNULL, timeout=5,
        ).strip()
    except (OSError, subprocess.SubprocessError):
        return b""
    if re.fullmatch(rb"[0-9a-f]{40} \d{4}-\d{2}-\d{2}", stamp):
        return stamp
    return b""


def build_viewer(root=ROOT):
    """Take one snapshot per build so the scripts and their ID stay together."""
    assets = {name: (root / "viewer" / name).read_bytes() for name in ASSETS}
    # Git archives already contain the expanded stamp via export-subst.
    if STAMP in assets["records.js"]:
        assets["records.js"] = assets["records.js"].replace(STAMP, git_stamp(root))
    return assets


if __name__ == "__main__":
    output = ROOT / "target" / "viewer"
    output.mkdir(parents=True, exist_ok=True)
    for name, content in build_viewer().items():
        (output / name).write_bytes(content)
    print(output)
