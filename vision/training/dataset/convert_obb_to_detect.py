"""
Convert a YOLO OBB dataset (class x1 y1 x2 y2 x3 y3 x4 y4) into a regular
YOLO detection dataset (class cx cy w h), using the smallest axis-aligned box
that covers the 4 corners.

The source dataset is left untouched. Images are copied to the destination so
it has the images/ + labels/ layout YOLO expects. A preview.html is written in
the destination that draws the original OBB (red) and the new box (green) on
top of each image.

Usage:
    python convert_obb_to_detect.py --src datasets --dst datasets_detect
"""

import argparse
import html
import shutil
from pathlib import Path

IMAGE_EXTENSIONS = {".jpg", ".jpeg", ".png", ".bmp", ".webp"}


def clamp(value):
    return min(max(value, 0.0), 1.0)


def obb_to_box(values):
    xs = [clamp(v) for v in values[0::2]]
    ys = [clamp(v) for v in values[1::2]]
    left, right = min(xs), max(xs)
    top, bottom = min(ys), max(ys)
    return (left + right) / 2, (top + bottom) / 2, right - left, bottom - top


def convert_label_file(src_file, dst_file):
    """Returns a list of (class, obb corners, new box) for the preview."""
    converted = []
    out_lines = []
    for line_number, line in enumerate(src_file.read_text().splitlines(), 1):
        parts = line.split()
        if not parts:
            continue
        if len(parts) != 9:
            raise ValueError(
                f"{src_file}:{line_number}: expected 9 values (class + 4 corners), got {len(parts)}"
            )
        cls = parts[0]
        corners = [float(v) for v in parts[1:]]
        box = obb_to_box(corners)
        out_lines.append(f"{cls} " + " ".join(f"{v:.6f}" for v in box))
        converted.append((cls, corners, box))
    dst_file.write_text("\n".join(out_lines) + ("\n" if out_lines else ""))
    return converted


def write_preview(dst, entries):
    cards = []
    for image_rel, boxes in entries:
        shapes = []
        for cls, corners, (cx, cy, w, h) in boxes:
            points = " ".join(
                f"{corners[i] * 100:.3f},{corners[i + 1] * 100:.3f}" for i in range(0, 8, 2)
            )
            shapes.append(f'<polygon points="{points}" class="obb"/>')
            shapes.append(
                f'<rect x="{(cx - w / 2) * 100:.3f}" y="{(cy - h / 2) * 100:.3f}" '
                f'width="{w * 100:.3f}" height="{h * 100:.3f}" class="box"/>'
            )
        name = html.escape(image_rel)
        cards.append(
            f'<figure><div class="frame"><img src="{name}" alt="{name}">'
            f'<svg viewBox="0 0 100 100" preserveAspectRatio="none">{"".join(shapes)}</svg></div>'
            f"<figcaption>{name} ({len(boxes)} box)</figcaption></figure>"
        )

    page = f"""<!doctype html>
<html><head><meta charset="utf-8"><title>OBB to box preview</title>
<style>
body {{ font-family: sans-serif; background: #111; color: #eee; margin: 16px; }}
.legend span {{ margin-right: 16px; }}
.grid {{ display: grid; grid-template-columns: repeat(auto-fill, minmax(320px, 1fr)); gap: 16px; }}
figure {{ margin: 0; }}
.frame {{ position: relative; }}
.frame img {{ width: 100%; display: block; }}
.frame svg {{ position: absolute; inset: 0; width: 100%; height: 100%; }}
.obb {{ fill: none; stroke: #ff4d4d; stroke-width: 2px; vector-effect: non-scaling-stroke; }}
.box {{ fill: none; stroke: #3dff6e; stroke-width: 2px; vector-effect: non-scaling-stroke; }}
figcaption {{ font-size: 12px; margin-top: 4px; }}
</style></head><body>
<h1>OBB to box preview</h1>
<p class="legend"><span style="color:#ff4d4d">Red: original OBB</span><span style="color:#3dff6e">Green: new box</span></p>
<div class="grid">{"".join(cards)}</div>
</body></html>
"""
    (dst / "preview.html").write_text(page, encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument(
        "--src", default="datasets", help="OBB dataset folder with images/ and labels/"
    )
    parser.add_argument(
        "--dst", default="datasets_detect", help="output folder for the detection dataset"
    )
    args = parser.parse_args()

    src = Path(args.src)
    dst = Path(args.dst)
    if src.resolve() == dst.resolve():
        raise SystemExit("--src and --dst must be different folders")
    if dst.exists() and any(dst.iterdir()):
        raise SystemExit(f"{dst} already exists and is not empty, delete it or pick another --dst")

    images = sorted(p for p in (src / "images").rglob("*") if p.suffix.lower() in IMAGE_EXTENSIONS)
    if not images:
        raise SystemExit(f"no images found in {src / 'images'}")

    preview = []
    total_boxes = 0
    missing_labels = 0
    for image in images:
        rel = image.relative_to(src / "images")
        dst_image = dst / "images" / rel
        dst_label = (dst / "labels" / rel).with_suffix(".txt")
        src_label = (src / "labels" / rel).with_suffix(".txt")
        dst_image.parent.mkdir(parents=True, exist_ok=True)
        dst_label.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(image, dst_image)

        if src_label.exists():
            boxes = convert_label_file(src_label, dst_label)
        else:
            dst_label.write_text("")
            boxes = []
            missing_labels += 1
        total_boxes += len(boxes)
        preview.append(((Path("images") / rel).as_posix(), boxes))

    write_preview(dst, preview)
    print(
        f"{len(images)} images, {total_boxes} boxes converted, {missing_labels} images without labels"
    )
    print(f"output: {dst.resolve()}")
    print(f"preview: {(dst / 'preview.html').resolve()}")


if __name__ == "__main__":
    main()
