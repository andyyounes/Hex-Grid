"""
Puts the QDrone 2 photos (one per hexagon centre, from qdrone_missions.py --backend qlabs) together:
  photos/<field>/contact_sheet.jpg   every photo in flight order, labelled with its hexagon
  photos/<field>/photo_map.png       each photo drawn on its own hexagon over the field

Run from the repository root:  python cases/12_qdrone_sim/photo_map.py [--field test_field]
"""
import argparse
import glob
import json
import math
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, ROOT)
import hex_path_planning as hp  # noqa: E402
import plot_results as pr  # noqa: E402

CASES = {"test_field": "01_test_field", "real_field": "02_real_field"}


def load(field):
    shots = []
    for path in sorted(glob.glob(os.path.join(HERE, "photos", field, "flight_*", "photos.json"))):
        folder = os.path.dirname(path)
        for s in json.load(open(path)):
            s["path"] = os.path.join(folder, s["file"])
            s["flight"] = os.path.basename(folder)
            if os.path.exists(s["path"]):
                shots.append(s)
    return shots


def contact_sheet(shots, out, thumb=(160, 120), cols=10):
    rows = math.ceil(len(shots) / cols)
    sheet = Image.new("RGB", (cols * thumb[0], rows * (thumb[1] + 18)), "white")
    draw = ImageDraw.Draw(sheet)
    for i, s in enumerate(shots):
        x, y = (i % cols) * thumb[0], (i // cols) * (thumb[1] + 18)
        sheet.paste(Image.open(s["path"]).convert("RGB").resize(thumb), (x, y))
        draw.text((x + 4, y + thumb[1] + 3), f"{s['flight'][-2:]} hex {s['hexagon']}", fill="black")
    sheet.save(out, quality=88)


def photo_map(field, shots, scale, out):
    d = json.load(open(os.path.join(ROOT, "cases", CASES[field], "results.json")))
    size, r = d["params"]["field_size"], d["params"]["radius"]
    hp.field_size = size
    pr.BACKGROUND = None
    fig, ax = plt.subplots(figsize=(9, 9))
    pr.draw_grid(ax, d["cells"], d["params"]["rotation"], d["fence"])
    half = r * math.sqrt(3) / 2                      # photo drawn inside its hexagon
    for s in shots:
        cx, cy = s["target"][0] / scale + size / 2, s["target"][1] / scale + size / 2
        img = Image.open(s["path"]).convert("RGB")
        w, h = img.size
        hw, hh = half, half * h / w
        ax.imshow(img, extent=[cx - hw, cx + hw, cy - hh, cy + hh], zorder=3)
    ax.set_xlim(0, size)
    ax.set_ylim(0, size)
    ax.set_title(f"{field.replace('_', ' ').capitalize()}: {len(shots)} QDrone 2 photos, each on its hexagon")
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--field", choices=["test_field", "real_field", "both"], default="both")
    ap.add_argument("--scale", type=float, default=0.25, help="metres per field unit, as used for the flights")
    a = ap.parse_args()
    for field in (["test_field", "real_field"] if a.field == "both" else [a.field]):
        shots = load(field)
        if not shots:
            print(f"{field}: no photos yet (fly with --backend qlabs first)")
            continue
        folder = os.path.join(HERE, "photos", field)
        contact_sheet(shots, os.path.join(folder, "contact_sheet.jpg"))
        photo_map(field, shots, a.scale, os.path.join(folder, "photo_map.png"))
        print(f"{field}: {len(shots)} photos -> {folder}")


if __name__ == "__main__":
    main()
