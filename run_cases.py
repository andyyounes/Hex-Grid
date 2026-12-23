"""
Runs every case and writes each one into its own folder under cases/.

  python run_cases.py

  cases/01_test_field    all planners on a generated field modelled on my drone photo
  cases/02_real_field    all planners on the field from the segmentation heatmap
  cases/03_soft_no_go    risk-weighted routes (distance against risk), both fields
  cases/04_energy_turns  energy (length + turning), emergency reserve and safe landing, both fields
"""

import json
import os

import matplotlib
matplotlib.use("Agg")

import hex_path_planning as hp
import make_visuals
import plot_results

HERE = os.path.dirname(os.path.abspath(__file__))
CASES = os.path.join(HERE, "cases")
HEATMAP = os.path.join(CASES, "02_real_field", "segmentation_heatmap.jpg")


def out(case, name):
    folder = os.path.join(CASES, case)
    os.makedirs(folder, exist_ok=True)
    return os.path.join(folder, name)


def field_preview(path):
    """The generated field and what the segmentation finds in it."""
    import matplotlib.pyplot as plt
    import numpy as np
    img, valid, (fx, fy) = hp.make_reference_field()
    no_go, veg, building, roads = hp.segment_field(img, valid)
    seg = np.full(img.shape, 255, dtype=np.uint8)
    seg[~valid] = (40, 40, 40)
    seg[roads & ~veg] = (0, 190, 255)
    seg[veg] = (220, 30, 30)
    seg[building] = (255, 210, 0)
    fig, axes = plt.subplots(1, 2, figsize=(14, 7))
    axes[0].imshow(img)
    axes[0].set_title("Generated field (modelled on my drone photo)")
    axes[1].imshow(seg)
    axes[1].set_title("Segmentation: shrubs (red) and building (yellow) are no-go,\nroads (blue) are a soft cost")
    for ax in axes:
        ax.set_xticks([])
        ax.set_yticks([])
    fig.tight_layout()
    plot_results.save_panels(fig, path, dpi=100, names=["field", "segmentation"])
    plt.close(fig)


def run_field(label, case, **kwargs):
    print(f"\n===== {label} =====")
    data, *_ = hp.run(out_json=out(case, "results.json"), **kwargs)
    hp.print_report(data)
    with open(out(case, "results.json")) as f:
        data = json.load(f)
    plot_results.plot_routes(data, out(case, "routes.png"))
    plot_results.plot_comparison(data, out(case, "comparison.png"))
    return data


if __name__ == "__main__":
    # 1. test field (radius 2, 60 units wide)
    hp.field_size = 60
    plot_results.BACKGROUND = out("01_test_field", "results_field.png")
    hp.make_reference_field()                                   # warm-up, same seed every run
    from PIL import Image
    Image.fromarray(hp.make_reference_field()[0]).save(plot_results.BACKGROUND)
    test = run_field("Test field", "01_test_field", battery_limit=250.0)
    make_visuals.make_html(test, out("01_test_field", "index.html"))
    field_preview(out("01_test_field", "field_preview.png"))
    plot_results.plot_soft(test, out("03_soft_no_go", "test_field_soft_no_go.png"))
    plot_results.plot_energy(test, out("04_energy_turns", "test_field_energy_turns.png"))
    plot_results.plot_emergency(test, out("04_energy_turns", "test_field_emergency_stops.png"))

    # 2. real field from the segmentation heatmap (80 units wide, battery 250)
    hp.field_size = 80
    plot_results.BACKGROUND = None
    real = run_field("Real field", "02_real_field", heatmap_path=HEATMAP, battery_limit=250.0, budget=120)
    plot_results.plot_soft(real, out("03_soft_no_go", "real_field_soft_no_go.png"))
    plot_results.plot_energy(real, out("04_energy_turns", "real_field_energy_turns.png"))
    plot_results.plot_emergency(real, out("04_energy_turns", "real_field_emergency_stops.png"))
