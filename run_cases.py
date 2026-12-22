"""
Runs every case and writes each one into its own folder under cases/.

  python run_cases.py

  cases/01_test_field    all planners on the generated test field
  cases/02_real_field    all planners on the field from the segmentation heatmap
  cases/03_soft_no_go    risk-weighted routes (distance against risk), both fields
  cases/04_energy_turns  coverage paths optimized for energy (length + turning), both fields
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
    test = run_field("Test field", "01_test_field")
    make_visuals.make_html(test, out("01_test_field", "index.html"))
    plot_results.plot_soft(test, out("03_soft_no_go", "test_field_soft_no_go.png"))
    plot_results.plot_energy(test, out("04_energy_turns", "test_field_energy_turns.png"))

    # 2. real field from the segmentation heatmap (80 units wide, battery 250)
    hp.field_size = 80
    real = run_field("Real field", "02_real_field", heatmap_path=HEATMAP, battery_limit=250.0, budget=120)
    plot_results.plot_soft(real, out("03_soft_no_go", "real_field_soft_no_go.png"))
    plot_results.plot_energy(real, out("04_energy_turns", "real_field_energy_turns.png"))
