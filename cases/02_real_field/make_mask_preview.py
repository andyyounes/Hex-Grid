"""Shows how the no-go mask and field outline were pulled out of the segmentation heatmap."""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
os.chdir(os.path.dirname(os.path.abspath(__file__)))
import hex_path_planning as hp

hp.field_size = 80
src = "segmentation_heatmap.jpg"
no_go, valid = hp.mask_from_heatmap(src, clean_path="heatmap_lines_removed.png")
fx, fy = hp.fence_from_valid(valid)

fig, axes = plt.subplots(1, 3, figsize=(18, 6))
axes[0].imshow(Image.open(src))
axes[0].set_title("1. Segmentation heatmap (with old hexagon lines)")
axes[1].imshow(Image.open("heatmap_lines_removed.png"))
axes[1].set_title("2. Hexagon lines removed")
show = np.zeros(no_go.shape + (3,))
show[valid] = [1, 1, 1]
show[no_go & valid] = [0.85, 0.1, 0.1]
axes[2].imshow(show, extent=[0, hp.field_size, 0, hp.field_size])
axes[2].plot(fx, fy, "k-", linewidth=1.5)
axes[2].set_title("3. No-go mask (red) and field outline")
for ax in axes:
    ax.set_xticks([])
    ax.set_yticks([])
fig.tight_layout(rect=(0, 0, 1, 0.95))
import plot_results
for name, _ in plot_results.save_panels(fig, "mask_preview.png", dpi=100, names=["heatmap", "lines_removed", "no_go_mask"]):
    print(name)
