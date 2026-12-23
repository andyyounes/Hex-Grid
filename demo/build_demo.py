"""Builds demo/index.html from demo/template.html with the two example fields embedded,
so the page works from a file, GitHub Pages or anywhere else. Run from the repository root."""
import base64
import io
import os

from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)


def b64(path, w=700):
    im = Image.open(path).convert("RGB")
    im = im.resize((w, round(im.height * w / im.width)), Image.LANCZOS)
    buf = io.BytesIO()
    im.save(buf, "JPEG", quality=82)
    return "data:image/jpeg;base64," + base64.b64encode(buf.getvalue()).decode()


page = open(os.path.join(HERE, "template.html")).read()
page = page.replace("__HEATMAP__", b64(os.path.join(ROOT, "cases", "02_real_field", "segmentation_heatmap.jpg")))
page = page.replace("__TESTFIELD__", b64(os.path.join(ROOT, "cases", "01_test_field", "results_field.png")))
open(os.path.join(HERE, "index.html"), "w").write(page)
print("demo/index.html written")
