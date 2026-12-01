import json
from pathlib import Path

import cv2
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageOps
from pillow_heif import register_heif_opener

register_heif_opener()
root = Path(__file__).resolve().parents[2] / "limelight"
scope = {"np": np, "cv2": cv2, "__name__": "radius_test"}
source = "".join(json.loads((root / "testing3.ipynb").read_text())["cells"][1]["source"])
exec(source, scope)
output = root / "output" / "radius_recovery"
output.mkdir(parents=True, exist_ok=True)

for path in sorted((root / "assets/extra").glob("*.HEIC")):
    with Image.open(path) as image:
        bgr = cv2.cvtColor(np.asarray(ImageOps.exif_transpose(image).convert("RGB")),
                           cv2.COLOR_RGB2BGR)
    results = []
    for fraction in (0.03, 0.012):
        config = scope["ProcessorConfig"](
            min_radius_fraction=fraction,
            canny_low=50, canny_high=100,
            color_verifier=scope["palette_verifier"],
        )
        processor = scope["Processor"](config)
        hsv, edges, _, working = processor.preprocess(bgr)
        candidates, _, _ = processor.find_candidates(edges)
        verified = processor.verify_candidates(candidates, edges, working)
        verifier = config.color_verifier
        scored = verifier.score(hsv, scope["ColorSpace"].HSV, verified)
        final, _ = scope["suppress_nested"](
            [item for item in scored if item["color_score"] >= verifier.min_fraction]
        )
        results.append((candidates, final, working))

    fig, axes = plt.subplots(1, 2, figsize=(10, 8))
    for ax, result, label in zip(axes, results, ("11px minimum", "5px minimum")):
        ax.imshow(cv2.cvtColor(result[2], cv2.COLOR_BGR2RGB))
        for item in result[1]:
            cx, cy, radius = item["circle"]
            ax.add_patch(plt.Circle((cx, cy), radius, fill=False,
                                    edgecolor="lime", linewidth=1.5))
            ax.text(cx, cy, item["color"], color="white", fontsize=7)
        ax.set_title(f"{label}: {len(result[1])} final")
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(output / f"{path.stem}.png", dpi=110)
    plt.close(fig)
    print(path.stem, f"candidates {len(results[0][0])}->{len(results[1][0])}",
          f"final {len(results[0][1])}->{len(results[1][1])}", flush=True)
