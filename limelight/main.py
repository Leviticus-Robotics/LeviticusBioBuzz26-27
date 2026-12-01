"""Run the Limelight pipeline locally against a directory of test images."""

import logging
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import tyro
from PIL import Image, ImageOps
from pillow_heif import register_heif_opener

from pipeline import runPipeline


logger = logging.getLogger(__name__)

PROJECT_DIR = Path(__file__).resolve().parent
DEFAULT_INPUT_DIR = PROJECT_DIR / "assets" / "extra"
IMAGE_SUFFIXES = {".heic", ".heif", ".jpg", ".jpeg", ".png", ".bmp"}


@dataclass
class Args:
    """Run pipeline.py on local images and save annotated results."""

    input: Path = DEFAULT_INPUT_DIR
    """Directory containing the source images."""

    output: Optional[Path] = None
    """Output directory; defaults to the input path with assets replaced."""


def read_image(path):
    """Read any supported image as an OpenCV BGR array."""
    if path.suffix.lower() not in IMAGE_SUFFIXES:
        raise ValueError("Unsupported image format: {}".format(path.suffix))

    with Image.open(path) as image:
        oriented = ImageOps.exif_transpose(image)
        rgb = np.asarray(oriented.convert("RGB"))
    return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)


def default_output_dir(input_dir):
    """Map a project assets path to the corresponding output path."""
    assets_dir = PROJECT_DIR / "assets"
    try:
        relative = input_dir.relative_to(assets_dir)
    except ValueError:
        # For an input outside this project's assets directory, retain its
        # final directory name beneath the project's output directory.
        relative = Path(input_dir.name)
    return PROJECT_DIR / "output" / relative


def output_path_for(source, input_dir, output_dir):
    """Mirror the input path, using JPEG for annotated HEIC images."""
    destination = output_dir / source.relative_to(input_dir)
    return destination.with_suffix(".jpg")


def process_directory(input_dir, output_dir):
    register_heif_opener()
    image_paths = sorted(
        path
        for path in input_dir.rglob("*")
        if path.is_file() and path.suffix.lower() in IMAGE_SUFFIXES
    )
    if not image_paths:
        raise RuntimeError("No supported images found in {}".format(input_dir))

    failures = []
    for source in image_paths:
        image = read_image(source)
        if image is None:
            failures.append((source, "could not decode image"))
            continue

        started = time.perf_counter()
        _contour, annotated, llpython = runPipeline(image, [])
        elapsed_ms = (time.perf_counter() - started) * 1000.0

        destination = output_path_for(source, input_dir, output_dir)
        destination.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(destination), annotated):
            failures.append((source, "could not write {}".format(destination)))
            continue

        logger.info(
            "%s -> %s | %6.1f ms | %d ball(s)",
            source.relative_to(input_dir),
            destination.relative_to(output_dir),
            elapsed_ms,
            int(llpython[5]),
        )

    if failures:
        details = "; ".join(
            "{}: {}".format(path, error) for path, error in failures
        )
        raise RuntimeError("{} image(s) failed: {}".format(len(failures), details))

    return len(image_paths)


def main():
    logging.basicConfig(
        level=logging.INFO,
        format="%(levelname)s %(message)s",
    )
    args = tyro.cli(Args)

    input_dir = args.input.resolve()
    output_dir = (
        args.output.resolve()
        if args.output is not None
        else default_output_dir(input_dir)
    )
    count = process_directory(input_dir, output_dir)
    logger.info("Saved %d annotated image(s) to %s", count, output_dir)


if __name__ == "__main__":
    main()
