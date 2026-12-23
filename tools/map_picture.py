#!/usr/bin/env python3
"""Turns the map images of two runs into the pictures of the README.

    build/slam run data/museum.scans --out results/tmp/with
    build/slam run data/museum.scans --mode no-loops --out results/tmp/without
    python3 tools/map_picture.py results/tmp/with.png results/tmp/without.png
"""
import sys
from pathlib import Path

from PIL import Image

OUTPUT = Path(__file__).resolve().parent.parent / "docs/images"


def load(path, width):
    Image.MAX_IMAGE_PIXELS = None
    image = Image.open(path).convert("RGB")
    if image.height > image.width:
        image = image.rotate(90, expand=True)
    return image.resize((width, image.height * width // image.width), Image.LANCZOS)


def detail(path, left, top, size=(330, 250)):
    """A part of the 1600 pixel wide picture, enlarged from the original."""
    image = load(path, 3840)
    k = 3840 / 1600
    box = [round(k * v) for v in (left, top, left + size[0], top + size[1])]
    return image.crop(box)


def main():
    with_loops, without = sys.argv[1:3]
    # The round hall, which the walk passes twice.
    before, after = detail(without, 885, 290), detail(with_loops, 945, 285)
    pair = Image.new("RGB", (before.width + after.width + 16, before.height), "white")
    pair.paste(before, (0, 0))
    pair.paste(after, (before.width + 16, 0))
    for picture, name in ((load(with_loops, 1600), "museum.png"), (pair, "round-hall.png")):
        picture = picture.quantize(48, dither=Image.Dither.NONE)
        picture.save(OUTPUT / name, optimize=True)
        print(name, picture.size, (OUTPUT / name).stat().st_size // 1024, "KB")


if __name__ == "__main__":
    main()
