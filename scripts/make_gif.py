#!/usr/bin/env python3
"""Turns the frames written by `ofa_viewer --record DIR` into a looping GIF.

    python3 scripts/make_gif.py DIR docs/demo.gif

Needs Pillow (Ubuntu: sudo apt install python3-pil).
"""
import argparse
import pathlib
import sys

from PIL import Image

# Matches kDemoFps (12.5) in apps/viewer/main_window.cpp.
FRAME_MS = 80


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("frames", type=pathlib.Path, help="folder with frame_NNNN.png")
    parser.add_argument("output", type=pathlib.Path, help="GIF to write")
    args = parser.parse_args()

    paths = sorted(args.frames.glob("frame_*.png"))
    if not paths:
        sys.exit(f"No frame_*.png in {args.frames}")

    # A palette per frame: the target's colour sweeps from red to green, and a
    # palette shared by the whole clip leaves too few entries for the colours
    # in between (an orange frame came out green). No dithering: flat colours
    # keep the file small.
    frames = [
        Image.open(p).convert("RGB").quantize(
            colors=256, method=Image.Quantize.FASTOCTREE, dither=Image.Dither.NONE)
        for p in paths
    ]

    args.output.parent.mkdir(parents=True, exist_ok=True)
    frames[0].save(args.output, save_all=True, append_images=frames[1:],
                   duration=FRAME_MS, loop=0, optimize=True)
    size_kb = args.output.stat().st_size / 1024
    print(f"Wrote {args.output}: {len(paths)} frames, {size_kb:.0f} KB")


if __name__ == "__main__":
    main()
