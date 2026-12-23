#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Renders the animation of the README: a crash seen in two views, side by side, as a GIF.

    tools/make-animation.py build/release/bin/impactsim docs/delorean.gif --vehicle delorean

Needs Pillow, and a Vulkan driver for impactsim (a software one will do)."""
import argparse
import pathlib
import subprocess
import tempfile

from PIL import Image, ImageDraw

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("impactsim", help="the impactsim executable")
parser.add_argument("output", help="the GIF to write")
parser.add_argument("--vehicle", default="delorean")
parser.add_argument("--scenario", default="fullWidthFrontal")
parser.add_argument("--solver", default="finiteElement")
parser.add_argument("--mesh", type=float, default=0.06, help="edge length of the shell, in metres")
parser.add_argument("--time", type=float, default=0.11, help="simulated seconds shown")
parser.add_argument("--pictures", type=int, default=45)
parser.add_argument("--views", nargs="+", default=["realistic", "stress"])
parser.add_argument("--width", type=int, default=440, help="of one view, in pixels")
parser.add_argument("--height", type=int, default=280)
parser.add_argument("--yaw", type=float, default=122)
parser.add_argument("--pitch", type=float, default=15)
parser.add_argument("--distance", type=float, default=6.6)
options = parser.parse_args()

with tempfile.TemporaryDirectory() as directory:
    strips = []
    for view in options.views:
        # Drawn at twice the size and reduced: smoother edges than the renderer's own on thin lines.
        subprocess.run([options.impactsim, "render", "--vehicle", options.vehicle, "--scenario", options.scenario, "--solver", options.solver, "--mesh", str(options.mesh),
                        "--time", str(options.time), "--mode", view, "--sequence", str(options.pictures), "--width", str(2 * options.width),
                        "--height", str(2 * options.height), "--yaw", str(options.yaw), "--pitch", str(options.pitch), "--distance", str(options.distance),
                        "--png", str(pathlib.Path(directory) / f"{view}.png")], check=True)
        strips.append([Image.open(pathlib.Path(directory) / f"{view}-{i:03}.png").convert("RGB").resize((options.width, options.height), Image.LANCZOS)
                       for i in range(options.pictures)])

    frames = []
    for i in range(options.pictures):
        frame = Image.new("RGB", (options.width * len(strips) + 2 * (len(strips) - 1), options.height), (10, 13, 20))
        for column, strip in enumerate(strips):
            frame.paste(strip[i], (column * (options.width + 2), 0))
        milliseconds = 1000 * options.time * i / (options.pictures - 1)
        draw = ImageDraw.Draw(frame)
        draw.rectangle((8, 8, 70, 24), fill=(10, 13, 20))
        draw.text((13, 10), f"{milliseconds:5.1f} ms", fill=(242, 245, 250))
        frames.append(frame)

# One palette for the whole film, taken from a few of its pictures: no flicker from one picture to the next.
sample = Image.new("RGB", (frames[0].width, frames[0].height * 4))
for row, index in enumerate((0, len(frames) // 3, 2 * len(frames) // 3, len(frames) - 1)):
    sample.paste(frames[index], (0, row * frames[0].height))
palette = sample.quantize(colors=255, method=Image.MEDIANCUT)
indexed = [frame.quantize(palette=palette, dither=Image.FLOYDSTEINBERG) for frame in frames]
# Slow motion, with a pause on the first and on the last picture.
durations = [900] + [90] * (len(indexed) - 2) + [1800]
indexed[0].save(options.output, save_all=True, append_images=indexed[1:], duration=durations, loop=0, optimize=False, disposal=1)
print(f"{options.output}: {len(indexed)} pictures, {pathlib.Path(options.output).stat().st_size / 1e6:.1f} MB")
