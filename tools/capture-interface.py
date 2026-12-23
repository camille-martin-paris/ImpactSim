#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Records the animation of the interface shown in the README: a test run from the page, then played in several views.

    tools/capture-interface.py build/release/bin/impactsim docs/interface.gif --language en

Drives a headless Firefox through Marionette, its remote protocol; needs Firefox on the PATH, Pillow, and a Vulkan driver
for impactsim (a software one will do)."""
import argparse
import base64
import io
import json
import pathlib
import socket
import subprocess
import tempfile
import time

from PIL import Image

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument("impactsim", help="the impactsim executable")
parser.add_argument("output", help="the GIF to write")
parser.add_argument("--language", default="en", choices=["en", "fr"])
parser.add_argument("--port", type=int, default=9147)
parser.add_argument("--width", type=int, default=1440, help="of the window, in pixels")
parser.add_argument("--height", type=int, default=1010)
parser.add_argument("--scale", type=float, default=2 / 3, help="of the animation against the window")
parser.add_argument("--views", nargs="+", default=["hiddenLine", "plasticStrain", "xray"])
parser.add_argument("--pictures", type=int, default=15, help="per view")
parser.add_argument("--until", type=float, default=120, help="instant of the last picture, in milliseconds")
parser.add_argument("--scenario", type=int, default=6, help="index of the configuration in the page")
parser.add_argument("--vehicle", type=int, default=1)
parser.add_argument("--opponent", type=int, default=2)
parser.add_argument("--solver", type=int, default=2)
options = parser.parse_args()


class Marionette:
    """The few commands of Firefox's remote protocol this script needs."""

    def __init__(self, port=2828):
        for _ in range(150):
            try:
                self.socket = socket.create_connection(("127.0.0.1", port))
                break
            except OSError:
                time.sleep(0.2)
        self.sent = 0
        self.buffer = b""
        self.read()

    def read(self):
        while b":" not in self.buffer:
            self.buffer += self.socket.recv(65536)
        length, rest = self.buffer.split(b":", 1)
        while len(rest) < int(length):
            rest += self.socket.recv(1 << 20)
        self.buffer = rest[int(length):]
        return json.loads(rest[:int(length)])

    def command(self, name, **parameters):
        self.sent += 1
        message = json.dumps([0, self.sent, name, parameters]).encode()
        self.socket.sendall(str(len(message)).encode() + b":" + message)
        answer = self.read()
        if answer[2]:
            raise RuntimeError(answer[2])
        return answer[3]

    def script(self, text, *arguments):
        return self.command("WebDriver:ExecuteScript", script=text, args=list(arguments))["value"]

    def picture(self):
        return Image.open(io.BytesIO(base64.b64decode(self.command("WebDriver:TakeScreenshot", full=False)["value"]))).convert("RGB")


server = subprocess.Popen([options.impactsim, "--serve", "--port", str(options.port)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
profile = tempfile.mkdtemp(prefix="impactsim-capture")
firefox = subprocess.Popen(["firefox", "--headless", "--marionette", "--no-remote", "--profile", profile, f"--width={options.width}", f"--height={options.height}"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
frames, durations = [], []
try:
    browser = Marionette()
    browser.command("WebDriver:NewSession", capabilities={})
    browser.command("WebDriver:SetWindowRect", width=options.width, height=options.height)
    address = f"http://127.0.0.1:{options.port}/"
    browser.command("WebDriver:Navigate", url=address)
    browser.script("localStorage.setItem('impactsim.language', arguments[0])", options.language)
    browser.command("WebDriver:Navigate", url=address)
    time.sleep(4)
    click = lambda selector: browser.script("document.querySelector(arguments[0]).click()", selector)
    for group, index in (("scenarios", options.scenario), ("vehicles", options.vehicle), ("opponents", options.opponent), ("solvers", options.solver)):
        click(f"#{group} button:nth-child({index + 1})")
    click("#run")
    for _ in range(600):
        time.sleep(1)
        if browser.script("return impactsim.status.state === 'done' && impactsim.status.scenario[0] === arguments[0]", options.scenario):
            break
    else:
        raise SystemExit("the test did not finish")
    browser.script("if (impactsim.playing) document.getElementById('play').click()")
    browser.script("document.querySelector('#scenarios [aria-checked=true]').scrollIntoView({block: 'nearest'})")
    views = browser.script("return impactsim.catalogue.views")
    for view in options.views:
        click(f"#modes button:nth-child({views.index(view) + 1})")
        for picture in range(options.pictures):
            instant = options.until * picture / (options.pictures - 1)
            browser.script("const slider = document.getElementById('time'); slider.value = arguments[0]; slider.dispatchEvent(new Event('input'))", instant)
            # The page asks the engine for a sharp picture once the slider rests.
            time.sleep(2.0 if picture == 0 else 1.4)
            shot = browser.picture()
            frames.append(shot.resize((round(shot.width * options.scale), round(shot.height * options.scale)), Image.LANCZOS))
            durations.append(1100 if picture == 0 else 1600 if picture == options.pictures - 1 else 140)
finally:
    try:
        browser.command("Marionette:Quit")
    except Exception:
        firefox.terminate()
    firefox.wait(timeout=30)
    server.terminate()
    server.wait(timeout=30)

# One palette per view, taken from three of its pictures: no flicker within a view, and each keeps the colours of its scale.
indexed = []
for view in range(len(options.views)):
    own = frames[view * options.pictures:(view + 1) * options.pictures]
    chosen = [own[0], own[len(own) // 2], own[-1]]
    sample = Image.new("RGB", (own[0].width, own[0].height * len(chosen)))
    for row, frame in enumerate(chosen):
        sample.paste(frame, (0, row * own[0].height))
    palette = sample.quantize(colors=255, method=Image.FASTOCTREE)
    indexed += [frame.quantize(palette=palette, dither=Image.NONE) for frame in own]
indexed[0].save(options.output, save_all=True, append_images=indexed[1:], duration=durations, loop=0, optimize=False, disposal=1)
print(f"{options.output}: {len(indexed)} pictures, {pathlib.Path(options.output).stat().st_size / 1e6:.1f} MB")
