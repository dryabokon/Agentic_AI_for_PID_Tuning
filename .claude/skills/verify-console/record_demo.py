"""Record the console's page as a video for the slides, in a browser nobody sees.

    cd src && python console_demo.py 8519 8520            # a console of its own: the operator's (8509) is not touched
    python .claude/skills/verify-console/record_demo.py images/console_demo.mp4 "a line" "another line"

A headless Chrome opens the page, each argument is typed into the agent's line and sent, and the page's picture is
kept until what the line started has ended. The frames are Chrome's own screencast (DevTools protocol), put together
by ffmpeg with the time each one was shown; the screen of this machine is not recorded. Options, before the lines:

    --port 8519        the console to record
    --engine native    start a new session on this engine first (a native session shows the simulator's camera)
    --hold 4           seconds kept after each line has ended
    --speed 1.5        the video plays this much faster than the flight

Needs Chrome, ffmpeg, and the python package websockets. It calls the paid model once or twice a line.
"""
import asyncio
import base64
import json
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

import websockets

CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"
DEBUG_PORT = 9333
W, H = 1600, 900


def get(url, body=None, timeout=200):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(url, data=data, headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as f:
        return json.load(f)


class Page:
    """One tab over the DevTools protocol: commands, and the screencast's frames as they come."""

    def __init__(self, ws, folder):
        self.ws, self.folder, self.n, self.waiting, self.frames, self.on = ws, folder, 0, {}, [], False

    async def listen(self):
        async for raw in self.ws:
            msg = json.loads(raw)
            if msg.get("id") in self.waiting:
                self.waiting.pop(msg["id"]).set_result(msg.get("result", {}))
            elif msg.get("method") == "Page.screencastFrame":
                params = msg["params"]
                if self.on:
                    path = self.folder / f"f{len(self.frames):06d}.jpg"
                    path.write_bytes(base64.b64decode(params["data"]))
                    self.frames.append((time.time(), path))
                asyncio.ensure_future(self.send("Page.screencastFrameAck", sessionId=params["sessionId"], wait=False))

    async def send(self, method, wait=True, **params):
        self.n += 1
        ident = self.n
        if wait:
            self.waiting[ident] = asyncio.get_running_loop().create_future()
        await self.ws.send(json.dumps({"id": ident, "method": method, "params": params}))
        return await self.waiting[ident] if wait else None

    async def js(self, code):
        got = await self.send("Runtime.evaluate", expression=code, awaitPromise=True, returnByValue=True)
        return got.get("result", {}).get("value")


async def record(out, lines, port, engine, hold, speed):
    base = f"http://127.0.0.1:{port}"
    if engine:
        print("session:", get(base + "/api/console/new_session", {"engine": engine}))
    folder = Path(tempfile.mkdtemp(prefix="console_rec_"))
    chrome = subprocess.Popen([CHROME, "--headless=new", f"--remote-debugging-port={DEBUG_PORT}", f"--window-size={W},{H}",
                               f"--user-data-dir={folder / 'profile'}", "--hide-scrollbars", "--mute-audio",
                               "--enable-gpu", "--ignore-gpu-blocklist", "about:blank"])
    try:
        for _ in range(40):
            try:
                tab = next(t for t in get(f"http://127.0.0.1:{DEBUG_PORT}/json", timeout=2) if t["type"] == "page")
                break
            except OSError:
                time.sleep(0.5)
        async with websockets.connect(tab["webSocketDebuggerUrl"], max_size=None) as ws:
            page = Page(ws, folder)
            listener = asyncio.ensure_future(page.listen())
            await page.send("Page.enable")
            await page.send("Emulation.setDeviceMetricsOverride", width=W, height=H, deviceScaleFactor=1, mobile=False)
            await page.send("Page.navigate", url=f"http://localhost:{port}/console")
            await asyncio.sleep(12)                      # the map's tiles
            await page.js("if (SETUP && SETUP.feed) { document.getElementById('feedBtn').click(); "      # larger than on the page: it is read in a video
                          "Object.assign(document.getElementById('feed').style, {width: '64%', maxWidth: 'none'}); }")      # the simulator's own frame, where the run serves it
            await page.js("document.getElementById('view').value = 'top'; document.getElementById('view').onchange()")
            await asyncio.sleep(4)
            await page.send("Page.startScreencast", format="jpeg", quality=85, maxWidth=W, maxHeight=H, everyNthFrame=1)
            page.on = True
            await asyncio.sleep(2)
            for line in lines:
                for k in range(1, len(line) + 1):        # typed, so the line is read as it appears
                    await page.js(f"document.getElementById('say').value = {json.dumps(line[:k])}")
                    await asyncio.sleep(0.03)
                await asyncio.sleep(0.6)
                await page.js("document.getElementById('sayGo').click()")
                until, busy = time.time() + 240, False
                while time.time() < until:               # until the agent has answered and what it started has ended
                    await asyncio.sleep(1)
                    state = get(base + "/api/console?since=0")
                    idle = state["agent"]["status"] == "idle" and not state["state"]["flying"] and not state["state"]["waiting"]
                    busy = busy or not idle
                    if busy and idle:
                        break
                print("line done:", line)
                await asyncio.sleep(hold)
            page.on = False
            await page.send("Page.stopScreencast")
            listener.cancel()
    finally:
        chrome.terminate()
    frames = page.frames
    print(len(frames), "frames,", round(frames[-1][0] - frames[0][0], 1), "s")
    listing = folder / "frames.txt"                      # each frame with the time it stayed on the page
    with open(listing, "w", encoding="utf-8") as f:
        for (t, path), (later, _) in zip(frames, frames[1:] + [(frames[-1][0] + 1.0, None)]):
            f.write(f"file '{path.as_posix()}'\nduration {max(later - t, 0.01) / speed:.3f}\n")
        f.write(f"file '{frames[-1][1].as_posix()}'\n")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", str(listing),
                    "-vf", "fps=20,scale=1600:-2", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "27",
                    "-movflags", "+faststart", str(out)], check=True)
    print("written:", out, round(Path(out).stat().st_size / 1e6, 1), "MB; frames kept in", folder)


if __name__ == "__main__":
    args, options = sys.argv[1:], {"--port": "8519", "--engine": "", "--hold": "4", "--speed": "1"}
    while args and args[0] in options:
        options[args[0]] = args[1]
        args = args[2:]
    if len(args) < 2:
        sys.exit(__doc__)
    asyncio.run(record(args[0], args[1:], int(options["--port"]), options["--engine"], float(options["--hold"]),
                       float(options["--speed"])))
