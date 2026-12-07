"""Screenshots of the console's map at an anchor, in a headless Chrome: to choose a place, or to look at a new one.

    cd src && python console_demo.py 8519 8520            # a console of its own
    python .claude/skills/verify-console/map_shots.py out_folder [--port 8519] [--map photo] [--anchor lat,lon] ...

Each --anchor makes the page draw around that point instead of the config's (the page only: the server is not told),
so several places are looked at without a restart. Per anchor and view (overview, top, chase) one JPEG is written.
No model call. The map needs the Cesium ion token of this machine.
"""
import asyncio
import base64
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import websockets

import record_demo as R

VIEWS = ("overview", "top", "chase")


async def shots(folder, port, style, anchors):
    profile = Path(tempfile.mkdtemp(prefix="map_shots_"))
    chrome = subprocess.Popen([R.CHROME, "--headless=new", f"--remote-debugging-port={R.DEBUG_PORT}", f"--window-size={R.W},{R.H}",
                               f"--user-data-dir={profile}", "--hide-scrollbars", "--enable-gpu", "--ignore-gpu-blocklist",
                               "about:blank"])
    try:
        time.sleep(3)
        tab = next(t for t in R.get(f"http://127.0.0.1:{R.DEBUG_PORT}/json", timeout=3) if t["type"] == "page")
        async with websockets.connect(tab["webSocketDebuggerUrl"], max_size=None) as ws:
            page = R.Page(ws, profile)
            listener = asyncio.ensure_future(page.listen())
            await page.send("Page.enable")
            await page.send("Emulation.setDeviceMetricsOverride", width=R.W, height=R.H, deviceScaleFactor=1, mobile=False)
            await page.send("Page.navigate", url=f"http://localhost:{port}/console")
            await asyncio.sleep(10)
            await page.js("document.getElementById('mission').classList.add('closed')")      # the map as wide as it gets
            for n, anchor in enumerate(anchors or [None]):
                if anchor:
                    lat, lon = anchor
                    await page.js(f"SETUP.anchor.lat = {lat}; SETUP.anchor.lon = {lon}; "
                                  "M_LON = M_LAT * Math.cos(SETUP.anchor.lat * Math.PI / 180);")
                await page.js(f"document.getElementById('mapSel').value = '{style}'; document.getElementById('mapSel').onchange()")
                await asyncio.sleep(14)                  # the tiles, and the ground's height sampled from them
                for view in VIEWS:
                    await page.js(f"document.getElementById('view').value = '{view}'; document.getElementById('view').onchange()")
                    await asyncio.sleep(9)
                    shot = await page.send("Page.captureScreenshot", format="jpeg", quality=82)
                    out = Path(folder) / f"place{n}_{view}.jpg"
                    out.write_bytes(base64.b64decode(shot["data"]))
                    print("written:", out, "ground", await page.js("ground"))
            listener.cancel()
    finally:
        chrome.terminate()


if __name__ == "__main__":
    args, port, style, anchors = sys.argv[1:], 8519, "photo", []
    folder = args.pop(0) if args else sys.exit(__doc__)
    while args:
        key, value = args.pop(0), args.pop(0)
        if key == "--port":
            port = int(value)
        elif key == "--map":
            style = value
        elif key == "--anchor":
            anchors.append(tuple(float(x) for x in value.split(",")))
    Path(folder).mkdir(parents=True, exist_ok=True)
    asyncio.run(shots(folder, port, style, anchors))
