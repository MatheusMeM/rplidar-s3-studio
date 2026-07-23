"""Screenshot confiável de página via CDP: espera N s reais antes de capturar.

Uso: python cdp_shot.py <url> <out.png> [espera_s] [largura] [altura]
"""
import asyncio
import base64
import json
import subprocess
import sys
import tempfile
import urllib.request

import websockets

EDGE = r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe"
PORT = 9333

url, out = sys.argv[1], sys.argv[2]
wait_s = float(sys.argv[3]) if len(sys.argv) > 3 else 6.0
width = int(sys.argv[4]) if len(sys.argv) > 4 else 540
height = int(sys.argv[5]) if len(sys.argv) > 5 else 960


async def main():
    profile = tempfile.mkdtemp(prefix="cdp_edge_")
    proc = subprocess.Popen([
        EDGE, "--headless=new", "--disable-gpu", "--enable-unsafe-swiftshader",
        f"--remote-debugging-port={PORT}", f"--user-data-dir={profile}",
        f"--window-size={width},{height}", "--hide-scrollbars", "about:blank",
    ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    try:
        for _ in range(50):
            try:
                tabs = json.load(urllib.request.urlopen(
                    f"http://localhost:{PORT}/json/list", timeout=1))
                page = next(t for t in tabs if t["type"] == "page")
                break
            except Exception:
                await asyncio.sleep(0.2)
        else:
            raise SystemExit("CDP não respondeu")

        async with websockets.connect(page["webSocketDebuggerUrl"],
                                      max_size=64_000_000) as ws:
            mid = 0

            async def cmd(method, **params):
                nonlocal mid
                mid += 1
                await ws.send(json.dumps({"id": mid, "method": method,
                                          "params": params}))
                while True:
                    r = json.loads(await ws.recv())
                    if r.get("id") == mid:
                        if "error" in r:
                            raise RuntimeError(r["error"])
                        return r.get("result", {})

            await cmd("Page.enable")
            await cmd("Emulation.setDeviceMetricsOverride", width=width,
                      height=height, deviceScaleFactor=1, mobile=False)
            await cmd("Page.navigate", url=url)
            await asyncio.sleep(wait_s)
            shot = await cmd("Page.captureScreenshot", format="png")
            with open(out, "wb") as f:
                f.write(base64.b64decode(shot["data"]))
            print(f"OK {out}")
    finally:
        proc.terminate()


asyncio.run(main())
