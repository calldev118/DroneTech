"""Drive a headless Chromium through the DevTools protocol (Labs 28.6 and 28.7).

The labs use the page the way a person does: open it, click its buttons, read
what it shows, take a screenshot. Chromium is Chrome for Testing's headless
shell, copied into tools/chromium (not kept in git); set CHROME to use another.
"""
import base64
import json
import os
import subprocess
import time
import urllib.request
from pathlib import Path

from websockets.sync.client import connect

ROOT = Path(__file__).resolve().parents[3]
CHROME = os.environ.get("CHROME", str(ROOT / "tools" / "chromium" /
                                      "chrome-headless-shell-linux64" / "chrome-headless-shell"))


class Browser:
    def __init__(self, profile, port=9333, width=1500, height=880, scale=2):
        self.proc = subprocess.Popen(
            ["nice", "-n", "15", CHROME, "--no-sandbox", "--disable-gpu",
             f"--remote-debugging-port={port}", "--remote-debugging-address=127.0.0.1",
             f"--user-data-dir={profile}", f"--window-size={width},{height}",
             "about:blank"],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        for _ in range(50):
            try:
                pages = json.load(urllib.request.urlopen(f"http://127.0.0.1:{port}/json/list"))
                page = [p for p in pages if p["type"] == "page"][0]
                break
            except (OSError, IndexError):
                time.sleep(0.2)
        self.ws = connect(page["webSocketDebuggerUrl"], max_size=2 ** 26)
        self.n = 0
        self.call("Emulation.setDeviceMetricsOverride", width=width, height=height,
                  deviceScaleFactor=scale, mobile=False)

    def call(self, method, **params):
        self.n += 1
        self.ws.send(json.dumps(dict(id=self.n, method=method, params=params)))
        while True:
            msg = json.loads(self.ws.recv())
            if msg.get("id") == self.n:
                if "error" in msg:
                    raise RuntimeError(msg["error"])
                return msg.get("result", {})

    def open(self, url):
        self.call("Page.navigate", url=url)
        time.sleep(1.5)

    def js(self, expr):
        r = self.call("Runtime.evaluate", expression=expr, returnByValue=True)
        return r.get("result", {}).get("value")

    def click(self, text):
        """Click the button with this label, saying yes to its confirmation."""
        return self.js("window.confirm = () => true; (() => { const b = [...document."
                       f"querySelectorAll('button')].find(b => b.textContent === '{text}');"
                       " if (b) { b.click(); return true; } return false; })()")

    def screenshot(self, path):
        data = self.call("Page.captureScreenshot", format="png")["data"]
        Path(path).write_bytes(base64.b64decode(data))

    def close(self):
        try:
            self.ws.close()
        finally:
            try:
                os.killpg(self.proc.pid, 15)
                self.proc.wait(timeout=10)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                os.killpg(self.proc.pid, 9)
