#!/usr/bin/env python3
"""Packs the web page into one HTML file that opens with a double click.

    python3 tools/bundle_web.py [OUTPUT.html]

Browsers do not let a page opened from disk load other files, so everything it
needs, the compiled engine and the recording included, goes into the page itself.
"""
import base64
import json
import re
import sys
from pathlib import Path

WEB = Path(__file__).resolve().parent.parent / "web"


def script(*names):
    """Joins modules, in order of dependence, into one plain script."""
    parts = []
    for name in names:
        source = (WEB / name).read_text(encoding="utf-8")
        source = re.sub(r"^import .*?;\n", "", source, flags=re.M)
        parts.append(re.sub(r"^export (?=const|class|function)", "", source, flags=re.M))
    return "(() => {\n" + "\n".join(parts) + "\n})();"


def main():
    output = Path(sys.argv[1] if len(sys.argv) > 1 else "lidar-slam-demo.html")
    embedded = {name: base64.b64encode((WEB / name).read_bytes()).decode()
                for name in ("slam.wasm", "data/museum-walk.scans")}
    embedded["worker"] = script("engine.js", "worker.js").replace("onmessage =",
                                                                  "self.onmessage =")
    page = (WEB / "index.html").read_text(encoding="utf-8")
    style = (WEB / "style.css").read_text(encoding="utf-8")
    code = (f"globalThis.EMBEDDED = {json.dumps(embedded)};\n"
            + script("chart.js", "view.js", "app.js"))
    page = page.replace('<link rel="stylesheet" href="style.css">', f"<style>\n{style}</style>")
    page = page.replace('<script type="module" src="app.js"></script>',
                        "<script>\n" + code.replace("</", "<\\/") + "\n</script>")
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(page, encoding="utf-8")
    print(f"{output}: {output.stat().st_size / 1e6:.1f} MB")


if __name__ == "__main__":
    main()
