"""Embed the recording in a copy of the replay template."""
import json, sys
from pathlib import Path

root = Path(__file__).resolve().parent
template = (root / "template.html").read_text(encoding="utf-8")
src, dst = (sys.argv[1:3] + ["data.json", "index.html"][len(sys.argv[1:3]):])[:2]
data = json.loads((root / src).read_text(encoding="utf-8"))
token = "/*DATA*/null"
if template.count(token) != 1:
    raise ValueError("Expected one data placeholder in template.html")

# Prevent strings in the recording from closing the script element.
payload = json.dumps(data, separators=(",", ":"), allow_nan=False).replace("<", r"\u003c")
(root / dst).write_text(template.replace(token, payload), encoding="utf-8")
