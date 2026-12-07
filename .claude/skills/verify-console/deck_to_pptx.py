"""
A slide deck of the repo (plain HTML, a 1600x900 stage) as a .pptx: one full picture a slide, the slide's words in the
speaker notes. Uploaded to Google Drive the file becomes Google Slides with the look kept; the text is not editable
there, and a video slide shows its poster only.

    python .claude/skills/verify-console/deck_to_pptx.py slides_control.html out.pptx

Needs Chrome and the python packages python-pptx and Pillow. No model call.
"""
import html
import re
import subprocess
import sys
import tempfile
from pathlib import Path

from PIL import Image
from pptx import Presentation
from pptx.util import Emu

CHROME = r"C:\Program Files\Google\Chrome\Application\chrome.exe"
SCALE = 1.5                                                             # 2400x1350 pictures


def words(part):
    part = re.sub(r'<div class="side">.*', "", part, flags=re.S)        # the layout repeated at the side
    part = re.sub(r"<svg.*?</svg>", " ", part, flags=re.S)
    part = re.sub(r"</(h1|h2|p|li|div|tr|pre|dd|span|b)>", "\n", part)
    part = html.unescape(re.sub(r"<[^>]+>", " ", part))
    return "\n".join(line for line in (re.sub(r"[ \t]+", " ", x).strip() for x in part.splitlines()) if line)


def main(deck, out):
    text = deck.read_text(encoding="utf-8")
    sections = re.findall(r'<section[^>]*class="slide[^"]*"[^>]*>(.*?)</section>', text, re.S)
    bare = deck.with_name("_" + deck.stem + "_bare.html")               # beside the deck: its pictures are relative
    bare.write_text(text.replace("</style>", "  #hint, #progress { display: none !important; }\n</style>", 1), encoding="utf-8")
    prs = Presentation()
    prs.slide_width, prs.slide_height = Emu(12192000), Emu(6858000)     # 16:9
    try:
        with tempfile.TemporaryDirectory() as folder:
            for n, part in enumerate(sections, 1):
                png, jpg = Path(folder) / f"s{n}.png", Path(folder) / f"s{n}.jpg"
                subprocess.run([CHROME, "--headless=new", "--hide-scrollbars", "--window-size=1600,900",
                                f"--force-device-scale-factor={SCALE}", "--virtual-time-budget=3000",
                                f"--screenshot={png}", f"{bare.resolve().as_uri()}#{n}"], check=True, capture_output=True)
                Image.open(png).convert("RGB").save(jpg, quality=86, optimize=True)
                slide = prs.slides.add_slide(prs.slide_layouts[6])
                slide.shapes.add_picture(str(jpg), 0, 0, width=prs.slide_width, height=prs.slide_height)
                slide.notes_slide.notes_text_frame.text = words(part)
    finally:
        bare.unlink()
    prs.save(out)
    print(len(sections), "slides,", out.stat().st_size // 1024, "KB")


if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
