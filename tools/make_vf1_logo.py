#!/usr/bin/env python3
"""Texture of the red logo badge on the front of the Haas VF-1 (protos/meshes/haas_vf1/vf1_logo.png).

    uv run --no-project --with pillow python -I tools/make_vf1_logo.py protos/meshes/haas_vf1/vf1_logo.png

Red rounded rectangle with a white "HAAS" wordmark in a generic bold sans font (a stylised badge, not the official
artwork). Deterministic for a given Pillow version.
"""
import sys

from PIL import Image, ImageDraw, ImageFont

W, H = 1024, 256
RED = (205, 18, 30)
img = Image.new("RGBA", (W, H), (0, 0, 0, 0))
d = ImageDraw.Draw(img)
d.rounded_rectangle((0, 0, W - 1, H - 1), radius=44, fill=RED)
font = ImageFont.load_default(size=190)
d.text((W / 2, H / 2 + 4), "HAAS", fill=(255, 255, 255), font=font, anchor="mm", stroke_width=3, stroke_fill=(255, 255, 255))
img.save(sys.argv[1], optimize=True)
