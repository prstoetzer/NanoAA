#!/usr/bin/env python3
"""Convert simulator PPM screenshots to PNG (optionally 2x scaled)."""
import sys, glob, os
from PIL import Image
d = sys.argv[1] if len(sys.argv) > 1 else "out"
scale = int(sys.argv[2]) if len(sys.argv) > 2 else 1
for p in sorted(glob.glob(os.path.join(d, "*.ppm"))):
    im = Image.open(p)
    if scale > 1:
        im = im.resize((im.width * scale, im.height * scale), Image.NEAREST)
    im.save(p[:-4] + ".png")
    os.remove(p)
