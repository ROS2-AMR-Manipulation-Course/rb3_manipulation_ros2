#!/usr/bin/env python3
"""Generates the procedural textures in ../textures (concrete floor, cardboard). Needs numpy + Pillow."""
import os
import numpy as np
from PIL import Image

out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "textures")
os.makedirs(out, exist_ok=True)
rng = np.random.default_rng(7)

# Concrete slab 6 m x 6 m (2048 px), 1 m panels with expansion joints.
n = 2048
base = rng.normal(0, 1, (n, n))
for k in (2, 8, 16):  # multi-scale blur by block upsampling
    small = rng.normal(0, 1, (n // k, n // k))
    base += np.kron(small, np.ones((k, k)))[:n, :n] * (1.5 if k > 2 else 0.4)
base = (base - base.min()) / (base.max() - base.min())
g = 165 + (base - 0.5) * 40
img = np.stack([g, g, g * 1.02], -1)
step = n // 6
for i in range(0, n + 1, step):
    lo, hi = max(i - 2, 0), min(i + 2, n)
    img[lo:hi, :, :] *= 0.6
    img[:, lo:hi, :] *= 0.6
Image.fromarray(np.clip(img, 0, 255).astype(np.uint8)).save(os.path.join(out, "concrete_floor.png"))

# Cardboard 512 px: brown with fine corrugation lines.
m = 512
noise = rng.normal(0, 1, (m, m)) * 6
stripe = np.sin(np.arange(m) * 2 * np.pi / 6)[None, :] * 5
r, gch, b = 178, 138, 92
c = np.stack([r + noise + stripe, gch + noise + stripe, b + noise + stripe], -1)
Image.fromarray(np.clip(c, 0, 255).astype(np.uint8)).save(os.path.join(out, "cardboard.png"))
print("textures written to", os.path.normpath(out))
