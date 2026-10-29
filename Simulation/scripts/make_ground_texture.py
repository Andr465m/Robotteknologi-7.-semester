#!/usr/bin/env python3
"""Generate the ground texture for the stereo_field world.

The default PX4 world has a uniform grey ground, on which no image features
can be found. This script draws a random, feature-rich "landscape" texture
(multi-scale noise + random shapes) that the stereo matcher can lock onto.

One texture tile covers 100 m x 100 m of ground (see ground.obj), so with
2048 px one texel is ~5 cm.

Usage: make_ground_texture.py <output.png>
"""
import sys

import cv2
import numpy as np

SIZE = 2048
SEED = 761  # fixed seed -> every group member gets the same world


def periodic_blur(img, sigma):
    """Gaussian blur done with the FFT, so the result wraps around (seamless tile)."""
    f = np.fft.fftfreq(img.shape[0])
    gain = np.exp(-2 * (np.pi * sigma) ** 2 * (f[:, None] ** 2 + f[None, :] ** 2))
    return np.real(np.fft.ifft2(np.fft.fft2(img) * gain))


def main(out_path):
    rng = np.random.default_rng(SEED)

    # 1) Smooth noise at several scales
    img = np.zeros((SIZE, SIZE), np.float32)
    for sigma, weight in [(3, 0.35), (12, 0.35), (48, 0.3)]:
        layer = periodic_blur(rng.standard_normal((SIZE, SIZE)), sigma)
        img += (weight * layer / layer.std()).astype(np.float32)
    img = cv2.normalize(img, None, 60, 190, cv2.NORM_MINMAX)

    # 2) Random polygons and circles give sharp corners for the ORB/FAST detector
    for _ in range(1500):
        centre = rng.integers(0, SIZE, 2)
        radius = rng.integers(6, 50)
        shade = int(rng.integers(20, 236))
        if rng.random() < 0.6:
            n = rng.integers(3, 7)
            angles = np.sort(rng.uniform(0, 2 * np.pi, n))
            radii = radius * rng.uniform(0.5, 1.0, n)
            pts = np.stack([centre[0] + radii * np.cos(angles),
                            centre[1] + radii * np.sin(angles)], axis=1)
            cv2.fillPoly(img, [pts.astype(np.int32)], shade)
        else:
            cv2.circle(img, tuple(int(c) for c in centre), int(radius), shade, -1)

    # 3) Tint grey -> earthy green/brown colours (BGR)
    g = img.astype(np.float32)
    bgr = np.stack([0.55 * g + 10, 0.95 * g + 15, 0.80 * g + 25], axis=2)
    cv2.imwrite(out_path, np.clip(bgr, 0, 255).astype(np.uint8))
    print(f"wrote {out_path}")


if __name__ == '__main__':
    main(sys.argv[1])
