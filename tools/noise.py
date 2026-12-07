"""Vectorized, seeded 2-D gradient (Perlin) noise + fBm / ridged / domain-warp helpers (numpy only).

All functions take world coordinates in metres (arrays of any shape) and return arrays of the same shape.
Noise is a pure function of (x, y, seed) so terrain, skirt and masks can be evaluated consistently anywhere.
"""
import zlib

import numpy as np


def stable_hash(*parts):
    """Process-independent hash (Python's hash() of str is salted per process)."""
    return zlib.crc32(repr(parts).encode()) & 0xFFFFFFFF


class Perlin2D:
    def __init__(self, seed):
        rng = np.random.default_rng(seed)
        p = rng.permutation(256)
        self.perm = np.concatenate([p, p]).astype(np.int64)
        ang = rng.uniform(0, 2 * np.pi, 256)
        self.grad = np.stack([np.cos(ang), np.sin(ang)], 1)
        self.off = rng.uniform(-1e4, 1e4, 2)

    @staticmethod
    def _fade(t):
        return t * t * t * (t * (t * 6 - 15) + 10)

    def __call__(self, x, y):
        x = np.asarray(x, float) + self.off[0]
        y = np.asarray(y, float) + self.off[1]
        xi = np.floor(x).astype(np.int64)
        yi = np.floor(y).astype(np.int64)
        xf = x - xi
        yf = y - yi
        xi &= 255
        yi &= 255
        P, G = self.perm, self.grad

        def g(ix, iy, dx, dy):
            h = P[P[ix] + iy]
            return G[h, 0] * dx + G[h, 1] * dy

        n00 = g(xi, yi, xf, yf)
        n10 = g(xi + 1, yi, xf - 1, yf)
        n01 = g(xi, yi + 1, xf, yf - 1)
        n11 = g(xi + 1, yi + 1, xf - 1, yf - 1)
        u = self._fade(xf)
        v = self._fade(yf)
        return (n00 * (1 - u) + n10 * u) * (1 - v) + (n01 * (1 - u) + n11 * u) * v  # ~[-0.7, 0.7]


class NoiseField:
    """Collection of independent noise generators derived from one seed."""

    def __init__(self, seed):
        self.seed = seed
        self._gens = {}

    def gen(self, key):
        if key not in self._gens:
            self._gens[key] = Perlin2D(stable_hash(self.seed, key))
        return self._gens[key]

    def fbm(self, key, x, y, scale, octaves=5, lacunarity=2.0, gain=0.5):
        """Fractal Brownian motion, `scale` = wavelength (m) of the first octave. Output ~[-1, 1]."""
        n = self.gen(key)
        amp, freq, tot, norm = 1.0, 1.0 / scale, 0.0, 0.0
        for o in range(octaves):
            # rotate each octave to avoid axis-aligned artefacts
            a = 0.5 + o * 1.7
            ca, sa = np.cos(a), np.sin(a)
            xr = (x * ca - y * sa) * freq
            yr = (x * sa + y * ca) * freq
            tot = tot + amp * n(xr + o * 17.3, yr - o * 9.1)
            norm += amp
            amp *= gain
            freq *= lacunarity
        return np.clip(tot / norm * 1.6, -1, 1)

    def ridged(self, key, x, y, scale, octaves=5, lacunarity=2.0, gain=0.5, sharp=2.0):
        """Ridged multifractal (sharp crests), output ~[0, 1]."""
        n = self.gen(key)
        amp, freq, tot, norm, w = 1.0, 1.0 / scale, 0.0, 0.0, 1.0
        for o in range(octaves):
            a = 0.3 + o * 1.3
            ca, sa = np.cos(a), np.sin(a)
            v = n((x * ca - y * sa) * freq + o * 31.7, (x * sa + y * ca) * freq - o * 11.3)
            v = (1.0 - np.abs(v) * 1.45) ** sharp
            v = v * w
            w = np.clip(v * 1.5, 0, 1)
            tot = tot + amp * v
            norm += amp
            amp *= gain
            freq *= lacunarity
        return np.clip(tot / norm, 0, 1)

    def warp(self, key, x, y, scale, strength):
        """Domain warp: returns displaced (x, y) for organic, non-grid-aligned features."""
        dx = self.fbm(key + "_wx", x, y, scale, octaves=3)
        dy = self.fbm(key + "_wy", x, y, scale, octaves=3)
        return x + strength * dx, y + strength * dy

    def cellular(self, key, x, y, cell, jitter=0.9):
        """Worley F1 distance (m) to jittered feature points; used for mound / boulder-field layouts."""
        rng = np.random.default_rng(stable_hash(self.seed, key, "cell"))
        xs = np.asarray(x, float)
        ys = np.asarray(y, float)
        gx = np.floor(xs / cell).astype(np.int64)
        gy = np.floor(ys / cell).astype(np.int64)
        # deterministic hash-based offsets per cell
        tbl = rng.uniform(0.5 - jitter / 2, 0.5 + jitter / 2, (1024, 2))
        best = np.full(xs.shape, np.inf)
        for ox in (-1, 0, 1):
            for oy in (-1, 0, 1):
                cx, cy = gx + ox, gy + oy
                h = ((cx * 73856093) ^ (cy * 19349663)) & 1023
                px = (cx + tbl[h, 0]) * cell
                py = (cy + tbl[h, 1]) * cell
                best = np.minimum(best, np.hypot(xs - px, ys - py))
        return best


def smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0, 1)
    return t * t * (3 - 2 * t)
