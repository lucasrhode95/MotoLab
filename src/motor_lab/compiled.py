"""Formulas compiled to machine code, which run on one number at a time.

A compiled function keeps the formulas it calls inside itself, and Numba only
notices changes in the file that holds the function. So every version of these
files gets a cache of its own.
"""

from hashlib import sha256
from pathlib import Path
from shutil import rmtree

import numpy as np
from numba import config, njit

from .units import Numeric


def _fresh_cache() -> None:
    package = Path(__file__).parent
    digest = sha256()
    for file in sorted(package.rglob("*.py")):
        source = file.read_bytes()
        if b"compiled" in source:
            digest.update(source)
    caches = package / "__pycache__"
    current = caches / f"compiled-{digest.hexdigest()[:12]}"
    for old in caches.glob("compiled-*"):
        if old != current:
            rmtree(old, ignore_errors=True)
    config.CACHE_DIR = str(current)


_fresh_cache()
# Dividing by zero gives infinity, as in NumPy.
compiled = njit(cache=True, error_model="numpy")
# For functions that make no arrays. Counting who still uses each array that they
# are handed takes ten times as long as the arithmetic, so that is switched off.
formula = njit(cache=True, error_model="numpy", _nrt=False, forceinline=True)


@formula
def interpolate(x: float, xs: np.ndarray, ys: np.ndarray) -> float:
    """Read a table at ``x``, holding its end values outside it."""
    if x <= xs[0]:
        return ys[0]
    for i in range(1, len(xs)):
        if x < xs[i]:
            slope = (ys[i] - ys[i - 1]) / (xs[i] - xs[i - 1])
            return slope * (x - xs[i - 1]) + ys[i - 1]
    return ys[-1]


def flat(*values: Numeric) -> tuple[tuple[int, ...], list[np.ndarray]]:
    """The values as equally long rows, and the shape they broadcast to."""
    arrays = [np.asarray(value, dtype=float) for value in values]
    shape = np.broadcast_shapes(*(array.shape for array in arrays))
    return shape, [
        np.ascontiguousarray(
            array if array.shape == shape else np.broadcast_to(array, shape)
        ).reshape(-1)
        for array in arrays
    ]
