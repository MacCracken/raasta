"""The `model` lines of scripts/probes/p1_lang.cyr, computed here: what a heap ordered by (cost, index) pops, and the array
its four threads fill.

    python3 -I -B scripts/probes/p1_model.py
"""
import heapq
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "oracle"))

import mpfr_ref as M  # noqa: E402

MASK = (1 << 64) - 1
FNV = 0xCBF29CE484222325


def mix(h, v):
    for k in range(0, 64, 8):
        h = ((h ^ (v >> k & 0xFF)) * 0x100000001B3) & MASK
    return h


def heap_order():
    heap, seed, digest = [], 20261222, FNV
    for i in range(2000):
        seed = (seed * 6364136223846793005 + 1442695040888963407) & MASK
        heapq.heappush(heap, (float(seed >> 40 & 63) * 0.7, i))
        if i % 5 > 1:
            cost, idx = heapq.heappop(heap)
            digest = mix(mix(digest, M.bits(cost)), idx)
    for cost, idx in sorted(heap):
        digest = mix(mix(digest, M.bits(cost)), idx)
    return digest


def threads():
    digest = FNV
    for i in range(4096):
        acc = 0.0
        for k in range(32):
            acc = acc + math.sqrt(float(i + k)) * 0.1
        digest = mix(digest, M.bits32(M.f32(acc)))
    return digest


print(f"model heap order {heap_order():x}")
print(f"model threads {threads():x}")
