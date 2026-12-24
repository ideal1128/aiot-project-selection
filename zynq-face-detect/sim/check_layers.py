"""Compare xsim layer dumps with the numpy golden reference.

Run from the sim directory after xsim has produced out.hex / rtl_l*.hex:
    python check_layers.py
Exit code 0 means all valid bytes match; 1 means a mismatch.
"""
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
REF = HERE.parent / "ref" / "lab7_reference"
sys.path.insert(0, str(REF / "nn"))
import golden_ref as G  # noqa: E402

MEM = REF / "mem"
CFG = [(8, 48, 48), (16, 24, 24), (32, 12, 12), (32, 6, 6), (5, 6, 6)]


def load_words(path):
    return [int(s, 16) for s in path.read_text().split()]


def pack_layer(x, L):
    oc_n, oh, ow = CFG[L]
    grp = (oc_n + 7) // 8
    words = []
    for y in range(oh):
        for x0 in range(ow):
            for g in range(grp):
                w = 0
                for c in range(8):
                    oc = g * 8 + c
                    if oc < oc_n:
                        w |= (int(x[oc, y, x0]) & 0xFF) << (8 * c)
                words.append(w)
    return words


def main():
    img = np.loadtxt(MEM / "img.hex", dtype=str)
    img = np.array([int(s, 16) for s in img], dtype=np.int64)
    img = np.where(img >= 128, img - 256, img).reshape(1, 96, 96)
    banks = [G.load_mem(MEM / f"w{l}.mem") for l in range(8)]
    bias = [G.load_bias(MEM / f"b{l}.mem") for l in range(8)]
    shifts = G.load_shift_from_h(str(MEM))
    x = img
    ok = True
    for L in range(5):
        x = G.conv_layer(x, L, banks, bias, shifts[L])
        if L == 4:
            break
        got = load_words(HERE / f"rtl_l{L}.hex")[: len(pack_layer(x, L))]
        exp = pack_layer(x, L)
        bad = sum(1 for a, b in zip(got, exp) if a != b)
        print(f"L{L}: words={len(exp)} bad={bad}")
        ok &= bad == 0

    # 顶层 36 word：只有低 5 字节有效，高 3 字节是上一个 layer 的残留
    got = load_words(HERE / "out.hex")
    exp = []
    for gy in range(6):
        for gx in range(6):
            w = 0
            for c in range(5):
                w |= (int(x[c, gy, gx]) & 0xFF) << (8 * c)
            exp.append(w)
    mask = (1 << 40) - 1
    bad = [i for i in range(36) if (got[i] & mask) != (exp[i] & mask)]
    print(f"OUT: words=36 bad={len(bad)} (only low 5 bytes compared)")
    ok &= not bad
    print("PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
