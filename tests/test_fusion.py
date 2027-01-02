"""Runs the firmware's own FUSION.c and CALIB.c on this computer, with readings made up from the data sheets.

    python3 tests/test_fusion.py          needs gcc and numpy

It says whether the mathematics is right. It cannot say which sensor is better: that takes the real ones."""
import ctypes
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RATE, F3 = 200, ctypes.c_float * 3
FIELD = np.array([0.31, 0.0, -0.31])             # gauss: north, and into the ground


class Angles(ctypes.Structure):
    _fields_ = [(n, ctypes.c_float) for n in ("roll", "pitch", "yaw", "rate")] + [("mag", ctypes.c_ubyte), ("rest", ctypes.c_ubyte)]


def library():
    out = Path(tempfile.mkdtemp()) / "fusion.so"
    flash = out.with_name("flash.c")
    flash.write_text("void MFLASH_vRead(void*p,unsigned long n){} unsigned char MFLASH_u8Write(const void*p,unsigned long n){return 1;}")
    subprocess.run(["gcc", "-O2", "-Wall", "-shared", "-fPIC", "-o", out, ROOT / "APP/FUSION.c", ROOT / "APP/CALIB.c", flash, "-lm"], check=True)
    lib = ctypes.CDLL(str(out))
    lib.FUSION_vInit.argtypes = [ctypes.c_float]
    return lib


def matrix(r, p, y):
    (a, b), (c, d), (e, f) = ((math.cos(x), math.sin(x)) for x in np.radians((r, p, y)))
    return np.array([[c * e, b * d * e - a * f, a * d * e + b * f], [c * f, b * d * f + a * e, a * d * f - b * e], [-d, b * c, a * c]])


def away(a, b):
    return abs((a - b + 180) % 360 - 180)


def move(lib, pose, seconds, rng, bias=(0, 0, 0), noise=(0.05, 0.004, 0.004), extra=None, shake=0.0):
    """pose(t) -> roll, pitch, yaw. Gives the errors of each step, and whether the compass was used."""
    out, used, angles, last = [], [], Angles(), matrix(*pose(0))
    lib.FUSION_vInit(RATE)
    for n in range(1, int(seconds * RATE)):
        t = n / RATE
        R = matrix(*pose(t))
        step = last.T @ R
        w = np.array([step[2, 1] - step[1, 2], step[0, 2] - step[2, 0], step[1, 0] - step[0, 1]]) / 2 * RATE
        last = R
        gyro = w + np.radians(np.asarray(bias) + rng.normal(0, noise[0] * math.sqrt(RATE / 2) / 3, 3))
        accel = R.T @ np.array([shake * math.sin(9 * t), shake * math.cos(7 * t), 1.0]) + rng.normal(0, noise[1], 3)
        lib.FUSION_vMotion(F3(*gyro), F3(*accel))
        if n % 4 == 0:
            m = R.T @ (FIELD + (extra(t) if extra else 0)) + rng.normal(0, noise[2], 3)
            lib.FUSION_vMag(F3(*m))
        lib.FUSION_vGet(ctypes.byref(angles))
        r, p, y = pose(t)
        out.append((away(angles.roll, r), away(angles.pitch, p), away(angles.yaw, y)))
        used.append(angles.mag)
    return np.array(out), np.array(used)


def main():
    lib, rng, bad = library(), np.random.default_rng(1), 0

    def look(name, value, most, unit="deg"):
        nonlocal bad
        bad += value > most
        print(f"{'ok  ' if value <= most else 'FAIL'} {name}: {value:.2f} {unit}, at most {most}")

    e, _ = move(lib, lambda t: (4, -7, 130), 60, rng, bias=(1.5, -2, 3))
    look("lying still with a gyroscope that drifts 3 deg/s, yaw after 5 s", e[5 * RATE:, 2].max(), 1.0)
    look("   its roll and pitch", e[5 * RATE:, :2].max(), 0.5)
    hand = lambda t: (35 * math.sin(.7 * t) * min(t / 5, 1), 25 * math.sin(.9 * t) * min(t / 5, 1), 40 * t if t < 30 else 1200 - 60 * (t - 30))
    still = lambda t: hand(max(t - 4, 0))
    e, _ = move(lib, still, 60, rng, bias=(1.5, -2, 3))
    look("turned by hand, yaw (mean)", e[5 * RATE:, 2].mean(), 1.0)
    look("   at its worst", e[5 * RATE:, 2].max(), 2.5)
    e, _ = move(lib, still, 60, rng, bias=(1, 1, 1), shake=0.15)
    look("the same while shaken, yaw at its worst", e[5 * RATE:, 2].max(), 4.0)
    magnet = lambda t: np.array([0, 0.3, 0.1]) if 20 < t < 26 else 0
    e, used = move(lib, still, 60, rng, bias=(1, 1, 1), extra=magnet)
    look("a magnet near it for 6 s, yaw at its worst", e[5 * RATE:, 2].max(), 3.0)
    look("   and roll and pitch", e[5 * RATE:, :2].max(), 1.5)
    look("   part of that time the compass was trusted", used[21 * RATE:26 * RATE].mean(), 0.02, "")
    e, _ = move(lib, lambda t: (0, 0, (t * 1.0) % 360), 120, rng, bias=(0, 0, 0))
    look("turning slowly and evenly, 1 deg/s, is not taken for drift", e[20 * RATE:, 2].max(), 6.0)

    late = lambda t: still(4 + t) if t < 14 else still(18)
    for drift in (3, 12):
        e, _ = move(lib, late, 50, rng, bias=(drift, -drift / 2, drift))
        look(f"moving from the start, then still, with a drift of {drift} deg/s: yaw", e[35 * RATE:, 2].max(), 1.0)
        look("   and roll and pitch", e[35 * RATE:, :2].max(), 0.5)

    # Calibration: iron on the board, a compass module that is turned, an accelerometer that is a little off
    worst = worst_raw = 0.0
    import itertools
    turns = [np.array(m) for p in itertools.permutations(np.eye(3)) for m in itertools.product((1, -1), repeat=3)
             for m in [np.array(p) * np.array(m)[:, None]] if np.linalg.det(m) > 0]
    size = 4 * 3 + 12 * 4 + 24 * ctypes.sizeof(ctypes.c_ulong)
    for turned, iron in [(t, (.21, -.12, .3)) for t in turns] + [(turns[0], i) for i in ((.44, 0, 0), (.7, -.3, .5), (-1.5, .2, .1))]:
        cal = ctypes.create_string_buffer(size)
        lib.CALIB_vDefaults(cal)
        lib.CALIB_vBegin()
        iron, squeeze = np.array(iron), np.array([1.08, .95, 1.02])
        a_off, a_scale = np.array([.04, -.03, .06]), np.array([1.01, .99, 1.02])
        sense = lambda R: ((R.T @ np.array([0, 0, 1.])) * a_scale + a_off + rng.normal(0, .004, 3),
                           (turned.T @ (R.T @ FIELD)) * squeeze + iron + rng.normal(0, .004, 3))
        for n in range(5000):
            t = n / 50
            a, m = sense(matrix(170 * math.sin(.53 * t), 85 * math.sin(.37 * t), 60 * t))
            if lib.CALIB_u8Add(F3(*a), F3(*m)) >= 100:
                break
        said = lib.CALIB_xSolve(cal, 1)
        if said:
            print("FAIL calibration said", said, "with iron of", iron, "gauss")
            bad += 1
            continue
        for y in range(0, 360, 30):
            R = matrix(20, -15, y)
            a, m = sense(R)
            a, m = F3(*a), F3(*m)
            lib.CALIB_vAccel(cal, a)
            lib.CALIB_vMag(cal, m)
            level = R @ np.array(m)
            worst = max(worst, away(math.degrees(math.atan2(level[1], level[0])), 0))
            worst_raw = max(worst_raw, math.degrees(math.acos(min(1, (R @ np.array(a))[2] / np.linalg.norm(a)))))
    look(f"calibrated compass, all {len(turns)} ways it can be mounted, and iron up to 5 times the field, heading", worst, 2.5)
    look("   calibrated accelerometer, tilt", worst_raw, 1.0)
    print(f"{bad} failed" if bad else "all good")
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
