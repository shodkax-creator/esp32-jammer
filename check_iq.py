"""Inspect independent CardSDR NPZ snapshots of a known ESP32-JAMMER transmission."""
import argparse
import ctypes as ct
import os
from pathlib import Path

import numpy as np


def library():
    path = Path(__file__).parent / ("test_out/host.dll" if os.name == "nt" else "host.so")
    lib = ct.CDLL(str(path.resolve()))
    pcm = np.ctypeslib.ndpointer(np.int16, 1, flags="C_CONTIGUOUS")
    iq = np.ctypeslib.ndpointer(np.uint32, 1, flags="C_CONTIGUOUS")
    lib.tx.argtypes = [pcm, iq, ct.c_int, ct.c_int]
    lib.rx.argtypes = [iq, ct.c_int, pcm, ct.c_int]
    lib.center.argtypes = [ct.c_int, ct.c_int]
    return lib


def pack_rx(z):
    def quantize(x):
        return np.clip(np.rint(x), -512, 511).astype(np.int32).astype(np.uint32) & 1023
    return np.ascontiguousarray((quantize(z.real) << 10) | quantize(z.imag))


def occupied_mhz(power, rate_mhz):
    """Equal tails of 0.5% each, from averaged, FFT-shifted linear power."""
    total = power.sum()
    if not np.isfinite(total) or total <= 0:
        raise ValueError("No spectral power")
    cdf = np.r_[0., np.cumsum(power) / total]
    edges = np.linspace(-rate_mhz / 2, rate_mhz / 2, len(power) + 1)
    left, right = np.interp([.005, .995], cdf, edges)
    return right - left


def snapshot(lib, path, low, width):
    center = lib.center(low, width)
    if not center:
        raise ValueError("Invalid channel")
    with np.load(path, allow_pickle=False) as data:
        if int(data["center_khz"]) != center * 1000:
            raise ValueError("Set the capture center to the channel LO")
        rate = 80 if width == 40 else 40
        if int(data["fs"]) != rate * 1_000_000:
            raise ValueError(f"Capture at {rate} MS/s")
        x = data["iq"]
    if (x.ndim != 1 or not np.iscomplexobj(x) or not np.isfinite(x).all()
            or len(x) < (5120 if width == 10 else 2560) or len(x) > 16380):
        raise ValueError("Expected one raw, finite CardSDR complex IQ snapshot")
    pcm = np.zeros(80, np.int16)
    # CardSDR scales the ADC by 1/512 and exchanges axes. A constant
    # phase rotation or IQ inversion does not affect the differential RX.
    seq = lib.rx(pack_rx(512 * x), len(x), pcm, width)
    if seq < 0:
        return None
    spectrum = np.fft.fftshift(np.fft.fft((x - x.mean()) * np.hanning(len(x))))
    return seq, occupied_mhz(abs(spectrum)**2, rate)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("paths", nargs="+", type=Path, help="NPZ files or capture directories")
    parser.add_argument("--low", type=int, default=2430, help="Lower channel edge in MHz")
    parser.add_argument("--width", type=int, choices=[10, 20, 40], default=20)
    args = parser.parse_args()
    lib = library()
    found = []
    count = 0
    for p in args.paths:
        for path in sorted(p.glob("*.npz")) if p.is_dir() else [p]:
            count += 1
            try:
                result = snapshot(lib, path, args.low, args.width)
            except (OSError, KeyError, ValueError) as err:
                parser.error(f"{path}: {err}")
            if result is not None:
                seq, obw = result
                found.append(obw)
                print(f"{path.name}  CRC OK  seq={seq:3}  snapshot OBW99={obw:.2f} MHz")
    if not found:
        raise SystemExit(f"No valid frame in {count} snapshots. No bandwidth estimate.")
    print(f"Snapshots with valid frame: {len(found)}/{count}. Median RX OBW99: "
          f"{np.median(found):.2f} MHz (includes noise and other signals).")


if __name__ == "__main__":
    main()
