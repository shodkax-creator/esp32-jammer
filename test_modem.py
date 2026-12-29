"""Run against the same C++ codec, pulse shaper and demodulator as the board."""
import tempfile
from pathlib import Path

import numpy as np

from check_iq import library, occupied_mhz, pack_rx, snapshot


def signed(x):
    return ((x & 1023) ^ 512).astype(np.int32) - 512


def main():
    lib = library()
    rng = np.random.default_rng(42)
    out = np.empty(80, np.int16)
    tx = np.empty(5122, np.uint32)

    def noise(n):
        return rng.normal(size=n) + 1j*rng.normal(size=n)

    def rx(z, width):
        return lib.rx(pack_rx(z), len(z), out, width)

    for width in (-1, 0, 5, 15, 30, 80, 2**31 - 1):
        assert lib.center(2400, width) == 0
    for bw in (10, 20, 40):
        fs = 80 if bw == 40 else 40
        sps = fs // bw
        n = sps * 1280
        high = 2780 - bw
        for low in (1841, 1842, 2209, 2210, 2430, high, high+1, 2**31-1):
            expect = low + bw//2 if 1842 <= low <= high else 0
            assert lib.center(low, bw) == expect
        power = np.zeros(n)
        freq = np.fft.fftfreq(n)
        min_corr = 1.
        for k in range(160):
            # One test signal with varying pitch and a second harmonic.
            angle = 2*np.pi*np.arange(160)*(370 + 5*k)/16000
            pcm = np.rint(10500*np.sin(angle) + 3000*np.sin(2*angle+.3)).astype(np.int16)
            seq = (k + 200) % 256
            tx.fill(0xdeadbeef)
            assert lib.tx(pcm, tx[1:], seq, bw) == n
            assert tx[0] == tx[n+1] == 0xdeadbeef
            waveform = signed(tx[1:n+1]) + 1j*signed(tx[1:n+1] >> 10)
            assert np.max(abs(waveform)) < 512
            fft = np.fft.fft(waveform)
            power += abs(np.fft.fftshift(fft))**2
            # Fractional timing, baseband roll-off, phase, conjugation, carrier
            # offset, additive noise and DC. No sample-perfect alignment.
            delay = (k % 16)/16
            response = np.exp(-.35*(2*freq*sps)**4)
            r = np.fft.ifft(fft*response*np.exp(-2j*np.pi*freq*delay))
            if k % 2:
                r = r.conjugate()
            offset = rng.uniform(-125000, 125000)
            phase = rng.uniform(-np.pi, np.pi) + 2*np.pi*offset*np.arange(n)/(fs*1e6)
            start = 107 + 31*k % n
            x = noise(3*n)*20 + 10 - 8j
            x[start:start+n] += .52*r*np.exp(1j*phase)
            assert rx(x, bw) == seq, (bw, k)
            corr = np.corrcoef(out, pcm.reshape(-1, 2).mean(axis=1))[0, 1]
            min_corr = min(corr, min_corr)
            assert corr > .94, (bw, k, corr)
            assert rx(x, 40 if bw == 20 else 20) == -1
            assert rx(noise(3*n)*22, bw) == -1
            assert rx(waveform[:n//2], bw) == -1
            # Conjugating a range of payload chips flips multiple bits.
            damaged = waveform.copy()
            damaged[500*sps:572*sps] = damaged[500*sps:572*sps].conjugate()
            assert rx(damaged, bw) == -1
        obw = occupied_mhz(power, fs)
        assert .98*bw < obw < 1.02*bw
        assert power[abs(np.fft.fftshift(freq))*fs < .5*bw].sum()/power.sum() > .985

        # A three-copy window straddles a NoModem bank gap. For every initial
        # whole-sample phase, expect at least one complete clean packet.
        bank = np.tile(waveform, 15360//n)
        seam = 84 * fs // 240
        train = pack_rx(np.r_[bank, np.zeros(seam), bank])
        for j in range(n):
            part = train[j+15360-n:j+15360+2*n]
            assert lib.rx(part, len(part), out, bw) == seq, (bw, j)
        with tempfile.TemporaryDirectory() as td:
            path = Path(td)/"test.npz"
            args = dict(center_khz=lib.center(2430, bw)*1000, fs=fs*1_000_000)
            np.savez(path, iq=(1j*bank/512).astype(np.complex64), **args)
            got, estimate = snapshot(lib, path, 2430, bw)
            assert got == seq and abs(estimate/bw - 1) < .05
            np.savez(path, iq=np.zeros(8192, np.complex64), **args)
            assert snapshot(lib, path, 2430, bw) is None
            try:
                snapshot(lib, path, 2431, bw)
            except ValueError:
                pass
            else:
                raise AssertionError("incorrect center was accepted")
        print(f"{bw} MHz ({fs} MS/s): 160/160, OBW99 {obw:.3f} MHz, min correlation {min_corr:.4f}")
    print("CRC, truncation, noise, bank gaps, wrong profiles, limits, wrap and NPZ OK")


if __name__ == "__main__":
    main()
