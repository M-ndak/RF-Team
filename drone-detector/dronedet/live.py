"""Live input. PlutoSource receives from an ADALM-Pluto (receive only); SimSource replays a recording the way a
Pluto would hear it, for testing without hardware.

USB 2.0 can't carry 20 MS/s without gaps, so both deliver short snapshots. Each snapshot has no gaps inside it, and
in scan mode each one is taken on the next channel of the plan."""
import time
import numpy as np
from .dsp import extract

# centres that together cover 2401-2484 MHz: every 2.4 GHz DroneID channel, all 13 Wi-Fi channels and all three Bluetooth advertising channels
SCAN = [2410.6e6, 2429.5e6, 2437.0e6, 2444.5e6, 2460.8e6, 2474.5e6]
SETTLE = 1.0e-3          # s thrown away after tuning
# Automatic gain is done here, not by the Pluto. Its own "slow attack" loop turns the gain up in the quiet between
# bursts, so the next burst clips. Here the gain is fixed during each snapshot and remembered for each channel.
AGC_START, AGC_MIN, AGC_MAX = 40, 0, 64          # dB
AGC_LOW, AGC_HIGH, AGC_AIM = 500, 1800, 1200     # peak sample size wanted, out of 2047
CLIP_AT = 2040
CLIP_BAD = 2e-4                                  # share of clipped samples that spoils a snapshot


def agc_step(gain, peak, clipped):
    """the gain for the next snapshot on this channel. Down fast, up slowly, so a strong burst doesn't come back clipped."""
    if clipped > CLIP_BAD:
        return max(AGC_MIN, gain - 12)
    if peak > AGC_HIGH or peak < AGC_LOW:
        d = 20 * np.log10(AGC_AIM / max(peak, 1.0))
        return int(round(min(AGC_MAX, max(AGC_MIN, gain + min(d, 3.0)))))
    return gain


# A channel where something drone-like was heard gets every second snapshot for a while, so an ID or a second match comes sooner.
FOCUS_STOPS = 20         # extra snapshots after the last sign, so about 40 snapshots or 8 s in all
FOCUS_MAX = 2            # channels at once


class LiveError(RuntimeError):
    pass


class LiveSource:
    live = True
    fmt = "live"

    def __init__(self, plan, fs, dwell):
        self.plan, self.fs, self.dwell = [float(f) for f in plan], float(fs), float(dwell)
        self.fc = self.plan[0]
        self.half = min(self.fs * 0.475, 9.5e6)              # the Pluto's analogue filter is 20 MHz wide
        self.n, self.duration = 1 << 62, 1e9
        self.clip, self.gain, self.air, self.wall = 0.0, None, 0.0, time.time()
        self.focus, self.side, self.extra = {}, None, False                    # channel -> snapshots left; side: other radios of this computer (pcradio.py)
        self.lo, self.hi = min(self.plan) - self.half, max(self.plan) + self.half

    @property
    def coverage(self):
        """share of real time that is actually received"""
        return min(1.0, self.air / max(1e-6, time.time() - self.wall))

    def notice(self, fc):
        """something drone-like was heard here: come back often"""
        if len(self.plan) < 3:
            return
        f = {**self.focus}
        f.pop(fc, None)
        f[fc] = FOCUS_STOPS
        self.focus = dict(list(f.items())[-FOCUS_MAX:])

    def order(self):
        """the channel plan, with every second snapshot given to a noticed channel. The full band is still searched, at half the pace"""
        k = j = 0
        while True:
            self.extra = False
            yield self.plan[k % len(self.plan)]
            k += 1
            f = dict(self.focus)
            if f:
                fc = list(f)[j % len(f)]
                j += 1
                self.focus = {q: v - 1 for q, v in self.focus.items() if v > 1}
                if fc != self.plan[(k - 1) % len(self.plan)]:
                    self.extra = True
                    yield fc

    def blocks(self, size=0, start=0, stop=None):
        n = int(self.dwell * self.fs)
        i, stops = 0, self.order()
        self.open()
        self.wall = time.time()
        try:
            while True:
                self.fc = next(stops)
                x = self.grab(self.fc, n)
                self.air += n / self.fs
                yield i, x
                i += n
        finally:
            self.close()


class PlutoSource(LiveSource):
    def __init__(self, uri="ip:192.168.2.1", plan=SCAN, fs=20e6, dwell=0.05, gain=50, auto=False):
        super().__init__(plan, fs, dwell)
        self.uri, self.set_gain, self.auto, self.sdr, self.tuned = uri, gain, auto, None, None
        self.gains, self.applied = {}, None          # automatic gain: dB per channel, and what the Pluto is set to

    def open(self):
        try:
            import adi
        except ImportError as x:
            raise LiveError("The Pluto software isn't installed. Run install_pluto.bat, then start the app again.") from x
        except OSError as x:
            raise LiveError("The libiio library is missing. Install the libiio 0.x Windows setup .exe, then start the app again.") from x
        except Exception as x:
            raise LiveError(f"The Pluto software didn't load ({x}). Run install_pluto.bat again.") from x
        try:
            s = adi.Pluto(self.uri)
        except Exception as x:
            raise LiveError(f"No Pluto found at {self.uri}. Check the USB cable is in the middle port, wait 30 s after plugging in, and try 'ping 192.168.2.1'.") from x
        try:
            s._ctx.set_timeout(5000)
            s.sample_rate = int(self.fs)
            s.rx_rf_bandwidth = int(min(self.fs, 20e6))
            s.gain_control_mode_chan0 = "manual"
            s.rx_hardwaregain_chan0 = AGC_START if self.auto else int(self.set_gain)
            s.tx_hardwaregain_chan0 = -89                    # nothing is ever transmitted; keep the transmitter at minimum
        except Exception as x:
            raise LiveError(f"The Pluto refused a setting: {x}") from x
        try:
            s._rxadc.set_kernel_buffers_count(1)             # no queue of old samples
        except Exception:
            pass
        self.sdr, self.skip = s, int(SETTLE * self.fs)
        s.rx_buffer_size = int(self.dwell * self.fs) + self.skip

    def _receive(self, fc, gain):
        s = self.sdr
        try:
            s.rx_destroy_buffer()                            # starting a new buffer guarantees fresh samples
            if fc != self.tuned:
                s.rx_lo = int(fc)
                self.tuned = fc
            if gain is not None and gain != self.applied:
                s.rx_hardwaregain_chan0 = gain
                self.applied = gain
            return np.asarray(s.rx())
        except Exception as x:
            raise LiveError(f"Lost contact with the Pluto ({x}). Check the cable and press Start again.") from x

    def grab(self, fc, n):
        g = self.gains.get(fc, AGC_START) if self.auto else None
        for attempt in range(4):
            x = self._receive(fc, g)[self.skip:self.skip + n]
            if len(x) < n:
                raise LiveError("The Pluto returned too few samples. Try a shorter snapshot.")
            size = np.maximum(np.abs(x.real), np.abs(x.imag))
            self.clip = float(np.mean(size >= CLIP_AT))
            if not self.auto:
                self.gain = None
                break
            self.gain = g
            nxt = agc_step(g, float(np.percentile(size, 99.95)), self.clip)
            self.gains[fc] = nxt
            if self.clip <= CLIP_BAD or nxt == g or attempt == 3:
                break
            g = nxt                                          # clipped: take this snapshot again at lower gain
        return (x / 2048.0).astype(np.complex64)

    def close(self):
        if self.sdr is not None:
            try:
                self.sdr.rx_destroy_buffer()
            except Exception:
                pass
            self.sdr = None
        self.tuned = self.applied = None


class SimSource(LiveSource):
    """replays a recording, looped, tuned and band-limited like the Pluto and with the same USB gaps"""

    def __init__(self, src, plan=SCAN, fs=20e6, dwell=0.05, realtime=True):
        reach = [f for f in plan if abs(f - src.fc) < src.half]
        super().__init__(reach or [src.fc], fs, dwell)
        self.src, self.realtime, self.it = src, realtime, None

    def open(self):
        self.it, self.next = None, time.time()

    def _read(self, n):
        for _ in range(2):
            if self.it is None:
                self.it = self.src.blocks(n)
            b = next(self.it, None)
            if b is not None and len(b[1]) == n:
                return b[1]
            self.it = None
        raise LiveError("That recording is too short to replay. Pick a longer one.")

    def grab(self, fc, n):
        s = self.src
        m = int(round(n * s.fs / self.fs))
        x = self._read(m)
        x = x - x.mean()
        y = extract(x, s.fs, fc - s.fc, min(self.fs, 20e6) * .98, self.fs)
        y = np.pad(y, (0, max(0, n - len(y))))[:n].astype(np.complex64)
        if self.realtime:                                    # snapshot time + 4 bytes per sample at about 25 MB/s
            self.next = max(self.next, time.time() - 1) + self.dwell + n * 4 / 25e6
            time.sleep(max(0, self.next - time.time()))
        return y

    def close(self):
        self.it = None


def check(uri):
    """quick look for a connected Pluto"""
    p = PlutoSource(uri)
    try:
        p.open()
        a = p.sdr._ctx.attrs
        g = lambda k: (a.get(k).value if hasattr(a.get(k), "value") else a.get(k)) if a.get(k) is not None else ""
        r = {"model": g("hw_model") or "Pluto", "firmware": g("fw_version")}
        x = p.grab(2437e6, int(p.dwell * p.fs))
        r["level_db"] = float(10 * np.log10(np.mean(np.abs(x) ** 2) + 1e-20))
        return r
    finally:
        p.close()
