"""python make_example.py "D:\\Drone Datasets\\Examples"  - writes a made-up Remote ID recording to try in the app"""
import os
import sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tests"))
import synth

if __name__ == "__main__":
    d = sys.argv[1] if len(sys.argv) > 1 else "test_clips"
    os.makedirs(d, exist_ok=True)
    x = synth.remote_id_example()
    z = np.empty(2 * len(x), "<i2")
    z[::2], z[1::2] = np.clip(x.real * 16000, -32767, 32767), np.clip(x.imag * 16000, -32767, 32767)
    f = os.path.join(d, "EXAMPLE_drone_RemoteID_30MSps_2437MHz.cs16")
    z.tofile(f)
    print("Wrote", f)
