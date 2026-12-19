"""Raw IMU stream decoding and the gyro noise analysis."""
import math

import numpy as np
import pytest

from compass.fusion import allan
from compass.fusion.imu_stream import ImuStream
from compass.imu import frames


def test_imu_stream_applies_orientation_and_skips_unusable_samples():
    st = ImuStream()
    raw = (100, 0, 0, 0, 0, -8192)                       # gyro +x, accelerometer -z (chip frame)
    data = frames.encode(frames.INERTIAL, 1_000_000, 0, *raw)            # before CONFIG: dropped
    flip = (1, 0, 0, 0, -1, 0, 0, 0, -1)                                  # chips facing down
    data += frames.encode(frames.CONFIG, frames.GYRO_SCALE, frames.ACC_SCALE, frames.MAG_SCALE, *flip,
                          0.0, 0.0, *([0.0] * 9), 0.0, 0.0, 0.0, 0.0, 0)
    data += frames.encode(frames.INERTIAL, 2_000_000, frames.FLAG_PICO_TIME, *raw)  # Pico time: dropped
    data += frames.encode(frames.INERTIAL, 3_000_000, 0, *raw)
    data += frames.encode(frames.PRESSURE, 3_000_000, 0, 4_000_000, 1234)
    s = st.feed(data)
    assert len(s) == 1 and st.dropped_no_config == 1 and st.dropped_pico_time == 1
    assert s[0].t == 3.0 and st.temp_c == pytest.approx(12.34)
    assert s[0].gyro == pytest.approx([100 * frames.GYRO_SCALE, 0, 0])
    assert s[0].acc == pytest.approx([0, 0, 8192 * frames.ACC_SCALE])


def test_white_noise_density_is_recovered():
    fs, n = 105.7, 0.003                       # deg/s/sqrt(Hz), about the LSM6DSO on the relay
    x = np.random.default_rng(0).normal(0.0, n * math.sqrt(fs), int(fs * 3600))
    taus, ad = allan.adev(x, fs)
    assert allan.noise_density(taus, ad) == pytest.approx(n, rel=0.05)
    assert ad[-1] < ad[0]


def test_temperature_slope():
    t = np.arange(0, 3600, 0.01)
    temp = 15.0 + 5.0 * t / 3600
    rate = 0.4 + 0.02 * (temp - 15.0) + np.random.default_rng(1).normal(0, 0.03, len(t))
    assert allan.temperature_slope(t, rate, temp) == pytest.approx(0.02, rel=0.05)
    assert allan.temperature_slope(t, rate, np.full(len(t), 15.0)) is None


def test_decoder_is_linear_on_a_large_buffer():
    """A whole recording file (MBs) in one feed: ten times the data must take about ten times as long, not a
    hundred. CPU time, so that other work on the machine (parallel tests) does not count."""
    import time
    from compass.imu import frames
    one = frames.encode(frames.INERTIAL, 1, 0, 1, 2, 3, 4, 5, 6)

    def cpu(n):
        data = one * n
        t = time.process_time()
        out = frames.Decoder().feed(data)
        assert len(out) == n
        return time.process_time() - t

    small, large = cpu(10000), cpu(100000)                       # 0.25 MB, 2.5 MB
    assert large < 30.0 * max(small, 1e-3)
