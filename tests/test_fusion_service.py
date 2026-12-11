"""The fusion inside the service: fused heading published at 10 Hz, and per-fix publishing as before when
there is no fused heading."""
import json, math

import numpy as np

from compass.fusion.rot import baseline_body
from compass.imu import frames
from compass.service import config as scfg, nmea
from compass.service.app import Service
from compass.solver import Solution
from tests import fusion_sim as fs

BB = baseline_body("starboard")


def frames_for(samples):
    def raw(v, scale):
        return [int(np.clip(round(x / scale), -32768, 32767)) for x in v]
    out = frames.encode(frames.CONFIG, frames.GYRO_SCALE, frames.ACC_SCALE, frames.MAG_SCALE,
                        1, 0, 0, 0, 1, 0, 0, 0, 1, 0.0, 0.0, *([0.0] * 9), 0.0, 0.0, 0.0, 0.0, 0)
    for s in samples:
        out += frames.encode(frames.INERTIAL, int(round(s.t * 1e6)), 0, *raw(s.gyro, frames.GYRO_SCALE),
                             *raw(s.acc, frames.ACC_SCALE))
    return out


def headings(lines):
    return [math.degrees(v["value"]) for ln in lines for v in json.loads(ln)["updates"][0]["values"]
            if v["path"] == "navigation.headingTrue"]


def make(tmp_path, **kw):
    cfg = scfg.parse({"relay_host": "127.0.0.1", "rover_side": "starboard", "state_dir": str(tmp_path), **kw})
    svc = Service(cfg)
    sent = []
    svc.sk.broadcast = sent.append
    return svc, sent


def test_fused_heading_replaces_per_fix_heading(tmp_path):
    svc, sent = make(tmp_path)
    t, R = fs.motion(12, yaw0=100.0, heel_deg=15.0, pitch_deg=4.0)
    S = fs.imu(t, R, noise=math.radians(0.003))
    svc.fusion.feed_imu(frames_for(S))
    for k in (len(t) - 320, len(t) - 215, len(t) - 110):      # three agreeing fixes, a second apart
        sol = Solution(fs.tow_ms(t[k]), "TRACK", 100.0, 0.0, 0.2, 0.3, list(fs.fix(R[k], BB, sigma_deg=0.0)), 0.0)
        svc.solver.step = lambda base, rover, aid=None, s=sol: s
        svc.on_epoch(None, None)
    assert len(headings(sent)) == 2              # per-fix while acquiring; the third sets the fused heading ...
    svc.publish_fused()                          # ... which then replaces it
    h = headings(sent)
    assert len(h) == 3 and abs((h[2] - 100.0 + 180) % 360 - 180) < 0.3
    assert "fusion heading" in svc.status_text()


def test_without_imu_the_per_fix_heading_is_published(tmp_path):
    svc, sent = make(tmp_path)
    sol = Solution(1000, "TRACK", 42.0, 0.0, 0.2, 0.3, [0.0, 0.893, 0.0], 0.0)
    svc.solver.step = lambda base, rover, aid=None: sol
    svc.on_epoch(None, None)
    svc.publish_fused()
    assert len(headings(sent)) == 1 and abs(headings(sent)[0] - 42.0) < 1e-4


def test_fusion_can_be_switched_off(tmp_path):
    svc, _ = make(tmp_path, fusion=False)
    assert svc.fusion is None and "fusion" not in svc.status_text()


def test_rmc_speed():
    rmc = b"$GNRMC,123519,A,4807.0380,N,01131.0000,E,10.0,084.4,230394,,,A*5A\r\n"
    assert abs(nmea.rmc_speed_mps(rmc) - 10.0 * 1852 / 3600) < 1e-9
    assert nmea.rmc_speed_mps(rmc.replace(b",A,48", b",V,48")) is None
    assert nmea.rmc_speed_mps(b"$GNGGA,123519,4807.038,N*47\r\n") is None


def test_a_fix_the_gyro_rejected_is_never_published(tmp_path):
    svc, sent = make(tmp_path, coast_out_sigma_deg=0.01)    # never a fused heading: per-fix fallback only
    t, R = fs.motion(12, yaw0=100.0)
    svc.fusion.feed_imu(frames_for(fs.imu(t, R, noise=math.radians(0.003))))
    good = [Solution(fs.tow_ms(t[k]), "TRACK", 100.0, 0.0, 0.2, 0.3, list(fs.fix(R[k], BB, 0.0)), 0.0)
            for k in (len(t) - 420, len(t) - 315, len(t) - 210)]
    k = len(t) - 105
    false = Solution(fs.tow_ms(t[k]), "TRACK", 130.0, 0.0, 0.2, 0.3, list(fs.fix(R[k], BB, 0.0, error_deg=30.0)), 0.0)
    svc.var.deg = 7.9                                       # truth lines need a variation
    truths = []
    svc.truth.send = truths.append
    for sol in (*good, false):
        svc.solver.step = lambda base, rover, aid=None, s=sol: s
        svc.on_epoch(None, None)
    assert svc.fusion.counts["gated"] == 1
    assert [round(h) for h in headings(sent)] == [100, 100, 100]
    assert len(truths) == 3                                 # nor does it train the relay's compass


def test_an_unconfirmed_fix_is_never_published_or_sent_as_truth(tmp_path):
    svc, sent = make(tmp_path, coast_out_sigma_deg=0.01)    # never a fused heading: per-fix fallback only
    t, R = fs.motion(12, yaw0=100.0)
    svc.fusion.feed_imu(frames_for(fs.imu(t, R, noise=math.radians(0.003))))
    k = len(t) - 105
    aided = Solution(fs.tow_ms(t[k]), "TRACK", 100.0, 0.0, 0.2, 0.3, list(fs.fix(R[k], BB, 0.0)), 0.0,
                     flags=["fixed", "unconfirmed"])
    svc.var.deg = 7.9
    truths = []
    svc.truth.send = truths.append
    svc.solver.step = lambda base, rover, aid=None, s=aided: s
    svc.on_epoch(None, None)
    assert headings(sent) == [] and truths == []
    assert svc.fusion.counts["unconfirmed"] == 1 and svc.fusion.counts["fixes"] == 0
