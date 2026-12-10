import datetime
import json
import math

import pytest

from compass.config import Config
from compass.receiver import gnsslog
from compass.service import config as scfg
from compass.service import nmea, signalk, truth, variation
from compass.solver import Solution


def write(tmp_path, text):
    p = tmp_path / "c.toml"
    p.write_text(text)
    return p


def test_config_minimal_and_defaults(tmp_path):
    c = scfg.load(write(tmp_path, 'relay_host = "192.0.2.10"\nrover_side = "starboard"\n'))
    assert (c.signalk_port, c.nmea_port, c.status_port) == (2111, 10110, 2110)
    assert (c.relay_base_port, c.relay_rover_port, c.relay_status_port, c.relay_imu_port) == (2101, 2102, 2100, 2103)
    sc = c.solver_config()
    assert isinstance(sc, Config) and sc.rover_side == "starboard" and sc.heading_offset_deg == 0.0


def test_config_solver_section(tmp_path):
    c = scfg.load(write(tmp_path, 'relay_host = "h"\nrover_side = "port"\nheading_offset_deg = 1.5\n'
                                  '[solver]\nbaseline_m = 1.2\n'))
    sc = c.solver_config()
    assert sc.baseline_m == 1.2 and sc.heading_offset_deg == 1.5 and sc.rover_side == "port"


@pytest.mark.parametrize("text,msg", [
    ('rover_side = "port"\n', "relay_host"),
    ('relay_host = "h"\n', "rover_side"),
    ('relay_host = "h"\nrover_side = "aft"\n', "rover_side"),
    ('relay_host = "h"\nrover_side = "port"\nsignalk_port = 70000\n', "signalk_port"),
    ('relay_host = "h"\nrover_side = "port"\nbogus = 1\n', "bogus"),
    ('relay_host = "h"\nrover_side = "port"\n[solver]\nnot_a_field = 1\n', "not_a_field"),
    ('relay_host = "h"\nrover_side = "port"\n[solver]\nrover_side = "port"\n', "top level"),
    ('relay_host = "h"\nrover_side = \n', "c.toml"),
])
def test_config_errors(tmp_path, text, msg):
    with pytest.raises(scfg.ConfigError, match=msg):
        scfg.load(write(tmp_path, text))


def test_config_missing_file(tmp_path):
    with pytest.raises(scfg.ConfigError, match="cannot read"):
        scfg.load(tmp_path / "nope.toml")


GGA = gnsslog.nmea("GNGGA,123519.00,4807.0380,N,01131.0000,E,1,12,0.8,30.0,M,0.0,M,,")
RMC = gnsslog.nmea("GNRMC,123519.00,A,4807.0380,N,01131.0000,E,0.0,0.0,231226,,,A,V")
RTCM = b"\xd3\x00\x04\x43\x50\x00\x00\x11\x22\x33"


def test_nmea_whole_and_split_across_feeds():
    blob = RTCM + GGA + RTCM + RMC
    x = nmea.NmeaExtractor()
    out = x.feed(blob[:15]) + x.feed(blob[15:-10]) + x.feed(blob[-10:])
    assert out == [GGA, RMC]


def test_nmea_rejects_bad_checksum_proprietary_and_cut():
    cs = int(GGA[-4:-2], 16) ^ 1
    bad = GGA[:-4] + f"{cs:02X}".encode() + b"\r\n"
    pair = gnsslog.nmea("PAIR001,432,0")
    cut = GGA[:20] + RTCM + GGA[20:]
    assert nmea.NmeaExtractor().feed(bad + pair + cut + RMC) == [RMC]


def test_signalk_delta_lines():
    line = signalk.heading_true(352.5)
    assert line.endswith(b"\n")
    u = json.loads(line)["updates"][0]
    assert u["$source"] == "gnss-compass"
    assert u["values"] == [{"path": "navigation.headingTrue", "value": round(math.radians(352.5), 6)}]
    assert json.loads(signalk.heading_true(361.0))["updates"][0]["values"][0]["value"] == round(math.radians(1.0), 6)
    v = json.loads(signalk.magnetic_variation(-3.0))["updates"][0]["values"][0]
    assert v == {"path": "navigation.magneticVariation", "value": round(math.radians(-3.0), 6)}


def sol(state="TRACK", h=352.6, s=0.4):
    return Solution(123456, state, h, 1.0, s, 0.8)


def test_truth_line_gating_and_format():
    assert truth.truth_line(sol(), 6.25, 1.0) == b"truth 123456 352.600 0.400 6.25\n"
    assert truth.truth_line(sol(state="HOLD"), 6.25, 1.0) is None
    assert truth.truth_line(sol(s=1.2), 6.25, 1.0) is None
    assert truth.truth_line(sol(), None, 1.0) is None
    assert truth.truth_line(Solution(1, "TRACK"), 6.25, 1.0) is None


# NOAA WMM2025 test values, height 0 km (https://www.ncei.noaa.gov/sites/default/files/2025-02/WMM2025_TEST_VALUES.txt)
NOAA = [(2025.0, 80.0, 0.0, 1.28), (2025.0, 0.0, 120.0, -0.16), (2025.0, -80.0, 240.0, 68.78),
        (2027.5, 80.0, 0.0, 2.59), (2027.5, 0.0, 120.0, -0.24), (2027.5, -80.0, 240.0, 68.49)]


@pytest.mark.parametrize("year,lat,lon,want", NOAA)
def test_declination_matches_noaa(year, lat, lon, want):
    assert abs(variation.declination(lat, lon, 0.0, year) - want) < 0.006


def test_variation_recompute_rules():
    v = variation.Variation()
    t0 = datetime.datetime(2026, 12, 10, 12, tzinfo=datetime.timezone.utc)
    m = datetime.timedelta(minutes=1)
    assert v.update(None, t0) is False and v.deg is None
    assert v.update((59.33, 18.07, 30.0), t0) is True
    assert 0.0 < v.deg < 15.0
    assert v.update((59.34, 18.07, 30.0), t0 + 5 * m) is False    # 1.1 km, 5 min
    assert v.update((59.40, 18.07, 30.0), t0 + 6 * m) is True     # 7.8 km
    assert v.update((59.40, 18.07, 30.0), t0 + 17 * m) is True    # 11 min since last


def test_rmc_gets_the_variation_filled_in():
    out = nmea.with_variation(RMC, -3.456)
    body = out[1:out.index(b"*")]
    f = body.split(b",")
    assert f[10:12] == [b"3.5", b"W"] and f[:10] == RMC[1:].split(b",")[:10]
    assert out == gnsslog.nmea(body.decode())
    assert nmea.with_variation(RMC, 7.94).split(b",")[10:12] == [b"7.9", b"E"]
    assert nmea.with_variation(RMC, None) == RMC
    assert nmea.with_variation(GGA, 7.9) == GGA


def test_declination_year_is_clamped_to_the_model():
    v = variation.Variation()
    v.update((59.33, 18.07, 30.0), datetime.datetime(1970, 1, 1, tzinfo=datetime.timezone.utc))
    assert abs(v.deg - variation.declination(59.33, 18.07, 30.0, 2025.0)) < 1e-9


def test_config_solver_value_types(tmp_path):
    with pytest.raises(scfg.ConfigError, match="baseline_m"):
        scfg.load(write(tmp_path, 'relay_host = "h"\nrover_side = "port"\n[solver]\nbaseline_m = "0.9"\n'))
    c = scfg.load(write(tmp_path, 'relay_host = "h"\nrover_side = "port"\n[solver]\nbaseline_m = 1\n'))
    assert c.solver_config().baseline_m == 1
