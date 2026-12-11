"""Service configuration: /etc/gnss-compass.toml -> ServiceConfig."""
import dataclasses
import tomllib
from dataclasses import dataclass, field

from compass.config import Config


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class ServiceConfig:
    relay_host: str
    rover_side: str
    heading_offset_deg: float = 0.0
    relay_base_port: int = 2101
    relay_rover_port: int = 2102
    relay_status_port: int = 2100
    relay_imu_port: int = 2103
    bind: str = "0.0.0.0"
    signalk_port: int = 2111
    nmea_port: int = 10110
    status_port: int = 2110
    state_dir: str = "/var/lib/gnss-compass"
    max_record_min: int = 120
    truth_max_sigma_deg: float = 1.0
    silence_s: float = 5.0
    fusion: bool = True                 # gyro fusion from the relay's raw IMU stream
    coast_out_sigma_deg: float = 2.0    # publish fused heading while its 1-sigma is below this
    solver: dict = field(default_factory=dict)

    def solver_config(self) -> Config:
        return Config(rover_side=self.rover_side, heading_offset_deg=self.heading_offset_deg, **self.solver)


def parse(d: dict) -> ServiceConfig:
    names = {f.name for f in dataclasses.fields(ServiceConfig)}
    unknown = sorted(set(d) - names)
    if unknown:
        raise ConfigError(f"unknown keys: {', '.join(unknown)}")
    for k in ("relay_host", "rover_side"):
        if k not in d:
            raise ConfigError(f"missing required key: {k}")
    if not isinstance(d["relay_host"], str) or not d["relay_host"]:
        raise ConfigError("relay_host must be a non-empty string")
    if d["rover_side"] not in ("port", "starboard"):
        raise ConfigError("rover_side must be 'port' or 'starboard'")
    for k, v in d.items():
        if k.endswith("_port") and not (isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 65535):
            raise ConfigError(f"{k} must be a port number (0-65535)")
    solver = d.get("solver", {})
    if not isinstance(solver, dict):
        raise ConfigError("[solver] must be a table")
    bad = sorted(set(solver) - {f.name for f in dataclasses.fields(Config)})
    if bad:
        raise ConfigError(f"unknown [solver] keys: {', '.join(bad)}")
    defaults = Config()
    for k, v in solver.items():
        want = type(getattr(defaults, k))
        ok = (want is type(None) or isinstance(v, want) and not (isinstance(v, bool) and want is not bool)
              or want is float and isinstance(v, int) and not isinstance(v, bool))
        if not ok:
            raise ConfigError(f"[solver] {k} must be {want.__name__}, not {type(v).__name__}")
    if {"rover_side", "heading_offset_deg"} & set(solver):
        raise ConfigError("set rover_side and heading_offset_deg at the top level, not under [solver]")
    cfg = ServiceConfig(**d)
    try:
        cfg.solver_config()
    except (TypeError, ValueError) as e:
        raise ConfigError(f"[solver]: {e}") from e
    return cfg


def load(path) -> ServiceConfig:
    try:
        with open(path, "rb") as f:
            d = tomllib.load(f)
    except OSError as e:
        raise ConfigError(f"cannot read {path}: {e.strerror}") from e
    except tomllib.TOMLDecodeError as e:
        raise ConfigError(f"{path}: {e}") from e
    return parse(d)
