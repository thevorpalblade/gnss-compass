"""SignalK delta lines from the service ($source gnss-compass, SI units, one JSON object per line)."""
import json
import math

SOURCE = "gnss-compass"


def delta(values) -> bytes:
    msg = {"updates": [{"$source": SOURCE, "values": [{"path": p, "value": v} for p, v in values]}]}
    return (json.dumps(msg, separators=(",", ":")) + "\n").encode()


def heading_true(deg: float) -> bytes:
    return delta([("navigation.headingTrue", round(math.radians(deg % 360.0), 6))])


def magnetic_variation(deg: float) -> bytes:
    return delta([("navigation.magneticVariation", round(math.radians(deg), 6))])
