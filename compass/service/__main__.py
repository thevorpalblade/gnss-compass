"""python -m compass.service --config /etc/gnss-compass.toml"""
import argparse
import asyncio
import dataclasses
import logging
import signal
import sys

from compass.service import config
from compass.service.app import Service


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="python -m compass.service", description=__doc__)
    ap.add_argument("--config", default="/etc/gnss-compass.toml")
    ap.add_argument("--state-dir", help="override state_dir (ephemerides, recordings)")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    try:
        cfg = config.load(a.config)
    except config.ConfigError as e:
        print(f"config error: {e}", file=sys.stderr)
        return 2
    if a.state_dir:
        cfg = dataclasses.replace(cfg, state_dir=a.state_dir)
    svc = Service(cfg)

    async def go():
        loop = asyncio.get_running_loop()
        for sig in (signal.SIGTERM, signal.SIGINT):
            loop.add_signal_handler(sig, svc.stop)
        await svc.run()

    asyncio.run(go())
    return 0


if __name__ == "__main__":
    sys.exit(main())
