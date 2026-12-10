"""Truth lines for the relay's compass calibration, and the persistent link to the relay's status port."""
import asyncio


def truth_line(sol, variation_deg, max_sigma) -> bytes | None:
    if sol.state != "TRACK" or sol.heading_deg is None or sol.sigma_heading_deg is None or variation_deg is None:
        return None
    if not sol.sigma_heading_deg < max_sigma:
        return None
    return f"truth {sol.tow_ms} {sol.heading_deg:.3f} {sol.sigma_heading_deg:.3f} {variation_deg:.2f}\n".encode()


class TruthLink:
    """Keeps a connection to the relay's status port; counts the relay's 'truth ok' / 'truth rejected' replies."""

    def __init__(self, host, port):
        self.host, self.port = host, port
        self.writer = None
        self.sent = self.accepted = self.rejected = 0
        self.last_reject = ""

    async def run(self):
        backoff = 1.0
        while True:
            try:
                reader, self.writer = await asyncio.wait_for(asyncio.open_connection(self.host, self.port), 10)
                backoff = 1.0
                while line := await reader.readline():
                    text = line.decode(errors="replace").strip()
                    if text.startswith("truth ok"):
                        self.accepted += 1
                    elif text.startswith("truth "):
                        self.rejected += 1
                        self.last_reject = text
            except (OSError, TimeoutError, ValueError):     # ValueError: an over-long line
                pass
            finally:
                w, self.writer = self.writer, None
                if w is not None:
                    w.close()
            await asyncio.sleep(backoff)
            backoff = min(30.0, backoff * 2)

    def send(self, line: bytes) -> bool:
        if self.writer is None or self.writer.is_closing():
            return False
        self.writer.write(line)
        self.sent += 1
        return True
