"""Newline-delimited TCP servers: broadcast to up to N clients; optional line commands with replies."""
import asyncio
import logging

log = logging.getLogger("gnss-compass")


class LineServer:
    def __init__(self, name, max_clients=4, max_buffer=65536, on_line=None):
        self.name, self.max_clients, self.max_buffer, self.on_line = name, max_clients, max_buffer, on_line
        self.clients = set()
        self.server = None
        self.port = None
        self.dropped = 0

    async def start(self, host, port):
        self.server = await asyncio.start_server(self._handle, host, port)
        self.port = self.server.sockets[0].getsockname()[1]

    async def _handle(self, reader, writer):
        if len(self.clients) >= self.max_clients:
            writer.close()
            return
        self.clients.add(writer)
        try:
            while line := await reader.readline():
                if self.on_line is not None:
                    reply = self.on_line(line.decode(errors="replace").strip())
                    if reply and not writer.is_closing():
                        writer.write(reply.encode())
        except (ConnectionError, OSError):
            pass
        finally:
            self.clients.discard(writer)
            writer.close()

    def broadcast(self, data: bytes):
        for w in list(self.clients):
            if w.is_closing():
                self.clients.discard(w)
            elif w.transport.get_write_buffer_size() > self.max_buffer:
                self.clients.discard(w)
                self.dropped += 1
                log.warning("%s: dropped a client that stopped reading", self.name)
                w.close()
            else:
                w.write(data)

    def count(self) -> int:
        return len(self.clients)

    async def close(self):
        for w in list(self.clients):
            w.close()
        self.clients.clear()
        if self.server is not None:
            self.server.close()
            await self.server.wait_closed()
