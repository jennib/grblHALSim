"""Expose the virtual controller over the desktop app's raw TCP connection."""

import os
from pathlib import Path
import socket
import sys
from time import monotonic

from virtual_controller import BANNER, SimulatorInput, VirtualController


ROOT = Path(__file__).resolve().parent
FROZEN = getattr(sys, "frozen", False)
def data_directory():
    if FROZEN and sys.platform == "win32":
        return Path(os.environ.get("LOCALAPPDATA") or Path.home() / "AppData" / "Local") / "grblHAL Simulator"
    if FROZEN and sys.platform == "darwin":
        return Path.home() / "Library" / "Application Support" / "grblHAL Simulator"
    if ROOT == Path("/usr/share/grblhal-simulator"):
        return Path(os.environ.get("XDG_CONFIG_HOME") or Path.home() / ".config") / "grblhal-simulator"
    return ROOT / ".simulator"


DATA_DIR = data_directory()
DEFAULT_PORT = 23 if sys.platform == "win32" else 2323
CHUNK_SIZE = 4096
OUTPUT_HIGH_WATER = 65536


class SimulatorSession:
    def __init__(self, port, data_dir=DATA_DIR, host="0.0.0.0", on_activity=None, *,
                 playback_rate=1, alarm_on_overtravel=False):
        self.client = None
        self.peer = None
        self.pending_output = bytearray()
        self.on_activity = on_activity
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        try:
            if os.name == "nt":
                self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_EXCLUSIVEADDRUSE, 1)
            else:
                self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.listener.bind((host, port))
            self.listener.listen(1)
            self.listener.setblocking(False)
            self.port = self.listener.getsockname()[1]
            self.engine = VirtualController(data_dir / str(self.port) / "controller.json", self.send,
                                            self.trace_command if on_activity else None, playback_rate=playback_rate,
                                            alarm_on_overtravel=alarm_on_overtravel)
        except OSError:
            self.listener.close()
            raise

    def send(self, *lines):
        if self.on_activity:
            for line in lines:
                if line.startswith(("ALARM:", "error:")):
                    self.on_activity(line, error=True)
        if self.client is not None:
            self.pending_output.extend(("\r\n".join(lines) + "\r\n").encode("ascii"))

    def trace_command(self, command):
        # Skip routine reads so motion, settings writes and alarms stay visible.
        if not command.startswith("$") or command.startswith(("$H", "$X")) or (
                "=" in command and not command.startswith(("$#=", "$AUTO="))):
            self.on_activity(f"Sender › {command}")

    def poll(self):
        now = monotonic()
        self.engine.tick(now, allow_auto_report=len(self.pending_output) < OUTPUT_HIGH_WATER)
        if self.client is None:
            try:
                client, peer = self.listener.accept()
            except BlockingIOError:
                return None
            try:
                client.setblocking(False)
                client.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            except OSError:
                client.close()
                return None
            self.client, self.peer = client, peer
            self.engine.start_sender_reports(now)
            self.send(BANNER)

        # Leave excess input in the socket until the controller has processed
        # enough commands. This also bounds the work done in a Tk timer callback.
        if len(self.engine.commands) < 128 and len(self.pending_output) < OUTPUT_HIGH_WATER:
            try:
                data = self.client.recv(CHUNK_SIZE)
            except BlockingIOError:
                data = None
            except OSError:
                data = b""
            if data == b"":
                self.disconnect()
                return None
            if data:
                self.engine.receive(data, now)

        if self.pending_output:
            try:
                sent = self.client.send(self.pending_output)
                del self.pending_output[:sent]
            except BlockingIOError:
                pass
            except OSError:
                self.disconnect()
        return self.peer

    def disconnect(self):
        if self.client is not None:
            self.client.close()
        self.client = self.peer = None
        self.pending_output.clear()
        self.engine.disconnect()

    def close(self):
        self.disconnect()
        self.listener.close()
