from __future__ import annotations

import struct
import threading
import time

import serial

PORT = "/dev/ttyACM0"
BAUD = 2000000
MAGIC = b"JFRM"

FPS = 0
"""FPS limit on the wire, 0 = no limit"""

STATS_PERIOD_S = 1.0

# ---------------------------------------------------------------------------
# Controller
# ---------------------------------------------------------------------------

class StreamForwarder:
    def __init__(self, port: str = PORT, baud: int = BAUD):
        self.port_name = port
        self.baud = baud
        self.attached = False
        self.sent = 0
        self.last_stat = ""
        self.stats = 0

        self.port = None
        self._frame: bytes | None = None
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._send_thread = threading.Thread(target=self._send_loop, daemon=True)
        self._read_thread = threading.Thread(target=self._read_loop, daemon=True)

    def start(self) -> bool:
        try:
            self.port = serial.Serial(self.port_name, self.baud, timeout=0.2)
        except (serial.SerialException, OSError) as error:
            print(f"[display] no panel on {self.port_name}: {error}")
            return False

        time.sleep(0.2)
        self.port.reset_input_buffer()
        if self.port.baudrate != self.baud:
            print(f"[display] asked for {self.baud} baud, port reports {self.port.baudrate}")

        self.attached = True
        self._read_thread.start()
        self._send_thread.start()
        print(f"[display] panel on {self.port_name} at {self.baud} baud")
        return True

    def set_frame(self, frame: bytes) -> None:
        with self._lock:
            self._frame = frame

    def shutdown(self) -> None:
        if not self.attached:
            return
        self._stop.set()
        self._send_thread.join(timeout=1.0)
        self._read_thread.join(timeout=1.0)
        self.port.close()
        self.attached = False

    def _send_loop(self) -> None:
        interval = 1.0 / FPS if FPS else 0.0
        reported = time.monotonic()
        frames = 0
        payload = 0

        while not self._stop.is_set():
            began = time.monotonic()

            with self._lock:
                frame = self._frame
            if frame is None:
                time.sleep(0.01)
                continue

            packet = self._pack(frame, self.sent & 0xFFFFFFFF)
            try:
                self.port.write(packet)
                self.port.flush()
            except (serial.SerialException, OSError) as error:
                print(f"[display] link lost: {error}")
                self.attached = False
                return

            self.sent += 1
            frames += 1
            payload += len(packet)

            if interval:
                slack = interval - (time.monotonic() - began)
                if slack > 0.0:
                    time.sleep(slack)

            now = time.monotonic()
            if STATS_PERIOD_S and now - reported >= STATS_PERIOD_S:
                elapsed = now - reported
                print(f"[display] {frames / elapsed:5.2f} fps  "
                      f"{payload * 8 / elapsed / 1000:6.1f} kbps  "
                      f"| device {self.last_stat or 'n/a'}")
                reported = now
                frames = 0
                payload = 0

    def _read_loop(self) -> None:
        while not self._stop.is_set():
            try:
                line = self.port.readline()
            except (serial.SerialException, OSError):
                break
            if not line:
                continue

            text = line.decode("ascii", errors="replace").strip()
            if text.startswith("STAT "):
                self.last_stat = text[5:]
                self.stats += 1
            elif text:
                print(f"[display] device: {text}")

    @staticmethod
    def _pack(payload: bytes, sequence: int) -> bytes:
        checksum = sum(payload) & 0xFFFF
        return MAGIC + struct.pack("<IIH", len(payload), sequence, checksum) + payload
