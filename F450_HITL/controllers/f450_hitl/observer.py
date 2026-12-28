"""Lossy display channel. Never wait for the GUI on a simulation step."""
import json
from pathlib import Path
import queue
import subprocess
import sys
import threading
import time

from offline import snapshot


class Observer:
    def __init__(self, mode):
        self.mode = mode
        self.next_display = 0
        self.pending = queue.Queue(maxsize=1)
        self.finished = threading.Event()
        threading.Thread(target=self._display, daemon=True).start()
        self.post({"status": "Opening " + mode + " | no validated response yet"})

    def _display(self):
        try:
            child = subprocess.Popen(
                [sys.executable, str(Path(__file__).with_name("dashboard.py")), self.mode],
                stdin=subprocess.PIPE, text=True, encoding="ascii")
            with child.stdin as pipe:
                while not self.finished.is_set() or not self.pending.empty():
                    try:
                        item = self.pending.get(timeout=0.1)
                    except queue.Empty:
                        continue
                    pipe.write(json.dumps(item) + "\n")
                    pipe.flush()
        except OSError as error:
            print("Dashboard unavailable:", error)

    def post(self, item):
        try:
            self.pending.put_nowait(item)
        except queue.Full:
            pass

    def sample(self, packet, reply_us):
        now = time.monotonic()
        if now >= self.next_display:
            self.next_display = now + 0.1
            self.post(snapshot(self.mode, packet, reply_us, now))

    def close(self):
        self.finished.set()
