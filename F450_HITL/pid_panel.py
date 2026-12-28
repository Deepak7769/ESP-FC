"""Compatibility launcher for the disconnected Webots PID exercise."""
from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent / "controllers" / "f450_hitl"))
    from dashboard import panel
    panel(connected=False)
