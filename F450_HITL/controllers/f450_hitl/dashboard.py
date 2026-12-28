"""Separate Webots companion process. Input is one-way JSON on stdin."""
import json
import queue
import sys
import threading
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox

from offline import describe, profile, replay
from pid_profile import DEFAULTS, GROUPS, editable, load_profile, save_profile

FILE = Path.home() / ".f450-webots" / "offline.json"


def panel(connected=True):
    root = tk.Tk()
    root.title("F450   /   Webots lab")
    root.geometry("930x700")
    tabs = ttk.Notebook(root)
    tabs.pack(fill="both", expand=True, padx=14, pady=14)
    sensors = ttk.Frame(tabs, padding=18)
    tabs.add(sensors, text=" Virtual sensors ")
    status = ttk.Label(sensors, font=("Segoe UI", 12, "bold"), wraplength=840)
    status.pack(anchor="w", pady=12)
    details = ttk.Label(sensors, font=("Consolas", 12), justify="left")
    details.pack(anchor="w", pady=18)
    ttk.Label(sensors, text="Webots inputs only. Validity covers the packet, not sensor accuracy or board identity.").pack(anchor="w")

    updates = queue.SimpleQueue()
    current = {"status": "Waiting for first response" if connected else "Offline editor | disconnected"}

    def read():
        try:
            for line in sys.stdin:
                updates.put(json.loads(line))
        finally:
            updates.put(None)

    if connected:
        threading.Thread(target=read, daemon=True).start()

    def refresh():
        nonlocal current
        while not updates.empty():
            item = updates.get()
            if item is None:
                if "error" not in current:
                    current = {"status": "Session ended | disconnected"}
                elif not visible_fault[0]:
                    messagebox.showerror("Webots session", current["error"])
                root.destroy()
                return
            current = item
        link, text = describe(current, time.monotonic())
        visible_fault[0] = "error" in current
        status.configure(text=link)
        details.configure(text=text)
        root.after(100, refresh)

    visible_fault = [False]
    if not connected or sys.argv[-1] == "virtual":
        page = ttk.Frame(tabs, padding=12)
        tabs.add(page, text=" PID • disconnected replay ")
        if not connected:
            tabs.select(page)
        ttk.Label(page, text="Offline exercise only   /   No serial access, aircraft control or firmware readback",
                  font=("Segoe UI", 11, "bold")).pack(anchor="w")
        ttk.Label(page, text="Apply & Restart resets only the three-sample replay. Aircraft parameters stay unchanged.").pack(anchor="w", pady=6)
        source = tk.StringVar()
        ttk.Label(page, textvariable=source).pack(anchor="w")
        grid = ttk.Frame(page)
        grid.pack(fill="x", pady=8)
        for col, title in enumerate(("Group", "P", "I", "D", "Replay output")):
            ttk.Label(grid, text=title).grid(row=0, column=col, sticky="w")
        fields, outputs = {}, []
        for g, name in enumerate(GROUPS):
            ttk.Label(grid, text=name).grid(row=g+1, column=0, sticky="w", pady=7)
            for t in range(3):
                box = ttk.Frame(grid)
                box.grid(row=g+1, column=t+1, padx=6)
                var = fields[g,t] = tk.StringVar()
                if editable(g,t):
                    scale = tk.Scale(box, from_=0, to=250, orient="horizontal",
                                     showvalue=False, length=106, resolution=1)
                    scale.pack(side="left")
                    scale.configure(command=lambda v, x=var: x.set(v))
                    def sync(*_, x=var, s=scale):
                        if x.get().isdigit() and len(x.get()) <= 3 and int(x.get()) <= 250:
                            s.set(int(x.get()))
                    var.trace_add("write", sync)
                ttk.Entry(box, width=5, textvariable=var,
                          state="normal" if editable(g,t) else "readonly").pack(side="left")
            label = ttk.Label(grid, width=21)
            label.grid(row=g+1, column=4, padx=6)
            outputs.append(label)

        def fill(rows):
            for (g,t), x in fields.items():
                x.set(str(rows[g][t]))

        def show(rows, origin):
            for g, samples in enumerate(replay(rows)):
                outputs[g].configure(text=str(samples) if editable(g,0) else "Reserved")
            source.set("Active replay source: " + origin + "   |   Edits are pending until applied")

        def apply():
            try:
                rows = profile([[int(fields[g,t].get()) for t in range(3)] for g in range(10)])
                save_profile(FILE, rows)
                saved = profile(load_profile(FILE))
                if saved != rows:
                    raise ValueError("Local profile readback mismatch")
                show(saved, str(FILE))
            except Exception as error:
                messagebox.showerror("Profile not applied", str(error))

        rows, origin = DEFAULTS, "Packaged example defaults"
        if FILE.exists():
            try:
                rows, origin = profile(load_profile(FILE)), str(FILE)
            except Exception as error:
                messagebox.showwarning("Using defaults", str(error))
        fill(rows)
        show(rows, origin)
        ttk.Label(page, text="Fixed error samples [1, 1, 0] • P × error + I × cumulative error + D × change. Unitless, no firmware scaling.").pack(anchor="w", pady=8)
        ttk.Button(page, text="Stage defaults", command=lambda: fill(DEFAULTS)).pack(side="left")
        ttk.Button(page, text="Apply & Restart offline replay", command=apply).pack(side="right")
    refresh()
    root.mainloop()


if __name__ == "__main__":
    panel(len(sys.argv) > 1)
