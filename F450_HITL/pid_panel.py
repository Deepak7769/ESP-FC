import os
import subprocess
import sys
import tempfile
import tkinter as tk

from pathlib import Path
from tkinter import filedialog, messagebox, ttk


ROOT = Path(__file__).resolve().parent

CONTROLLER = (
    ROOT / "controllers" / "f450_hitl"
)

sys.path.insert(0, str(CONTROLLER))

from pid_profile import (
    DEFAULTS,
    FEEDFORWARD,
    GROUPS,
    TERMS,
    editable,
    load_profile,
    save_profile,
    validate,
)


BACKGROUND = "#101722"
SURFACE = "#182333"
TEXT = "#EAF0F7"
MUTED = "#A4B5CB"
ACCENT = "#39C6A5"
WARNING = "#F4BC64"


def find_webots():
    candidates = [
        ROOT.parent
        / "Webots"
        / "msys64"
        / "mingw64"
        / "bin"
        / "webots.exe",

        ROOT.parent
        / "Webots"
        / "webots.exe",
    ]

    webots_home = os.environ.get(
        "WEBOTS_HOME"
    )

    if webots_home:
        candidates.append(
            Path(webots_home)
            / "msys64"
            / "mingw64"
            / "bin"
            / "webots.exe"
        )

    program_files = os.environ.get(
        "ProgramFiles"
    )

    if program_files:
        candidates.append(
            Path(program_files)
            / "Webots"
            / "msys64"
            / "mingw64"
            / "bin"
            / "webots.exe"
        )

    for path in candidates:
        if path.is_file():
            return path

    return None


class PidPanel:
    def __init__(self, root):
        self.root = root

        root.title(
            "F450 | Simulation PID Tuning"
        )

        root.geometry("1160x830")
        root.minsize(1050, 760)
        root.configure(bg=BACKGROUND)

        self.process = None
        self.session = None
        self.readback_file = None

        self.values = {}
        self.scales = {}
        self.controls = []

        self.last_readback = None
        self.loading = False

        self.status = tk.StringVar(
            value="STOPPED"
        )

        self.message = tk.StringVar(
            value="Local defaults loaded"
        )

        self.readback = tk.StringVar(
            value="Firmware readback unavailable"
        )

        self.port = tk.StringVar()

        self.mode = tk.StringVar(
            value="monitor"
        )

        self.configure_style()
        self.create_layout()
        self.set_values(DEFAULTS)

        self.root.protocol(
            "WM_DELETE_WINDOW",
            self.close,
        )

    def configure_style(self):
        style = ttk.Style()

        style.theme_use("clam")

        style.configure(
            ".",
            background=BACKGROUND,
            foreground=TEXT,
            font=("Segoe UI", 10),
        )

        style.configure(
            "TFrame",
            background=BACKGROUND,
        )

        style.configure(
            "TLabel",
            background=BACKGROUND,
            foreground=TEXT,
        )

        style.configure(
            "Title.TLabel",
            font=("Segoe UI", 22, "bold"),
            foreground=TEXT,
        )

        style.configure(
            "Section.TLabel",
            font=("Segoe UI", 12, "bold"),
            foreground=ACCENT,
        )

        style.configure(
            "Muted.TLabel",
            foreground=MUTED,
        )

        style.configure(
            "Warning.TLabel",
            foreground=WARNING,
        )

        style.configure(
            "TButton",
            padding=(12, 9),
            background=SURFACE,
            foreground=TEXT,
        )

        style.map(
            "TButton",
            background=[
                ("active", "#29435A"),
                ("disabled", "#222C39"),
            ],
        )

        style.configure(
            "Apply.TButton",
            background=ACCENT,
            foreground="#08201B",
            font=("Segoe UI", 11, "bold"),
            padding=(18, 12),
        )

        style.map(
            "Apply.TButton",
            background=[
                ("active", "#72E0C6"),
                ("disabled", "#334852"),
            ],
        )

        style.configure(
            "TEntry",
            fieldbackground=SURFACE,
            foreground=TEXT,
            padding=6,
        )

        style.configure(
            "TNotebook",
            background=BACKGROUND,
        )

        style.configure(
            "TNotebook.Tab",
            background=SURFACE,
            foreground=TEXT,
            padding=(15, 9),
        )

        style.map(
            "TNotebook.Tab",
            background=[
                ("selected", "#26445B")
            ],
        )

        style.configure(
            "Horizontal.TScale",
            background=BACKGROUND,
            troughcolor="#30465F",
        )

    def tracked_button(
        self,
        parent,
        text,
        command,
        **kwargs,
    ):
        widget = ttk.Button(
            parent,
            text=text,
            command=command,
            **kwargs,
        )

        self.controls.append(widget)

        return widget

    def create_layout(self):
        main = ttk.Frame(
            self.root,
            padding=24,
        )

        main.pack(
            fill="both",
            expand=True,
        )

        header = ttk.Frame(main)
        header.pack(fill="x")

        ttk.Label(
            header,
            text="F450 / PID Tuning",
            style="Title.TLabel",
        ).pack(side="left")

        ttk.Label(
            header,
            text="SIMULATION ONLY",
            style="Section.TLabel",
        ).pack(side="right")

        ttk.Label(
            main,
            text=(
                "Startup configuration · "
                "No live gain updates · "
                "No persistent firmware writes"
            ),
            style="Muted.TLabel",
        ).pack(anchor="w", pady=(4, 18))

        connection = ttk.Frame(main)
        connection.pack(fill="x")

        ttk.Label(
            connection,
            text="Mode",
        ).pack(side="left")

        mode_box = ttk.Combobox(
            connection,
            textvariable=self.mode,
            values=("monitor", "hitl"),
            state="readonly",
            width=13,
        )

        mode_box.pack(
            side="left",
            padx=(8, 20),
        )

        self.mode_box = mode_box

        ttk.Label(
            connection,
            text="Simulation port",
        ).pack(side="left")

        port_entry = ttk.Entry(
            connection,
            textvariable=self.port,
            width=12,
        )

        port_entry.pack(
            side="left",
            padx=8,
        )

        self.controls.append(port_entry)

        ttk.Label(
            connection,
            textvariable=self.status,
            style="Section.TLabel",
        ).pack(side="right")

        ttk.Separator(main).pack(
            fill="x",
            pady=15,
        )

        ttk.Label(
            main,
            text="RATE CONTROLLER",
            style="Section.TLabel",
        ).pack(anchor="w")

        rate = ttk.Frame(main)
        rate.pack(fill="x", pady=(8, 15))

        self.create_grid(
            rate,
            (0, 1, 2),
        )

        tabs = ttk.Notebook(main)

        tabs.pack(
            fill="both",
            expand=True,
        )

        level = ttk.Frame(
            tabs,
            padding=16,
        )

        altitude = ttk.Frame(
            tabs,
            padding=16,
        )

        others = ttk.Frame(
            tabs,
            padding=16,
        )

        tabs.add(
            level,
            text="Angle / Level",
        )

        tabs.add(
            altitude,
            text="Vertical / Altitude Hold",
        )

        tabs.add(
            others,
            text="Other PID Groups",
        )

        self.create_grid(level, (3,))

        ttk.Label(
            level,
            text=(
                "Outer attitude controller shared "
                "by roll and pitch."
            ),
            style="Muted.TLabel",
        ).pack(anchor="w", pady=12)

        self.create_grid(
            altitude,
            (5, 6),
        )

        ttk.Label(
            altitude,
            text=(
                "Altitude Hold is not mapped in "
                "the current HITL mode configuration. "
                "These values can be staged and read back."
            ),
            style="Warning.TLabel",
            wraplength=950,
        ).pack(anchor="w", pady=12)

        self.create_grid(
            others,
            (4, 7, 8, 9),
        )

        ttk.Label(
            others,
            text=(
                "Reserved groups are read-only. "
                "Feedforward values are preserved."
            ),
            style="Muted.TLabel",
        ).pack(anchor="w", pady=8)

        ttk.Label(
            main,
            textvariable=self.readback,
            style="Muted.TLabel",
            wraplength=1020,
        ).pack(anchor="w", pady=(15, 4))

        ttk.Label(
            main,
            textvariable=self.message,
            style="Warning.TLabel",
            wraplength=1020,
        ).pack(anchor="w", pady=4)

        actions = ttk.Frame(main)
        actions.pack(fill="x", pady=(12, 0))

        self.tracked_button(
            actions,
            "Restore Defaults",
            self.restore_defaults,
        ).pack(side="left", padx=(0, 8))

        self.tracked_button(
            actions,
            "Load Profile",
            self.load,
        ).pack(side="left", padx=4)

        self.tracked_button(
            actions,
            "Save Profile",
            self.save,
        ).pack(side="left", padx=4)

        self.tracked_button(
            actions,
            "Load Last Readback",
            self.load_readback,
        ).pack(side="left", padx=4)

        self.tracked_button(
            actions,
            "Apply & Restart Simulation",
            self.launch,
            style="Apply.TButton",
        ).pack(side="right")

    def create_grid(self, parent, groups):
        grid = ttk.Frame(parent)

        grid.pack(fill="x")

        headings = (
            "PROPORTIONAL",
            "INTEGRAL",
            "DERIVATIVE",
        )

        for term, heading in enumerate(headings):
            column = term * 2 + 1

            grid.columnconfigure(
                column,
                weight=1,
            )

            ttk.Label(
                grid,
                text=heading,
                style="Muted.TLabel",
            ).grid(
                row=0,
                column=column,
                columnspan=2,
                sticky="w",
                padx=8,
                pady=6,
            )

        ttk.Label(
            grid,
            text="F*",
            style="Muted.TLabel",
        ).grid(
            row=0,
            column=7,
            padx=8,
        )

        for row, group in enumerate(
            groups,
            start=1,
        ):
            ttk.Label(
                grid,
                text=GROUPS[group],
                width=18,
            ).grid(
                row=row,
                column=0,
                sticky="w",
                pady=9,
            )

            for term in range(3):
                key = (group, term)

                variable = tk.StringVar(
                    value=str(
                        DEFAULTS[group][term]
                    )
                )

                self.values[key] = variable

                column = term * 2 + 1

                scale = ttk.Scale(
                    grid,
                    from_=0,
                    to=250,
                    orient="horizontal",
                    command=lambda value, k=key:
                        self.slide(k, value),
                )

                scale.grid(
                    row=row,
                    column=column,
                    sticky="ew",
                    padx=(8, 3),
                )

                entry = ttk.Entry(
                    grid,
                    textvariable=variable,
                    width=5,
                    justify="center",
                )

                entry.grid(
                    row=row,
                    column=column + 1,
                    padx=(3, 10),
                )

                self.scales[key] = scale

                if editable(group, term):
                    self.controls.extend(
                        (scale, entry)
                    )

                    entry.bind(
                        "<KeyRelease>",
                        lambda event, k=key:
                            self.typed(k),
                    )

                    entry.bind(
                        "<FocusOut>",
                        lambda event, k=key:
                            self.typed(k),
                    )

                else:
                    scale.state(["disabled"])
                    entry.state(["readonly"])

            ttk.Label(
                grid,
                text=str( FEEDFORWARD[group] ),
                style="Muted.TLabel",
            ).grid(
                row=row,
                column=7,
                padx=8,
            )

    def slide(self, key, value):
        if self.loading:
            return

        if not editable(*key):
            return

        number = round(float(value))

        self.values[key].set(str(number))
        self.pending()

    def typed(self, key):
        if self.loading:
            return

        try:
            value = int(
                self.values[key].get()
            )

            if not 0 <= value <= 250:
                raise ValueError

            self.loading = True

            try:
                self.scales[key].set(value)
            finally:
                self.loading = False

            self.pending()

        except ValueError:
            self.message.set(
                "Enter an integer from 0 to 250."
            )

    def pending(self):
        self.message.set(
            "Pending changes. Apply & Restart "
            "to use these gains."
        )

    def collect(self):
        rows = []

        for group in range(10):
            row = []

            for term in range(3):
                value = self.values[
                    (group, term)
                ].get().strip()

                if not value.isdecimal():
                    raise ValueError(
                        f"{GROUPS[group]} "
                        f"{TERMS[term]} must be "
                        "a non-negative integer"
                    )

                row.append(int(value))

            rows.append(row)

        return validate(rows)

    def set_values(self, gains):
        gains = validate(gains)

        self.loading = True

        try:
            for group in range(10):
                for term in range(3):
                    key = (group, term)
                    value = gains[group][term]

                    self.values[key].set(
                        str(value)
                    )

                    self.scales[key].set(
                        value
                    )

        finally:
            self.loading = False

    def restore_defaults(self):
        self.set_values(DEFAULTS)

        self.message.set(
            "Source defaults restored locally. "
            "Apply & Restart is required."
        )

    def save(self):
        try:
            gains = self.collect()

            path = filedialog.asksaveasfilename(
                defaultextension=".json",
                filetypes=[
                    ("PID profile", "*.json")
                ],
                initialfile="F450_PID.json",
            )

            if path:
                save_profile(path, gains)

                self.message.set(
                    "Local PID profile saved."
                )

        except Exception as error:
            messagebox.showerror(
                "Profile error",
                str(error),
            )

    def load(self):
        path = filedialog.askopenfilename(
            filetypes=[
                ("PID profile", "*.json")
            ],
        )

        if not path:
            return

        try:
            gains = load_profile(path)

            self.set_values(gains)
            self.pending()

        except Exception as error:
            messagebox.showerror(
                "Profile error",
                str(error),
            )

    def load_readback(self):
        if self.last_readback is None:
            messagebox.showinfo(
                "Readback",
                "No verified firmware readback "
                "is available yet.",
            )
            return

        self.set_values(
            self.last_readback
        )

        self.message.set(
            "Last verified firmware values loaded."
        )

    def set_running(self, running):
        for widget in self.controls:
            if running:
                widget.state(["disabled"])
            else:
                widget.state(["!disabled"])

        self.mode_box.configure(
            state=(
                "disabled"
                if running
                else "readonly"
            )
        )

    def launch(self):
        if (
            self.process is not None
            and self.process.poll() is None
        ):
            messagebox.showwarning(
                "Simulation active",
                "Close the current Webots run first.",
            )
            return

        try:
            import re

            gains = self.collect()

            port = self.port.get().strip().upper()

            if not re.fullmatch(
                r"COM[1-9][0-9]*",
                port,
            ):
                raise ValueError(
                    "Enter a valid simulation COM port."
                )

            executable = find_webots()

            if executable is None:
                raise FileNotFoundError(
                    "Webots executable was not found."
                )

            world = (
                ROOT
                / "worlds"
                / "F450_HITL.wbt"
            )

            if not world.is_file():
                raise FileNotFoundError(
                    "F450 Webots world was not found."
                )

            confirmed = messagebox.askokcancel(
                "Apply & Restart Simulation",
                "Start a fresh simulation session?\n\n"
                "Use PID-enabled HITL firmware in its "
                "initial waiting state.\n\n"
                "Keep physical motors and ESCs "
                "disconnected.\n\n"
                "The board will not be reset "
                "automatically.",
            )

            if not confirmed:
                return

            self.session = (
                tempfile.TemporaryDirectory(
                    prefix="F450_PID_"
                )
            )

            session_dir = Path(
                self.session.name
            )

            profile = (
                session_dir / "requested.json"
            )

            self.readback_file = (
                session_dir / "readback.json"
            )

            save_profile(profile, gains)

            environment = os.environ.copy()

            environment["F450_SIM_MODE"] = (
                self.mode.get()
            )

            environment["F450_HITL_PORT"] = port

            environment["F450_PID_PROFILE"] = (
                str(profile)
            )

            environment["F450_PID_READBACK"] = (
                str(self.readback_file)
            )

            self.last_readback = None

            self.process = subprocess.Popen(
                [
                    str(executable),
                    str(world),
                ],
                cwd=str(ROOT),
                env=environment,
            )

            self.set_running(True)

            self.status.set(
                "STARTING"
            )

            self.readback.set(
                "Waiting for verified firmware readback."
            )

            self.message.set(
                "Gain editing is locked during the run."
            )

            self.root.after(
                250,
                self.monitor,
            )

        except Exception as error:
            if self.session is not None:
                self.session.cleanup()
                self.session = None

            self.set_running(False)

            messagebox.showerror(
                "Simulation startup failed",
                str(error),
            )

    def monitor(self):
        if self.process is None:
            return

        if (
            self.last_readback is None
            and self.readback_file is not None
            and self.readback_file.is_file()
        ):
            try:
                self.last_readback = (
                    load_profile(
                        self.readback_file
                    )
                )

                rows = self.last_readback

                self.readback.set(
                    f"Verified readback  |  "
                    f"Roll {rows[0]}  |  "
                    f"Pitch {rows[1]}  |  "
                    f"Yaw {rows[2]}  |  "
                    f"Level {rows[3]}"
                )

                self.status.set(
                    "PID VERIFIED"
                )

                self.message.set(
                    "Configuration verified. "
                    "Observe Webots for runtime status."
                )

            except Exception as error:
                self.message.set(
                    f"Readback error: {error}"
                )

        if self.process.poll() is None:
            self.root.after(
                250,
                self.monitor,
            )

            return

        self.process = None

        self.set_running(False)

        self.status.set("STOPPED")

        if self.last_readback is None:
            self.message.set(
                "Simulation ended without verified "
                "PID readback. Check the Webots console."
            )
        else:
            self.message.set(
                "Session ended. Prepare a fresh "
                "firmware session before restarting."
            )

        if self.session is not None:
            self.session.cleanup()
            self.session = None

    def close(self):
        if (
            self.process is not None
            and self.process.poll() is None
        ):
            messagebox.showinfo(
                "Simulation active",
                "Close the Webots simulation before "
                "closing the tuning panel.",
            )

            return

        if self.session is not None:
            self.session.cleanup()

        self.root.destroy()


if __name__ == "__main__":
    window = tk.Tk()
    PidPanel(window)
    window.mainloop()
