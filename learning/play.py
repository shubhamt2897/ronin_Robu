"""Live walking test: MuJoCo viewer plus a control window.

    python play.py                          # the policy that comes with the repo
    python play.py --run walk1              # your own training run
    python play.py --robot biped            # legs and pelvis only, the first training robot
    python play.py --hands three_finger     # three-finger hand on both arms (or: jaw)
    python play.py --short-arms             # 34 cm arms, planned for v0.12
    python play.py --two-knee               # start with two servos on each knee

Compare the ways of walking (also in the window, tab "Method"):

    python play.py --robot biped --method corrected       # planned walk + RL corrections (default)
    python play.py --robot biped --method planned         # planned walk alone
    python play.py --robot biped --method rewards         # learned from rewards, learning_v2

Start in a certain situation:

    python play.py --robot biped --method rewards --speed 10 --delay 40
    python play.py --robot biped --ground bumps --height 15 --speed 8
    python play.py --slope 3 --grip 0.5 --power 80 --weight 300 --random
    python play.py --test "slope up 4 deg" --playback 0.5

The speeds are those of the whole robot, not of its joints: the policy is given a velocity to follow, as in training.

In the MuJoCo window: drag to turn the view, scroll to zoom, double-click a part and Ctrl + right-drag to pull it.
Arrow keys change speed and turning, space pushes, backspace starts again.
"""
import argparse
import os
import subprocess
import sys
import time
import tkinter as tk
from collections import deque
from tkinter import ttk

import mujoco
import mujoco.viewer
import numpy as np

import config as C
import methods
from evaluate import SERVO, TESTS, command_at, start_test
from sim import Walker

BG, CARD, INK, SOFT, LINE = "#eef1f5", "#ffffff", "#1d2733", "#6b7787", "#d8dee6"
BLUE, GREEN, AMBER, RED = "#2563c9", "#22915a", "#d08a10", "#cf3b3b"
FONT = "Segoe UI" if os.name == "nt" else "DejaVu Sans"
SIDE_NAME = ("left", "right")            # robot's own sides, in the order of the robot file


class Panel:
    def __init__(self, walker, hands, short_arms=False):
        self.w, self.hands, self.short, self.new_hands = walker, hands, short_arms, None
        self.test, self.queue, self.push, self.keys = None, [], None, []
        self.reset_wanted = self.changed = False
        self.alive, self.frames = True, 0
        self.next_random = 0.0
        self.trace = deque(maxlen=240)
        self.root = r = tk.Tk()
        r.title("Ronin walking test")
        r.configure(bg=BG)
        r.resizable(False, False)
        r.attributes("-topmost", True)
        r.protocol("WM_DELETE_WINDOW", self.close)
        self.style()
        self.header()
        tabs = ttk.Notebook(r)
        tabs.pack(fill="both", expand=True, padx=10, pady=(0, 10))
        for name, build in (("  Walk  ", self.tab_walk), ("  Method  ", self.tab_method), ("  Ground and pushes  ", self.tab_ground),
                            ("  Servos  ", self.tab_servos), ("  Tests  ", self.tab_tests)):
            f = tk.Frame(tabs, bg=CARD, padx=14, pady=10)
            tabs.add(f, text=name)
            build(f)
        r.update_idletasks()
        r.geometry(f"+{max(r.winfo_screenwidth() - r.winfo_reqwidth() - 10, 0)}+10")

    # ------------------------------------------------------------ look
    def style(self):
        s = ttk.Style()
        s.theme_use("clam")
        s.configure(".", background=CARD, foreground=INK, font=(FONT, 10))
        s.configure("TNotebook", background=BG, borderwidth=0)
        s.configure("TNotebook.Tab", background=BG, foreground=SOFT, padding=(6, 7), borderwidth=0)
        s.map("TNotebook.Tab", background=[("selected", CARD)], foreground=[("selected", BLUE)])
        s.configure("TButton", padding=(8, 6), background="#f3f6fa", bordercolor=LINE, relief="flat")
        s.map("TButton", background=[("active", "#e3eaf4")])
        s.configure("Go.TButton", background=BLUE, foreground="white")
        s.map("Go.TButton", background=[("active", "#1c4fa3")])
        s.configure("Horizontal.TScale", background=CARD, troughcolor="#dfe6ef", bordercolor=CARD)
        for w in ("TCheckbutton", "TRadiobutton"):
            s.map(w, background=[("active", CARD)])

    def title(self, parent, text, hint=None):
        tk.Label(parent, text=text, bg=CARD, fg=INK, font=(FONT, 11, "bold")).pack(anchor="w", pady=(8, 0))
        if hint:
            tk.Label(parent, text=hint, bg=CARD, fg=SOFT, font=(FONT, 9), justify="left", wraplength=430).pack(anchor="w")

    def slider(self, parent, name, lo, hi, start, unit, call=None, digits=0):
        row = tk.Frame(parent, bg=CARD)
        row.pack(fill="x", pady=2)
        var, text = tk.DoubleVar(value=start), tk.StringVar()
        var.trace_add("write", lambda *_: text.set(f"{var.get():.{digits}f} {unit}"))
        var.set(start)
        tk.Label(row, text=name, bg=CARD, fg=INK, width=19, anchor="w", font=(FONT, 10)).pack(side="left")
        tk.Label(row, textvariable=text, bg=CARD, fg=BLUE, width=9, anchor="e", font=(FONT, 10, "bold")).pack(side="right")
        ttk.Scale(row, from_=lo, to=hi, variable=var, length=190).pack(side="left", fill="x", expand=True)
        if call:
            var.trace_add("write", lambda *_: call())
        return var

    def buttons(self, parent, items, style="TButton"):
        row = tk.Frame(parent, bg=CARD)
        row.pack(fill="x", pady=4)
        for t, f in items:
            ttk.Button(row, text=t, command=f, style=style).pack(side="left", expand=True, fill="x", padx=2)

    # ------------------------------------------------------------ parts of the window
    def header(self):
        f = tk.Frame(self.root, bg=BG, padx=14, pady=10)
        f.pack(fill="x")
        self.state, self.detail = tk.StringVar(), tk.StringVar()
        self.dot = tk.Canvas(f, width=16, height=16, bg=BG, highlightthickness=0)
        self.dot.grid(row=0, column=0, padx=(0, 8))
        self.dot_id = self.dot.create_oval(2, 2, 14, 14, fill=GREEN, width=0)
        tk.Label(f, textvariable=self.state, bg=BG, fg=INK, font=(FONT, 15, "bold"), width=24, anchor="w").grid(row=0, column=1, sticky="w")
        ttk.Button(f, text="Start again", command=self.ask_reset).grid(row=0, column=2, sticky="e")
        tk.Label(f, textvariable=self.detail, bg=BG, fg=SOFT, font=(FONT, 10), width=62, anchor="w").grid(row=1, column=0, columnspan=3, sticky="w", pady=(4, 0))
        f.columnconfigure(1, weight=1)

    def tab_walk(self, f):
        self.title(f, "Drive the robot", "Drag the blue dot: up is forward, left and right turn. Double-click to stop.")
        P = self.pad_size = 190
        row = tk.Frame(f, bg=CARD)
        row.pack(pady=6)
        c = self.pad = tk.Canvas(row, width=P, height=P, bg="#f6f8fb", highlightthickness=1, highlightbackground=LINE)
        c.pack(side="left")
        y0 = self.pad_y(0)
        c.create_line(P / 2, 0, P / 2, P, fill=LINE)
        c.create_line(0, y0, P, y0, fill=LINE)
        for x, y, t in ((P / 2, 10, "forward"), (P / 2, P - 9, "back"), (28, y0 - 9, "turn left"), (P - 30, y0 - 9, "turn right")):
            c.create_text(x, y, text=t, fill=SOFT, font=(FONT, 8))
        self.knob = c.create_oval(0, 0, 0, 0, fill=BLUE, outline="white", width=2)
        c.bind("<Button-1>", self.drag)
        c.bind("<B1-Motion>", self.drag)
        c.bind("<Double-Button-1>", lambda e: self.set_command(0))
        col = tk.Frame(row, bg=CARD)
        col.pack(side="left", padx=(14, 0), fill="y")
        for t, v in (("Stand still", 0), ("Slow, 4 cm/s", 4), ("Walk, 8 cm/s", 8), ("Faster, 12 cm/s", 12), ("Fast, 16 cm/s", 16)):
            ttk.Button(col, text=t, width=18, command=lambda v=v: self.set_command(v)).pack(pady=2)
        self.vx = self.slider(f, "Forward velocity", C.VX[0] * 100, C.VX[1] * 100, 0, "cm/s", self.move_knob, 1)
        self.yaw = self.slider(f, "Turning (+ left)", np.degrees(C.YAW[0]), np.degrees(C.YAW[1]), 0, "deg/s", self.move_knob)
        self.vy = self.slider(f, "Sideways (+ left)", C.VY[0] * 100, C.VY[1] * 100, 0, "cm/s", None, 1)
        self.random = tk.BooleanVar(value=False)
        ttk.Checkbutton(f, text="Random velocity, new one every 4 to 8 s (as in training)", variable=self.random,
                        command=self.random_on).pack(anchor="w", pady=(6, 0))
        self.title(f, "Forward velocity of the robot, last 20 s")
        self.graph = tk.Canvas(f, width=440, height=120, bg="#f6f8fb", highlightthickness=1, highlightbackground=LINE)
        self.graph.pack(pady=4)
        k = tk.Frame(f, bg=CARD)
        k.pack(anchor="w")
        for col_, t in ((SOFT, "asked"), (BLUE, "actual")):
            tk.Label(k, text="\u25ac " + t, fg=col_, bg=CARD, font=(FONT, 9)).pack(side="left", padx=(0, 12))
        self.move_knob()

    def tab_method(self, f):
        self.title(f, "How it walks", "Changing the method starts the robot again on the same ground, so you can compare.")
        self.method = tk.StringVar(value=self.w.method)
        notes = dict(corrected="A walk planned from the leg geometry. The trained policy corrects it 50 times per second.",
                     planned="The same plan without a policy. Shows what the learning adds.",
                     rewards="No plan and no step clock. The policy found every movement itself (learning_v2).")
        for k, t in methods.METHODS.items():
            ok = k != "rewards" or self.w.new_policy is not None
            b = ttk.Radiobutton(f, text=t, value=k, variable=self.method, command=self.change_method)
            b.pack(anchor="w", pady=(10, 0))
            if not ok:
                b.state(["disabled"])
            tk.Label(f, text=notes[k] if ok else "No trained policy for this robot yet.", bg=CARD, fg=SOFT, font=(FONT, 9), justify="left",
                     wraplength=410).pack(anchor="w", padx=(24, 0))
        self.title(f, "Delay", "Time from the policy to the servo. Trained with 0 to 20 ms.")
        self.delay = self.slider(f, "Commands late by", 0, 100, self.w.delay * C.SIM_DT * 1000, "ms", self.new_delay)

    def new_delay(self):
        if hasattr(self, "delay"):
            self.w.delay = self.delay.get() / 1000 / C.SIM_DT

    def change_method(self):
        self.w.method = self.method.get()
        self.ask_reset()

    def tab_ground(self, f):
        self.title(f, "Push the robot", "A short push on the body while it walks.")
        self.newton = self.slider(f, "Push strength", 0, 30, 10, "N")
        self.buttons(f, [(t, lambda a=a: self.w.push(self.newton.get(), a)) for t, a in
                         (("From behind", 0), ("From front", 180), ("From its left", -90), ("From its right", 90))])
        ch = self.mark
        self.title(f, "Ground", "Slopes are made by tilting gravity, so the floor still looks level.")
        self.up = self.slider(f, "Slope uphill", -5, 5, 0, "deg", ch, 1)
        self.side = self.slider(f, "Slope to the side", -5, 5, 0, "deg", ch, 1)
        self.kind = tk.StringVar(value="flat")
        r = tk.Frame(f, bg=CARD)
        r.pack(anchor="w", pady=(4, 0))
        for t, v in (("Flat", "flat"), ("Rough", "bumps"), ("Small steps", "steps"), ("Hills", "hills"), ("Cobbles", "cobbles"), ("Road bump", "road_bump"), ("Platform", "platform"), ("Course", "course")):
            ttk.Radiobutton(r, text=t, value=v, variable=self.kind, command=ch).pack(side="left", padx=2)
        self.bumps = self.slider(f, "Terrain height", 0, 40, 8, "mm", ch)
        self.friction = self.slider(f, "Floor grip", 0.2, 1.1, 0.9, "", ch, 2)
        self.title(f, "Robot")
        self.robot = tk.StringVar(value=C.ROBOT)
        r = tk.Frame(f, bg=CARD)
        r.pack(anchor="w", pady=(4, 0))
        tk.Label(r, text="Robot", bg=CARD, fg=INK, width=22, anchor="w").pack(side="left")
        for t, v in (("Humanoid", "humanoid"), ("Biped, legs only", "biped")):
            ttk.Radiobutton(r, text=t, value=v, variable=self.robot, command=self.change_hands).pack(side="left", padx=4)
        self.strength = self.slider(f, "Battery / servo power", 50, 100, 100, "%", ch)
        self.payload = self.slider(f, "Extra weight", 0, 1000, 0, "g", ch)
        self.hand = tk.StringVar(value=self.hands)
        r = tk.Frame(f, bg=CARD)
        if not C.BIPED:
            r.pack(anchor="w", pady=(6, 0))
        tk.Label(r, text="Hands (both the same)", bg=CARD, fg=INK, width=22, anchor="w").pack(side="left")
        for t, v in (("Parallel jaw", "jaw"), ("Three-finger", "three_finger")):
            ttk.Radiobutton(r, text=t, value=v, variable=self.hand, command=self.change_hands).pack(side="left", padx=4)
        self.arms = tk.BooleanVar(value=self.short)
        r = tk.Frame(f, bg=CARD)
        if not C.BIPED:
            r.pack(anchor="w")
        tk.Label(r, text="Arms", bg=CARD, fg=INK, width=22, anchor="w").pack(side="left")
        for t, v in (("Now, 42 cm", False), ("Shorter, 34 cm", True)):
            ttk.Radiobutton(r, text=t, value=v, variable=self.arms, command=self.change_hands).pack(side="left", padx=4)
        self.buttons(f, [("Back to normal", self.normal)])

    def tab_servos(self, f):
        self.title(f, "Load of each leg servo", "Average of the last 2 s, compared with what the servo can hold for long. "
                   "Above 100 % it will overheat on a long walk.")
        self.cv = c = tk.Canvas(f, width=440, height=330, bg=CARD, highlightthickness=0)
        c.pack(pady=6)
        self.bars, self.x100 = [], 110 + 200
        for side in (1, 0):                       # robot's right leg first
            y = 14 + (1 - side) * 165
            c.create_text(2, y, text=f"Robot's {SIDE_NAME[side]} leg", anchor="w", fill=SOFT, font=(FONT, 9, "bold"))
            for i, n in enumerate(SERVO):
                yy = y + 21 + i * 21
                c.create_text(10, yy, text=n[0].upper() + n[1:], anchor="w", fill=INK, font=(FONT, 10))
                c.create_rectangle(110, yy - 7, 390, yy + 7, fill="#eef2f7", width=0)
                self.bars.append((i + 6 * side, yy, c.create_rectangle(110, yy - 7, 110, yy + 7, width=0),
                                  c.create_text(436, yy, anchor="e", font=(FONT, 10, "bold"))))
            c.create_line(self.x100, y + 10, self.x100, y + 21 + 5 * 21 + 10, fill=INK, dash=(3, 3))
        self.two, self.rl = tk.BooleanVar(value=self.w.two_knee), tk.BooleanVar(value=True)
        ttk.Checkbutton(f, text="Two servos on each knee (planned stronger version)", variable=self.two, command=self.mark).pack(anchor="w")
        ttk.Checkbutton(f, text="RL on (off: planned walk only, or standing still with the method from rewards)", variable=self.rl).pack(anchor="w")

    def tab_tests(self, f):
        self.title(f, "Test cases", "Each test runs for 12 s. For numbers and a report, use evaluate.py.")
        row = tk.Frame(f, bg=CARD)
        row.pack(fill="x", pady=4)
        box = self.cases = tk.Listbox(row, height=12, font=(FONT, 10), activestyle="none", relief="flat", bg="#f6f8fb", fg=INK,
                                      selectbackground=BLUE, selectforeground="white", highlightthickness=1,
                                      highlightbackground=LINE, exportselection=False)
        for t in TESTS:
            box.insert("end", "  " + t[0])
        box.selection_set(2)
        bar = ttk.Scrollbar(row, command=box.yview)
        box.configure(yscrollcommand=bar.set)
        bar.pack(side="right", fill="y")
        box.pack(side="left", fill="x", expand=True)
        box.bind("<Double-Button-1>", lambda e: self.run_case())
        self.buttons(f, [("Run selected", self.run_case)], "Go.TButton")
        self.buttons(f, [("Run all", lambda: self.run_case(True)), ("Stop", self.ask_reset)])
        self.speed = self.slider(f, "Playback speed", 0.1, 3, 1, "x", None, 1)
        self.title(f, "Results")
        self.out = tk.Text(f, width=54, height=9, font=("Consolas" if os.name == "nt" else "DejaVu Sans Mono", 9),
                           relief="flat", bg="#f6f8fb", fg=INK)
        self.out.tag_configure("bad", foreground=RED)
        self.out.pack(pady=4)

    # ------------------------------------------------------------ drive pad
    def pad_y(self, v):
        lo, hi = C.VX[0] * 100, C.VX[1] * 100
        return 18 + (hi - v) / (hi - lo) * (self.pad_size - 36)

    def pad_x(self, w):
        return self.pad_size / 2 - w / np.degrees(C.YAW[1]) * (self.pad_size / 2 - 14)

    def move_knob(self):
        if hasattr(self, "yaw") and hasattr(self, "knob"):
            x, y = self.pad_x(self.yaw.get()), self.pad_y(self.vx.get())
            self.pad.coords(self.knob, x - 10, y - 10, x + 10, y + 10)

    def drag(self, e):
        self.random.set(False)
        lo, hi = C.VX[0] * 100, C.VX[1] * 100
        P = self.pad_size
        v = hi - (e.y - 18) / (P - 36) * (hi - lo)
        w = (P / 2 - e.x) / (P / 2 - 14) * np.degrees(C.YAW[1])
        self.vx.set(0 if abs(v) < 1 else float(np.clip(v, lo, hi)))
        lim = np.degrees(C.YAW[1])
        self.yaw.set(0 if abs(w) < 2 else float(np.clip(w, -lim, lim)))

    # ------------------------------------------------------------ actions
    def close(self):
        self.alive = False

    def mark(self):
        self.changed = True

    def set_command(self, vx, vy=0.0, yaw=0.0, keep=False):
        if not keep:
            self.random.set(False)
        self.vx.set(vx), self.vy.set(vy), self.yaw.set(yaw)

    def random_on(self):
        self.next_random = 0.0

    def normal(self):
        for v, x in ((self.up, 0), (self.side, 0), (self.bumps, 8), (self.friction, 0.9), (self.strength, 100), (self.payload, 0)):
            v.set(x)
        self.kind.set("flat")
        self.mark()

    def change_hands(self):
        if (self.hand.get(), self.arms.get(), self.robot.get()) != (self.hands, self.short, C.ROBOT):
            self.new_hands = self.hand.get()

    def apply(self):
        """Uses the ground and robot settings without starting again."""
        self.changed = False
        self.w.setup(two_knee=self.two.get(), strength=self.strength.get() / 100, friction=self.friction.get(),
                     payload=self.payload.get() / 1000, slope=(self.up.get(), self.side.get()),
                     ground=None if self.kind.get() == "flat" else self.kind.get(), height=self.bumps.get())

    def start(self, a):
        """The situation chosen on the command line."""
        self.set_command(a.speed, a.side, a.turn)
        self.random.set(a.random)
        for v, x in ((self.kind, a.ground), (self.bumps, a.height), (self.up, a.slope), (self.side, a.slope_side), (self.friction, a.grip),
                     (self.strength, a.power), (self.payload, a.weight), (self.speed, a.playback)):
            v.set(x)
        if a.test:
            self.queue = [t for t in TESTS if a.test == "all" or a.test in t[0]]
            self.next_case()
        else:
            self.reset_wanted = True

    def ask_reset(self):
        self.test, self.queue, self.reset_wanted = None, [], True

    def run_case(self, everything=False):
        pick = self.cases.curselection()
        self.queue = list(TESTS) if everything else [TESTS[pick[0] if pick else 0]]
        self.next_case()

    def next_case(self):
        if self.queue:
            self.test = self.queue.pop(0)
            self.push = start_test(self.w, self.test[2], self.two.get(), 0)
        else:
            self.ask_reset()

    # ------------------------------------------------------------ called every control step
    def before(self):
        w = self.w
        while self.keys:
            k = self.keys.pop(0)
            lim = np.degrees(C.YAW[1])
            if k in (265, 264):
                self.set_command(float(np.clip(self.vx.get() + (2 if k == 265 else -2), C.VX[0] * 100, C.VX[1] * 100)), 0, self.yaw.get())
            elif k in (263, 262):
                self.set_command(self.vx.get(), 0, float(np.clip(self.yaw.get() + (4 if k == 263 else -4), -lim, lim)))
            elif k == 32:
                w.push(self.newton.get(), np.random.uniform(0, 360))
            elif k == 259:
                self.ask_reset()
        if self.reset_wanted:
            self.reset_wanted = False
            w.zero = np.zeros((1, 12))
            self.apply()
            w.reset()
            self.next_random = 0.0
        if self.test:
            w.command(*command_at(self.test[1], w.time))
            if self.push and any(abs(w.time - t) < 1e-6 for t in (4.0, 8.0)):
                w.push(*self.push)
        else:
            if self.changed:
                self.apply()
            if self.random.get() and w.time >= self.next_random:
                g = np.random.default_rng()
                self.next_random = w.time + g.uniform(4, 8)
                self.set_command(g.uniform(*C.VX) * 100, g.uniform(*C.VY) * 100 * (g.random() < 0.3),
                                 np.degrees(g.uniform(*C.YAW)) * (g.random() < 0.5), keep=True)
            w.command(self.vx.get() / 100, self.vy.get() / 100, np.radians(self.yaw.get()))
        w.use_policy = self.rl.get() and w.method != "planned"

    def after(self):
        w = self.w
        if self.test and (w.fallen or w.time >= 12):
            x = np.array(w.log)[100:]
            load = np.sqrt(x[:, 6:18].mean(0)).reshape(2, 6).max(0) if len(x) else np.zeros(6)
            self.out.insert("end", f"{'FELL' if w.fallen else 'ok  '}  {self.test[0]:26s} knee {load[3]*100:3.0f} %  hip {load[2]*100:3.0f} %\n",
                            "bad" if w.fallen else "")
            self.out.see("end")
            self.next_case()

    def refresh(self):
        w = self.w
        v, c = w.vel_avg, w.clock.cmd[0]
        self.frames += 1
        if w.fallen:
            state, col = "Fallen: press Start again", RED
        elif w.clock.g[0] > 0:
            state, col = f"Walking {v[0]*100:.1f} cm/s", GREEN
        else:
            state, col = "Standing", BLUE
        self.state.set(state)
        self.dot.itemconfig(self.dot_id, fill=col)
        i = int(np.argmax(w.load))
        hot = f"hottest servo: {SIDE_NAME[i // 6]} {SERVO[i % 6]} {w.load[i]*100:.0f} %"
        self.detail.set((f"Test: {self.test[0]}   " if self.test else f"asked {c[0]*100:.1f} cm/s, turn {np.degrees(c[2]):.0f} deg/s   ") + hot)
        if self.frames % 2 == 0:
            self.trace.append((c[0] * 100, v[0] * 100))
            self.draw_graph()
            for k, y, bar, txt in self.bars:
                q = float(w.load[k])
                col = GREEN if q <= 0.85 else AMBER if q <= 1 else RED
                self.cv.coords(bar, 110, y - 7, 110 + min(q * 200, 280), y + 7)
                self.cv.itemconfig(bar, fill=col)
                self.cv.itemconfig(txt, text=f"{q*100:.0f} %", fill=col)
        self.root.update()

    def draw_graph(self):
        g, H, lo, hi = self.graph, 120, -8.0, 20.0
        g.delete("all")
        Y = lambda a: H - 6 - (np.clip(a, lo, hi) - lo) / (hi - lo) * (H - 12)
        for t in (0, 5, 10, 15):
            g.create_line(34, Y(t), 440, Y(t), fill=LINE)
            g.create_text(30, Y(t), text=f"{t}", anchor="e", fill=SOFT, font=(FONT, 8))
        if len(self.trace) > 2:
            for k, col, wd in ((0, SOFT, 2), (1, BLUE, 2)):
                pts = []
                for i, p in enumerate(self.trace):
                    pts += [36 + i * 402 / 239, Y(p[k])]
                g.create_line(*pts, fill=col, width=wd)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--stage", choices=("walk", "rough", "obstacles"), default="walk", help="rough: the policy trained on rougher ground. obstacles: feet lifted higher, road bumps and platforms")
    p.add_argument("--robot", choices=("humanoid", "biped"), default="humanoid", help="biped: legs and pelvis only")
    p.add_argument("--version", choices=("v0.12.3", "v0.12.2", "v0.12.1", "v0.12", "v0.11"), default="v0.12.3", help="robot version")
    p.add_argument("--run", help="your own run: a folder in runs/, or in learning_v2/runs/ with --method rewards")
    methods.arguments(p)
    p.add_argument("--hands", choices=("jaw", "three_finger"), default=C.HANDS)
    p.add_argument("--short-arms", action="store_true", default=C.SHORT_ARMS)
    p.add_argument("--two-knee", action="store_true")
    g = p.add_argument_group("how it starts (everything can also be changed in the window)")
    g.add_argument("--speed", type=float, default=0, metavar="CM_S", help="forward, cm/s")
    g.add_argument("--side", type=float, default=0, metavar="CM_S", help="to its left, cm/s")
    g.add_argument("--turn", type=float, default=0, metavar="DEG_S", help="to its left, degrees per second")
    g.add_argument("--random", action="store_true", help="a new random velocity every 4 to 8 s")
    g.add_argument("--ground", choices=("flat", "bumps", "steps", "hills", "cobbles", "road_bump", "platform", "course"), default="flat")
    g.add_argument("--height", type=float, default=8, metavar="MM", help="height of the uneven ground, mm")
    g.add_argument("--slope", type=float, default=0, metavar="DEG", help="uphill, degrees")
    g.add_argument("--slope-side", type=float, default=0, metavar="DEG", help="to the side, degrees")
    g.add_argument("--grip", type=float, default=0.9, help="floor grip, 0.2 to 1.1")
    g.add_argument("--power", type=float, default=100, metavar="PERCENT", help="servo power, 50 to 100")
    g.add_argument("--weight", type=float, default=0, metavar="G", help="extra weight, g")
    g.add_argument("--playback", type=float, default=1, help="0.5 is slow motion")
    g.add_argument("--test", metavar="NAME", help="run a test case, or \"all\"")
    p.add_argument("--seconds", type=float, default=0, help="close by itself after this time (for testing)")
    a = p.parse_args()
    if a.test and a.test != "all" and not [t for t in TESTS if a.test in t[0]]:
        raise SystemExit("No such test. There are: " + ", ".join(t[0] for t in TESTS))
    policy, new, path = methods.load("corrected" if a.method == "planned" else a.method, a.run)
    w = Walker(policy, a.two_knee or policy.two_knee, a.hands, a.short_arms)
    w.new_policy, w.method, w.delay = new, a.method, a.delay / 1000 / C.SIM_DT
    ui = Panel(w, a.hands, a.short_arms)
    ui.start(a)
    print(f"Method: {methods.METHODS[a.method]}\nPolicy: {path if a.method != 'planned' else 'none'}")
    # key presses arrive in the viewer's thread, so they are only noted there
    with mujoco.viewer.launch_passive(w.m, w.d, key_callback=ui.keys.append, show_left_ui=False, show_right_ui=False) as v:
        with v.lock():
            v.cam.distance, v.cam.azimuth, v.cam.elevation = 1.6, 130, -14
            v.opt.geomgroup[3] = v.opt.sitegroup[5] = 0
        start = wall = time.time()
        frame = 0
        while v.is_running() and ui.alive and not ui.new_hands:
            with v.lock():
                ui.before()
                if not w.fallen or ui.test:
                    w.step()
                ui.after()
                v.cam.lookat[:] = 0.9 * v.cam.lookat + 0.1 * np.r_[w.d.qpos[:2], 0.36]
            if w.bumps_changed:       # must be outside the lock, the viewer needs it to copy the new ground
                w.bumps_changed = False
                v.update_hfield(w.m.hfield("ground").id)
                v.update_texture(w.m.texture("ground").id)
            frame += 1
            if frame % 2 == 0:
                v.sync()
                ui.refresh()
            wall += C.CONTROL_DT / max(ui.speed.get(), 0.05)
            late = wall - time.time()
            if late > 0:
                time.sleep(late)
            elif late < -0.2:
                wall = time.time()
            if a.seconds and time.time() - start > a.seconds:
                break
        v.close()
    if ui.new_hands:                  # other hands are another robot file, so the program opens again with it
        args = [sys.executable, os.path.abspath(__file__), "--version", C.VERSION, "--robot", ui.robot.get(), "--hands", ui.new_hands]
        args += ["--run", a.run] if a.run and w.method == a.method else []
        args += ["--short-arms"] if ui.arms.get() else []
        args += ["--two-knee"] if ui.two.get() else []
        same = ui.robot.get() == C.ROBOT
        args += ["--method", w.method if same or w.method != "rewards" else "corrected", "--delay", f"{ui.delay.get():.0f}"]
        subprocess.Popen(args)
    time.sleep(0.5)                   # let the viewer finish before Python does
    os._exit(0)


if __name__ == "__main__":
    main()
