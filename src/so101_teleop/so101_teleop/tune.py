"""tune -- live sliders for how the arm moves. Run it while the teleop launch is up:

    ros2 run so101_teleop tune

Drag a slider and let go: the new value goes to the running nodes at once (ROS parameters).
  Arm speed, Braking      -> touch_node (the Touch target's limits; with the leader arm: teleop's speed cap)
  Servo P, D, accel       -> the follower driver, which writes them to the servos from its own loop
"Launch line" prints the command that starts with what you found, so you can keep it.
Servo sliders set every servo alike, replacing the profile's per-joint values until the next launch.
Nothing here moves the arm by itself: it only changes limits and gains of what's already running.
"""

import queue
import threading
import tkinter as tk

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient

TOUCH, DRIVER, TELEOP = "/touch_driver", "/follower/driver", "/teleop"

# label, node, parameter, low, high, step, type, hint
SLIDERS = [
    ("Arm speed  [rad/s]", TOUCH, "max_joint_speed", 0.5, 4.0, 0.1, float, "top speed of each joint"),
    ("Braking  [rad/s²]", TOUCH, "max_joint_accel", 2.0, 60.0, 1.0, float,
     "how hard it may stop. Low = smooth but late, 60 = barely limited"),
    ("Servo P", DRIVER, "p_gain", 8, 48, 1, int, "stiffness. Higher = less lag and sag, more buzz"),
    ("Servo D", DRIVER, "d_gain", 0, 80, 1, int, "damping. Higher = less wobble at stops; too high buzzes"),
    ("Servo accel", DRIVER, "accel", 20, 254, 1, int, "the servo's own ramp. 100 = ~15 rad/s², 254 = ~39"),
]
LAUNCH_ARG = {"max_joint_speed": "arm_speed", "max_joint_accel": "brake", "p_gain": "p_gain", "d_gain": "d_gain",
              "accel": "accel"}


class Tuner(Node):
    def __init__(self):
        super().__init__("tune")
        self.clients_ = {n: AsyncParameterClient(self, n) for n in (TOUCH, DRIVER, TELEOP)}


def main():
    rclpy.init()
    node = Tuner()
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    up = {n: c.wait_for_services(timeout_sec=2.0) for n, c in node.clients_.items()}
    if not up[DRIVER]:
        print("No follower driver found. Start the teleop launch first (touch_teleop or leader_teleop).")
        rclpy.shutdown()
        return

    def get(n, names):
        fut = node.clients_[n].get_parameters(names)
        ev = threading.Event()
        fut.add_done_callback(lambda _: ev.set())
        if not ev.wait(2.0) or fut.result() is None:
            return {}
        return dict(zip(names, [parameter_value_to_python(v) for v in fut.result().values]))

    start = {}
    for label, n, p, lo, hi, step, kind, hint in SLIDERS:
        if not up[n]:
            continue
        v = get(n, [p]).get(p)
        if v is None or (isinstance(v, (int, float)) and v < 0):  # -1 = "leave as is" in the driver
            v = {"p_gain": 24, "d_gain": 24, "accel": 100}.get(p, lo)
        start[p] = kind(v)
    if not up[TOUCH] and up[TELEOP]:  # leader arm: no Touch node, teleop's cap is the speed limit
        start["max_speed"] = float(get(TELEOP, ["max_speed"]).get("max_speed", 3.0))

    msgs = queue.Queue()  # results from the ROS thread -> the window

    def send(n, p, v):
        fut = node.clients_[n].set_parameters([Parameter(p, value=v)])

        def done(f):
            r = f.result()
            ok = r is not None and r.results[0].successful
            msgs.put(f"{p} = {v}" if ok else f"{p}: refused ({r.results[0].reason if r else 'no answer'})")
        fut.add_done_callback(done)

    # ---- window
    root = tk.Tk()
    root.title("SO-101 tune")
    vars_ = {}
    row = 0

    def apply(p, n, kind, var):
        v = kind(round(var.get(), 2))
        send(n, p, v)
        if p == "max_joint_speed" and up[TELEOP]:  # teleop's cap stays a backstop just above it
            send(TELEOP, "max_speed", min(6.0, v + 1.0))

    rows = list(SLIDERS)
    if "max_speed" in start:
        rows = [("Arm speed  [rad/s]", TELEOP, "max_speed", 0.5, 5.0, 0.1, float, "teleop's speed cap")] + \
               [r for r in SLIDERS if r[1] != TOUCH]
    for label, n, p, lo, hi, step, kind, hint in rows:
        if p not in start:
            continue
        var = tk.DoubleVar(value=start[p])
        vars_[p] = (var, n, kind)
        tk.Label(root, text=label, font=("Segoe UI", 10, "bold")).grid(row=row, column=0, sticky="w", padx=10, pady=(8, 0))
        s = tk.Scale(root, variable=var, from_=lo, to=hi, resolution=step, orient="horizontal", length=380)
        s.grid(row=row, column=1, padx=10, pady=(8, 0))
        s.bind("<ButtonRelease-1>", lambda e, p=p, n=n, kind=kind, var=var: apply(p, n, kind, var))
        tk.Label(root, text=hint, fg="#666").grid(row=row + 1, column=0, columnspan=2, sticky="w", padx=10)
        row += 2

    status = tk.Label(root, text="drag a slider and let go", fg="#205080")
    status.grid(row=row, column=0, columnspan=2, sticky="w", padx=10, pady=8)

    def reset():
        for p, (var, n, kind) in vars_.items():
            var.set(start[p])
            apply(p, n, kind, var)

    def launch_line():
        args = " ".join(f"{LAUNCH_ARG[p]}:={kind(round(var.get(), 2))}" for p, (var, n, kind) in vars_.items()
                        if p in LAUNCH_ARG)
        which = "touch_teleop.launch.py move:=true enable_force:=true" if up[TOUCH] else \
            "leader_teleop.launch.py move:=true"
        line = f"ros2 launch so101_teleop {which} {args}"
        print(line, flush=True)
        root.clipboard_clear()
        root.clipboard_append(line)
        status.config(text="launch line printed in the terminal and copied")

    bar = tk.Frame(root)
    bar.grid(row=row + 1, column=0, columnspan=2, pady=(0, 10))
    tk.Button(bar, text="Reset to start values", command=reset).pack(side="left", padx=5)
    tk.Button(bar, text="Launch line", command=launch_line).pack(side="left", padx=5)

    def poll():
        try:
            while True:
                status.config(text=msgs.get_nowait())
        except queue.Empty:
            pass
        root.after(100, poll)

    poll()
    try:
        root.mainloop()
    finally:
        ex.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
