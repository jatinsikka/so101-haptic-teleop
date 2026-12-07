"""Our contact_wall copy with stop_speed: the cases from a logged run (grasps 2026-12-06)."""

from so101_teleop.contact_wall import ContactWall


class Null:
    def __init__(self):
        self.sent = []

    def write(self, d):
        self.sent.append(d)


def wall(stop_speed=60):
    return ContactWall(Null(), lambda ticks: 5.0, 150, "spring", 112.6, release_closing_ticks=250,
                       stop_speed=stop_speed)


def run(w, samples, dt=0.005):
    """samples: (position, goal, speed) per tick. Returns the time of the first contact, or None."""
    for k, (pos, goal, speed) in enumerate(samples):
        if w.update(k * dt, 5.0, pos, goal, speed) == "contact":
            return k * dt
    return None


def test_lagging_while_closing_is_not_contact():
    """Closing freely at 450 ticks/s, 88 ticks behind the goal (ROS lag): James's fast path fired here."""
    assert run(wall(), [(3000 - 450 * 0.005 * k, 3000 - 450 * 0.005 * k - 88, -450) for k in range(60)]) is None
    assert run(wall(stop_speed=None), [(3000 - 450 * 0.005 * k, 3000 - 450 * 0.005 * k - 88, -450)
                                       for k in range(60)]) is not None  # his thresholds: false contact


def test_turnaround_pause_is_not_contact():
    """Opening at 850 ticks/s, a 40 ms stop at the turnaround with the goal 50-74 below, then closing freely."""
    s = [(2400 + 4.25 * k, 2400 + 4.25 * k + 90, 850) for k in range(20)]
    s += [(2485, 2430, 0)] * 8
    s += [(2485 - 6 * k, 2380 - 6 * k, -1200) for k in range(40)]
    assert run(wall(), s) is None


def test_starting_from_rest_is_not_contact():
    """Handle closed fast: the goal jumps 110 ticks ahead, the gripper sits still for its ~100 ms lag, then goes."""
    s = [(2800, 2690, 0)] * 20 + [(2800 - 5 * k, 2690 - 5 * k, -1000) for k in range(40)]
    assert run(wall(), s) is None


def test_closing_into_object_is_contact_fast():
    """Closing at 800 ticks/s, stopped by the cup: contact ~20 ms after it stops (+ his 40 ms slow debounce)."""
    s = [(3000 - 4 * k, 2900 - 4 * k, -800) for k in range(30)]   # closing
    s += [(2880, 2830, 0)] * 30                                    # stopped, goal 50 below (stall lead)
    t = run(wall(), s)
    assert t is not None and 0.15 <= t <= 0.15 + 0.06


def test_squeeze_from_rest_is_contact_after_start_lag():
    """Already resting on the cup, the handle squeezes: the gripper never moves. Contact after 150 ms still."""
    t = run(wall(), [(2600, 2550, 0)] * 60)
    assert t is not None and 0.14 <= t <= 0.2
