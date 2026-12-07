"""hapkit_bridge with a fake Hapkit: mapping, contact wall on a stalled grasp, release, C1-C3 off,
proportional grip (lead follows the squeeze d), feedback switching. + trial_logger's grip summary."""

import numpy as np
import pytest
import rclpy

import so101_teleop.hapkit_bridge as hb
from so101_teleop.arm import TICKS_PER_RAD


class FakeSerial:
    def __init__(self, *a, **k):
        self.inbox = b""
        self.sent = []

    @property
    def in_waiting(self):
        return len(self.inbox)

    def read(self, n):
        out, self.inbox = self.inbox[:n], self.inbox[n:]
        return out

    def write(self, data):
        self.sent.append(data.decode())

    def flush(self):
        pass

    def close(self):
        pass


@pytest.fixture
def bridge(monkeypatch):
    monkeypatch.setattr(hb.serial, "Serial", FakeSerial)
    rclpy.init()
    node = hb.HapkitBridge()
    node.ser.inbox = b"# hapkit_gripper m4.1\r\nP 0.00\r\n"
    node.read()
    yield node
    node.destroy_node()
    rclpy.shutdown()


def handle(node, xh):
    node.ser.inbox += f"P {xh:.2f}\r\n".encode()
    node.read()


def test_mapping_round_trip(bridge):
    for xh in (0.0, 3.1, 6.0, 10.0, 15.57):
        rad = bridge.closed + bridge.opening(xh) * (bridge.open - bridge.closed)
        back = bridge.to_handle(hb.ticks(rad))
        if xh >= bridge.dead * bridge.span:  # inside the closed zone every xh maps to "closed"
            assert back == pytest.approx(xh, abs=0.01)
    assert bridge.opening(0.0) == 0.0 and bridge.opening(15.57) == pytest.approx(1.0)


def grasp(node, condition=0):
    """Handle closes from fully open; the gripper stops on an object at 0.6 rad. Teleop's goal stays within
    the bridge's grip lead of the gripper (as teleop does). Returns the commands sent to the Hapkit."""
    node.condition = condition
    pos, t0 = 1.5, hb.time.monotonic()
    for k in range(80):  # 0.8 s at 100 Hz, on the node's clock (fresh stamps)
        t = t0 + k * 0.01
        xh = max(0.0, 15.57 - 40.0 * (t - t0))  # handle closing at 40 cm/s
        handle(node, xh)
        target = node.closed + node.opening(xh) * (node.open - node.closed)
        new = max(0.6, max(target, pos - 0.04))  # gripper closes at 4 rad/s, blocked at 0.6
        speed = (new - pos) / 0.01
        pos = new
        node.grip = (pos, speed, t)
        lead = node.lead / TICKS_PER_RAD
        node.goal = (float(np.clip(target, pos - lead, pos + lead)), t)
        node.contact(t)
    return node.ser.sent


def test_wall_on_stalled_grasp_then_release(bridge):
    sent = grasp(bridge)
    walls = [float(c.split()[1]) for c in sent if c.startswith("W ")]
    assert bridge.wall.in_contact and walls
    x_c = bridge.wall.x_c
    assert x_c == pytest.approx(bridge.to_handle(hb.ticks(0.6)), abs=0.3)  # wall where the object stopped it
    assert walls[0] <= x_c and walls == sorted(walls)  # starts at the handle, slides up to it (no kick)
    assert any(c.startswith("I ") for c in sent)                            # surface: tap on impact

    handle(bridge, x_c + 1.0)  # open the handle past the wall
    bridge.contact(bridge.grip[2] + 0.01)
    assert not bridge.wall.in_contact and sent[-1] == "R\n"


def test_no_wall_in_c1_to_c3(bridge):
    for c in (1, 2, 3):
        bridge.ser.sent.clear()
        bridge.wall.stop()
        sent = grasp(bridge, condition=c)
        assert not any(s.startswith("W ") for s in sent)


def test_c1_to_c3_win_over_feedback_on(bridge):
    bridge.feedback = "on"  # the usual launch: grip_feedback:=on
    for c in (1, 2, 3):
        bridge.ser.sent.clear()
        bridge.wall.stop()
        sent = grasp(bridge, condition=c)
        assert not any(s.startswith(("W ", "I ")) for s in sent)
    bridge.ser.sent.clear()
    bridge.wall.stop()
    assert any(s.startswith("W ") for s in grasp(bridge, condition=4))


def test_tap_shape_sent_once(bridge):
    sent = grasp(bridge)
    assert [s for s in sent if s.startswith("C ")] == ["C 20.0 0.250\n"]


def test_wall_drops_when_not_engaged(bridge):
    grasp(bridge)
    assert bridge.wall.in_contact
    t = bridge.goal[1] + 1.0  # teleop stopped sending (button released): goal 1 s old
    bridge.grip = (bridge.grip[0], 0.0, t)
    bridge.contact(t)
    assert not bridge.wall.in_contact and bridge.ser.sent[-1] == "R\n"


def hold_at(node, xh, t):
    """Handle held at xh at time t; the gripper stays stalled on the object."""
    handle(node, xh)
    pos = node.grip[0]
    lead = node.lead / TICKS_PER_RAD
    node.grip = (pos, 0.0, t)
    node.goal = (pos - lead, t)
    node.contact(t)


def test_proportional_lead_follows_squeeze(bridge):
    grasp(bridge)
    x_c, t = bridge.wall.x_c, bridge.wall.contact_time + 5.0  # wall has landed on x_c by now
    hold_at(bridge, x_c, t)
    assert bridge.d == pytest.approx(0.0, abs=0.02) and bridge.lead == pytest.approx(50, abs=2)
    hold_at(bridge, x_c - 1.0, t + 0.01)
    assert bridge.d == pytest.approx(1.0, abs=0.02) and bridge.lead == pytest.approx(125, abs=2)
    hold_at(bridge, x_c - 3.0, t + 0.02)
    assert bridge.lead == 200  # capped
    assert bridge.wall.in_contact
    k = float([c for c in bridge.ser.sent if c.startswith("W ")][-1].split()[2])
    assert k == 150  # handle force = k * d: proportional to the same d


def test_no_feedback_same_grip_no_motor(bridge):
    sent = grasp(bridge, condition=2)
    assert bridge.wall.in_contact                   # contact still tracked
    assert not any(c[:1] in "WI" for c in sent)     # but the motor never gets a wall or a tap
    hold_at(bridge, bridge.wall.x_c - 1.0, bridge.wall.contact_time + 5.0)
    assert bridge.lead == pytest.approx(125, abs=2)  # same grip law as C4


def test_feedback_switch_mid_grasp(bridge):
    grasp(bridge, condition=4)
    t = bridge.wall.contact_time + 5.0
    bridge.condition = 3                             # F3 pressed while holding
    hold_at(bridge, bridge.wall.x_c - 1.0, t)
    assert bridge.ser.sent[-1] == "R\n" and bridge.wall.in_contact
    n = len(bridge.ser.sent)
    hold_at(bridge, bridge.wall.x_c - 1.0, t + 0.05)
    assert len(bridge.ser.sent) == n                 # silent while off
    bridge.condition = 4
    hold_at(bridge, bridge.wall.x_c - 1.0, t + 0.10)
    assert bridge.ser.sent[-1].startswith("W ")      # wall back


def test_fixed_mode_keeps_lead(monkeypatch):
    monkeypatch.setattr(hb.serial, "Serial", FakeSerial)
    rclpy.init(args=["--ros-args", "-p", "grip_mode:=fixed"])
    node = hb.HapkitBridge()
    try:
        node.ser.inbox = b"# hapkit_gripper m4.1\r\nP 0.00\r\n"
        node.read()
        grasp(node)
        hold_at(node, node.wall.x_c - 2.0, node.wall.contact_time + 5.0)
        assert node.lead == 50
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_logger_grip_summary():
    from so101_teleop.trial_logger import G, grip_summary
    rows = []
    for k in range(200):  # 2 s at 100 Hz: contact from 0.5-1.0 s and 1.5-2.0 s, squeeze up to 1.2 cm
        t = k * 0.01
        contact = 0.5 <= t < 1.0 or t >= 1.5
        row = [t] + [0.0] * 10 + [0.0] * 6 + [0.0] * 5 + [0.3 if contact else 0.05]
        row += [5.0, 1.2 * contact * (t % 0.5) / 0.5, 50.0, float(contact), 1.0]
        assert len(row) == G + 5
        rows.append(row)
    g = grip_summary(rows, 0.01)
    assert g["grasp_time_s"] == 0.5 and g["grip_contacts"] == 2
    assert g["grip_contact_s"] == pytest.approx(1.0, abs=0.02)
    assert g["max_grip_d_cm"] == pytest.approx(1.2, abs=0.03)
    assert g["mean_grip_load_contact"] == pytest.approx(0.3)
    assert grip_summary([[0.0] * 11 + [0.0] * 12 + [float("nan")] * 5], 0.01)["grip_contacts"] == ""
