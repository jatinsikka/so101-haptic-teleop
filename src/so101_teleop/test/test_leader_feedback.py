"""leader_feedback: which leader joints get pulled, and how far (teleop.feedback_goal)."""

import numpy as np

from so101_teleop.teleop import feedback_goal

DB, STOP = 0.08, 0.25


def test_free_motion_is_limp():
    q = np.zeros(6)
    goal = feedback_goal(q, q + 0.01, np.zeros(6), DB, STOP)  # follower right there
    assert np.isnan(goal).all()


def test_lagging_joint_is_not_pulled():
    goal = feedback_goal(np.zeros(6), np.full(6, 0.3), np.full(6, 1.0), DB, STOP)  # far but still moving
    assert np.isnan(goal).all()


def test_stuck_joint_pulled_toward_follower():
    leader = np.zeros(6)
    follower = np.array([0.3, 0.0, -0.2, 0.0, 0.0, 0.0])  # joints 0 and 2 held back, not moving
    goal = feedback_goal(leader, follower, np.zeros(6), DB, STOP)
    assert np.isclose(goal[0], 0.3 - DB)    # pull = gap beyond the deadband, toward the follower
    assert np.isclose(goal[2], -0.2 + DB)
    assert np.isnan(goal[[1, 3, 4, 5]]).all()


def test_pull_grows_with_how_far_you_push():
    follower = np.zeros(6)
    small = feedback_goal(np.full(6, 0.1), follower, np.zeros(6), DB, STOP)
    big = feedback_goal(np.full(6, 0.4), follower, np.zeros(6), DB, STOP)
    assert abs(big[0] - 0.4) > abs(small[0] - 0.1)  # goal further from the hand = stronger push back


def test_cbf_hold_counts_as_stuck():
    # the CBF holds the follower at a boundary (speed ~0) while the leader keeps going: the leader is pulled back
    leader = np.array([0.0, 0.5, 0.0, 0.0, 0.0, 0.0])
    follower = np.array([0.0, 0.2, 0.0, 0.0, 0.0, 0.0])
    goal = feedback_goal(leader, follower, np.array([0, 0.02, 0, 0, 0, 0]), DB, STOP)
    assert goal[1] < leader[1]
