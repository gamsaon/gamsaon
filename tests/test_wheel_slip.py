from math import cos, pi, sin

import pytest

from avsim_odometry.contracts import EgoState
from avsim_odometry.ego import EgoBuffer


def estimator(enabled=True):
    return EgoBuffer(.095, 1., integrate_with_imu=True, braking_slip=enabled)


def imu(buf, stamp, forward, pitch=-.083):
    # INS gives specific force in body coordinates; convert a known level
    # acceleration plus gravity into that measurement on a slope.
    q = (0., sin(pitch/2), 0., cos(pitch/2))
    specific = (forward*cos(pitch)-9.81*sin(pitch), 0., forward*sin(pitch)+9.81*cos(pitch))
    buf.add_imu(stamp, 0., attitude=q, acceleration=specific, angular_velocity=(0., 0., 0.))


def start(buf, speed=4., heading=0.):
    imu(buf, 10., 0.)
    buf.add_odom(EgoState(10., 0., 0., heading, speed))


def lock(buf, step, accel, *, wheel=0., x=0., heading=0.):
    # Four timestamped IMU readings per wheel message.
    for i in range(4*step-3, 4*step+1):
        imu(buf, 10.+i*.01, accel)
    stamp = 10.+step*.04
    buf.add_odom(EgoState(stamp, x, 0., heading, wheel))
    return buf.at(stamp)


def test_downhill_braking_integrates_single_missing_distance_in_imu_heading():
    buf = estimator()
    heading = pi/2
    start(buf, heading=heading)
    path = [lock(buf, i, -10., heading=heading) for i in range(1, 11)]
    # True braking from 4 m/s at 10 m/s² takes 0.4 s and covers 0.80 m.
    assert path[0].speed == pytest.approx(3.65)
    assert path[-1].speed == 0.
    assert path[-1].y == pytest.approx(.8, abs=.025)
    assert path[-1].x == pytest.approx(0., abs=1e-10)
    assert buf.progress_m == pytest.approx(path[-1].y)
    assert buf.slip_status["extra_distance_m"] == pytest.approx(buf.progress_m)
    assert not buf.slip_status["active"]
    for i in range(11, 45):
        assert lock(buf, i, 0., heading=heading).y == pytest.approx(path[-1].y)


def test_gravity_or_rgb_alone_cannot_start_travel_and_stationary_veto_closes_episode():
    buf = estimator()
    start(buf)
    for step in range(1, 5):
        pose = lock(buf, step, 0.)
        assert pose.x == pose.speed == buf.progress_m == 0.
    assert buf.slip_status["state"] == "awaiting_rgb"
    assert not buf.add_slip_rgb(10.16, True, start_stamp=9.99)  # predates brake
    assert not buf.add_slip_rgb(10.30, True, start_stamp=10.04)  # too far in future
    assert buf.add_slip_rgb(10.16, True, start_stamp=10.04)
    assert lock(buf, 5, 0.).x == pytest.approx(.16)  # only one new wheel interval
    assert not buf.add_slip_rgb(10.15, True, start_stamp=10.02)  # out of order
    assert buf.add_slip_rgb(10.20, False, start_stamp=10.16)
    assert not buf.add_slip_rgb(10.20, True, start_stamp=10.16)
    assert lock(buf, 6, 0.).speed == 0.
    assert buf.progress_m == pytest.approx(.16)


def test_causal_visual_feedback_expiry_and_duplicate_odometry():
    buf = estimator()
    start(buf)
    for i in range(1, 4):
        lock(buf, i, 0.)
    # A camera callback can arrive first. Use only once wheel time catches up.
    assert buf.add_slip_rgb(10.163, True, start_stamp=10.02)
    assert lock(buf, 4, 0.).x == 0.
    buf.add_odom(EgoState(10.16, .7, 0., 0., 2.))
    buf.add_odom(EgoState(10.15, .7, 0., 0., 2.))
    assert lock(buf, 5, 0.).x == pytest.approx(.16)
    for i in range(6, 20):
        lock(buf, i, 0.)
    assert 0. < buf.progress_m < .9
    assert not buf.slip_status["active"]
    assert not buf.add_slip_rgb(10.60, True, start_stamp=10.45)


def test_wheel_and_imu_agreeing_hard_stop_and_uninterrupted_normal_grade():
    buf = estimator()
    start(buf, speed=1.)
    for step in range(1, 7):
        pose = lock(buf, step, 0., wheel=1., x=.04*step)
        assert pose.speed == 1.
        assert pose.x == pytest.approx(.04*step)
    # IMU supplies an abrupt physical stop to match the wheel: no slip bridge.
    pose = lock(buf, 7, -25., wheel=0., x=.26)
    assert pose.x == pytest.approx(.26)
    assert pose.speed == 0. and buf.slip_status["episodes"] == 0
    assert buf.slip_status["extra_distance_m"] == 0.


@pytest.mark.parametrize("fault", ["wheel_gap", "imu_gap", "camera_reset", "reverse", "invalid_imu"])
def test_missing_or_inapplicable_evidence_closes_active_correction(fault):
    buf = estimator()
    start(buf)
    previous = lock(buf, 1, -4.)
    assert buf.slip_status["active"]
    if fault == "camera_reset":
        buf.reset_slip()
    elif fault == "invalid_imu":
        buf.add_imu(10.045, 0., attitude=(0., 0., 0., 1.),
                    acceleration=(0., 0., 0.), angular_velocity=(0., 0., 0.))
    if fault == "wheel_gap":
        for i in range(5, 33):
            imu(buf, 10.+.01*i, -4.)
        stamp = 10.32
    elif fault == "imu_gap":
        stamp = 10.12
        imu(buf, stamp, -4.)
    else:
        stamp = 10.08
        for i in range(5, 9):
            imu(buf, 10.+.01*i, -4.)
    reverse = fault == "reverse"
    buf.add_odom(EgoState(stamp, -.03 if reverse else 0., 0., 0., -.75 if reverse else 0.))
    assert not buf.slip_status["active"]
    assert buf.odom_at(stamp).speed == (-.75 if reverse else 0.)
    assert buf.progress_m == pytest.approx(previous.x)


def test_disabled_estimator_preserves_wheel_distance_and_speed():
    buf = estimator(enabled=False)
    start(buf)
    assert lock(buf, 1, -4.).x == buf.progress_m == 0.
    assert buf.slip_status["state"] == "disabled"


@pytest.mark.parametrize(("speed", "limit"), [(2., "time_limit"), (8., "distance_limit")])
def test_repeated_visual_motion_cannot_extend_inertial_dead_reckoning_indefinitely(speed, limit):
    buf = estimator()
    start(buf, speed=speed)
    for step in range(1, 28):
        pose = lock(buf, step, -.4)
        if step >= 3 and buf.slip_status["active"]:
            buf.add_slip_rgb(pose.stamp, True, start_stamp=pose.stamp-.08)
    assert buf.slip_status["last_end"] == limit
    assert 0. < buf.progress_m <= 1.5
    assert pose.speed == 0.
    assert buf.add_odom(EgoState(5., 2., 1., 0., 0.))
    assert buf.progress_m == buf.slip_status["extra_distance_m"] == 0.
    assert not buf.add_slip_rgb(10.9, True, start_stamp=10.7)


def test_map_pose_uncertainty_uses_exposure_time_and_stops_after_recovery_or_epoch_change():
    buf = estimator()
    start(buf)
    assert not buf.braking_pose_uncertain(9.98)
    lock(buf, 1, -.5)
    assert buf.braking_pose_uncertain(10.02)
    assert not buf.braking_pose_uncertain(9.98)
    lock(buf, 2, -.5)
    assert buf.add_slip_rgb(10.07, False, start_stamp=10.01)
    assert buf.braking_pose_uncertain(10.02)
    assert not buf.braking_pose_uncertain(10.075)
    buf.reset_slip()
    assert not buf.braking_pose_uncertain(10.02)
    assert not estimator(False).braking_pose_uncertain(10.02)
