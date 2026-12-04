"""Short, sensor-timed longitudinal odometry updates during a front-wheel lock."""

from bisect import bisect_left
from collections import deque
from math import isfinite


class BrakingSlip:
    # Wheel 30 Hz, IMU 100 Hz. Allow one wheel period of transport skew at
    # the head of the stream, but never integrate across an IMU outage.
    imu_skew_s = .045
    imu_gap_s = .065
    wheel_gap_s = .12
    unconfirmed_s = .45
    max_duration_s = .70
    rgb_age_s = .20
    max_extra_m = 1.5

    def __init__(self):
        self.accel = deque(maxlen=160)
        self.wheel_speed = self.speed = 0.
        self.extra = 0.
        self.episodes = 0
        self.reset_evidence()

    def reset_evidence(self):
        self.accel.clear()
        self.uncertain_intervals = deque(maxlen=32)
        self.stamp = None
        self.start = None
        self.rgb_stamp = self.rgb_moving = None
        self.forward_accel = None
        self.state = "wheel"
        self.last_end = None
        self.episode_extra = self.entry_speed = 0.

    def pose_uncertain(self, stamp):
        """Test at camera exposure time, which can trail the latest wheel update."""
        if not isfinite(stamp):
            return True
        if self.start is not None and self.start <= stamp:
            return True
        return any(start <= stamp < end for start, end in reversed(self.uncertain_intervals))

    def finish(self, reason, stamp=None):
        if self.start is not None:
            end = self.stamp if stamp is None else stamp
            # A positive recovery can release at its measured time. After a
            # timeout keep an extra camera interval clear of long-term map votes.
            tail = 0. if reason in ("rgb_stationary", "wheel_recovered") else self.rgb_age_s
            self.uncertain_intervals.append((self.start, end+tail))
        self.start = None
        self.state = self.last_end = reason

    @property
    def status(self):
        return dict(active=self.start is not None, start_stamp=self.start, stamp=self.stamp,
                    state=self.state, last_end=self.last_end, wheel_speed_mps=self.wheel_speed,
                    speed_mps=self.speed, forward_accel_mps2=self.forward_accel, episodes=self.episodes,
                    extra_distance_m=self.extra, episode_extra_m=self.episode_extra,
                    imu_stamp=self.accel[-1][0] if self.accel else None,
                    rgb_stamp=self.rgb_stamp, rgb_moving=self.rgb_moving)

    def add_accel(self, stamp, forward):
        if self.accel and stamp <= self.accel[-1][0]:
            return
        if self.accel and stamp - self.accel[-1][0] > self.imu_gap_s:
            self.accel.clear()
            if self.start is not None:
                self.finish("imu_gap", stamp)
        if forward is None:
            self.accel.clear()
            if self.start is not None:
                self.finish("invalid_imu", stamp)
        else:
            self.accel.append((stamp, forward))
        self.forward_accel = forward

    def add_rgb(self, end, moving, *, start_stamp):
        if (self.start is None or type(moving) is not bool or not isfinite(start_stamp)
                or not isfinite(end) or not self.start <= start_stamp < end
                or end > self.start + self.max_duration_s or end > self.stamp + self.imu_skew_s
                or end < self.stamp - self.rgb_age_s
                or (self.rgb_stamp is not None and end <= self.rgb_stamp)):
            return False
        self.rgb_stamp, self.rgb_moving = end, moving
        if not moving and end <= self.stamp:
            self.finish("rgb_stationary", end)
        return True

    def _accel_at(self, stamp):
        if not self.accel:
            return None
        i = bisect_left(self.accel, stamp, key=lambda sample: sample[0])
        if i == 0:
            t, a = self.accel[0]
            return a if t == stamp else None
        if i == len(self.accel):
            t, a = self.accel[-1]
            return a if stamp-t <= self.imu_skew_s else None
        t0, a0 = self.accel[i-1]
        t1, a1 = self.accel[i]
        return a0 + (a1-a0)*(stamp-t0)/(t1-t0)

    def _delta_velocity(self, start, end):
        if start == end:
            return 0.
        first, last = self._accel_at(start), self._accel_at(end)
        if first is None or last is None:
            return None
        time, acceleration = start, first
        delta = 0.
        for t, a in self.accel:
            if start < t < end:
                delta += (t-time)*.5*(a+acceleration)
                time, acceleration = t, a
        return delta + (end-time)*.5*(acceleration+last)

    def update(self, previous, current, wheel_ds, *, aligned):
        """Return corrected travel and terminal speed for this interval, or None for wheel odometry."""
        primed = self.stamp is not None
        self.stamp = current.stamp
        self.speed = self.wheel_speed = current.speed
        if previous is None or not primed:
            return None
        dt = current.stamp - previous.stamp
        if not aligned or dt > self.wheel_gap_s or current.speed < -.05 or wheel_ds < -1.e-4:
            if self.start is not None:
                self.finish("wheel_gap_or_reverse" if aligned else "missing_heading")
            return None
        if self.start is None:
            self.state = "wheel"
            # Only investigate abrupt forward wheel-speed loss, never launch
            # a prediction from a stopped vehicle or an issued speed command.
            if previous.speed < 1. or previous.speed-current.speed < max(.8, 8.*dt) or current.speed > .65*previous.speed:
                return None
            delta = self._delta_velocity(previous.stamp, current.stamp)
            if delta is None or previous.speed+delta-current.speed < .65:
                return None
            self.start = previous.stamp
            self.entry_speed = previous.speed
            self.episode_extra = 0.
            self.rgb_stamp = self.rgb_moving = None
            self.episodes += 1
        age = current.stamp-self.start
        rgb_recent = self.rgb_stamp is not None and 0. <= current.stamp-self.rgb_stamp <= self.rgb_age_s
        if rgb_recent and not self.rgb_moving:
            self.finish("rgb_stationary")
            return None
        if age > self.max_duration_s or (age > self.unconfirmed_s and not rgb_recent):
            self.finish("time_limit")
            return None
        # Re-evaluate the short velocity integral when the next IMU samples
        # arrive. Previously emitted distances are never integrated again.
        before = self._delta_velocity(self.start, previous.stamp)
        step = self._delta_velocity(previous.stamp, current.stamp)
        if before is None or step is None:
            self.finish("imu_gap")
            return None
        v0 = max(0., min(self.entry_speed, self.entry_speed+before))
        v1 = max(0., min(self.entry_speed, self.entry_speed+before+step))
        if v1 <= max(0., current.speed)+.12:
            self.finish("wheel_recovered")
            return None
        if step/dt > -.25 and not rgb_recent:
            # Constant specific force at rest also looks like coasting.
            # Await a fresh visual motion witness before advancing here.
            self.state = "awaiting_rgb"
            return None
        travel = max(wheel_ds, .5*(v0+v1)*dt)
        extra = travel-wheel_ds
        if self.episode_extra + extra > self.max_extra_m:
            self.finish("distance_limit")
            return None
        self.extra += extra
        self.episode_extra += extra
        self.speed = v1
        self.state = "rgb_motion" if rgb_recent else "imu_braking"
        return travel, v1
