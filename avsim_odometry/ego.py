"""Interpolate sensor samples into the timestamp and start frame of the image."""

from bisect import bisect_left
from collections import deque
from math import atan2, cos, hypot, isfinite, sin, sqrt
from statistics import median

from .contracts import EgoState
from .wheel_slip import BrakingSlip


def wrap(angle):
    return atan2(sin(angle), cos(angle))


def quaternion_yaw(x, y, z, w):
    norm = x * x + y * y + z * z + w * w
    if not isfinite(norm) or norm < 1e-12:
        raise ValueError("invalid orientation quaternion")
    return atan2(2.0 * (w * z + x * y), norm - 2.0 * (y * y + z * z))


def sample_at(samples, stamp, tolerance, blend):
    if not samples:
        return None
    index = bisect_left(samples, stamp, key=lambda sample: sample[0])
    if index == 0 or index == len(samples):
        nearest = samples[0] if index == 0 else samples[-1]
        return nearest[1] if abs(stamp - nearest[0]) <= tolerance else None
    before, after = samples[index - 1], samples[index]
    earlier, later = stamp - before[0], after[0] - stamp
    if max(earlier, later) <= tolerance:
        return blend(before[1], after[1], earlier / (earlier + later))
    nearest = before if earlier <= later else after
    return nearest[1] if min(earlier, later) <= tolerance else None


def blend_odom(first, second, weight):
    return (
        first.x + weight * (second.x - first.x),
        first.y + weight * (second.y - first.y),
        wrap(first.yaw + weight * wrap(second.yaw - first.yaw)),
        first.speed + weight * (second.speed - first.speed),
    )


def odom_values(ego):
    return (ego.x, ego.y, ego.yaw, ego.speed)


def level_imu(x, y, z, w, acceleration, angular_velocity):
    """Rotate body specific force and angular velocity to the horizontal frame."""
    ax, ay, az = acceleration
    world_x = (1. - 2.*(y*y+z*z))*ax + 2.*(x*y-w*z)*ay + 2.*(x*z+w*y)*az
    world_y = 2.*(x*y+w*z)*ax + (1. - 2.*(x*x+z*z))*ay + 2.*(y*z-w*x)*az
    zx, zy, zz = 2.*(x*z-w*y), 2.*(y*z+w*x), 1.-2.*(x*x+y*y)
    yaw_rate = zx*angular_velocity[0] + zy*angular_velocity[1] + zz*angular_velocity[2]
    return world_x, world_y, zx*ax+zy*ay+zz*az, yaw_rate


class EgoBuffer:
    def __init__(self, tolerance=0.095, imu_weight=0.7, *, rear_to_body_m=0.,
                 integrate_with_imu=False, braking_slip=False):
        if tolerance <= 0 or not 0.0 <= imu_weight <= 1.0:
            raise ValueError("invalid ego alignment settings")
        self.tolerance = float(tolerance)
        self.imu_weight = float(imu_weight)
        if not isfinite(rear_to_body_m) or rear_to_body_m < 0:
            raise ValueError("Invalid wheel-odometry lever arm")
        self.rear_to_body = rear_to_body_m
        self.integrate_with_imu = bool(integrate_with_imu)
        if braking_slip and not integrate_with_imu:
            raise ValueError("Braking slip correction requires IMU-aligned wheel integration")
        self._slip = BrakingSlip() if braking_slip else None
        self.start_yaw = None
        self._odom = deque(maxlen=180)
        self._imu = deque(maxlen=400)
        self._imu_offset = None
        self._raw_last_odom = None
        self._fused_x = 0.0
        self._fused_y = 0.0
        self.progress_m = 0.0

    @property
    def latest_stamp(self):
        return self._odom[-1][0] if self._odom else None

    def _imu_at(self, stamp):
        return sample_at(
            tuple(self._imu), stamp, self.tolerance,
            lambda first, second, w: wrap(first + w * wrap(second - first)),
        )

    @property
    def slip_status(self):
        return self._slip.status if self._slip is not None else {"active": False, "state": "disabled"}

    def add_slip_rgb(self, end_stamp, moving, *, start_stamp):
        return self._slip is not None and self._slip.add_rgb(end_stamp, moving, start_stamp=start_stamp)

    def braking_pose_uncertain(self, stamp):
        return self._slip is not None and self._slip.pose_uncertain(stamp)

    def reset_slip(self):
        if self._slip is not None:
            self._slip.reset_evidence()

    def add_odom(self, sample):
        """Report a new simulation epoch when the odometry frame jumps."""
        reset = False
        progress = 0.
        previous = self._raw_last_odom if self.integrate_with_imu else (self._odom[-1][1] if self._odom else None)
        if previous is not None:
            dt = sample.stamp - previous.stamp
            dx, dy = sample.x - previous.x, sample.y - previous.y
            distance = hypot(dx, dy)
            reset = dt < -0.5 or (dt > 0 and distance > max(2.5, 15.0 * dt))
            if reset:
                self._odom.clear()
                self._imu.clear()
                self._imu_offset = None
                self._raw_last_odom = None
                self._fused_x = 0.0
                self._fused_y = 0.0
                self.progress_m = 0.0
                if self._slip is not None:
                    self._slip = BrakingSlip()
                previous = None
            elif dt <= 0:
                return False
            elif sample.speed > 0.05:
                progress = distance
        if previous is None:
            self.start_yaw = sample.yaw
            self._fused_x = sample.x
            self._fused_y = sample.y
            if self.integrate_with_imu:
                imu_yaw = self._imu_at(sample.stamp)
                if imu_yaw is not None:
                    self._imu_offset = wrap(sample.yaw - imu_yaw)
            stored = sample
            if self._slip is not None:
                self._slip.update(None, sample, 0., aligned=False)
        elif self.integrate_with_imu:
            dx, dy = sample.x - previous.x, sample.y - previous.y
            distance = hypot(dx, dy)
            forward = dx * cos(previous.yaw) + dy * sin(previous.yaw)
            signed_ds = (distance if forward >= 0.0 else -distance) if distance >= 1e-6 else 0.0
            imu_end = self._imu_at(sample.stamp)
            imu_mid = self._imu_at(0.5 * (previous.stamp + sample.stamp))
            if imu_end is not None:
                if self._imu_offset is None:
                    self._imu_offset = wrap(sample.yaw - imu_end)
                aligned_end = wrap(imu_end + self._imu_offset)
                aligned_mid = wrap((imu_mid if imu_mid is not None else imu_end) + self._imu_offset)
            else:
                aligned_end = sample.yaw
                aligned_mid = wrap(previous.yaw + 0.5 * wrap(sample.yaw - previous.yaw))
            speed = sample.speed
            if self._slip is not None:
                correction = self._slip.update(previous, sample, signed_ds, aligned=imu_end is not None)
                if correction is not None:
                    signed_ds, speed = correction
                    progress = max(0., signed_ds)
            self._fused_x += signed_ds * cos(aligned_mid)
            self._fused_y += signed_ds * sin(aligned_mid)
            stored = EgoState(sample.stamp, self._fused_x, self._fused_y, aligned_end, speed)
        else:
            stored = sample
        self._raw_last_odom = sample
        self.progress_m += progress
        self._odom.append((sample.stamp, stored))
        return reset

    def add_imu(self, stamp, yaw, *, attitude=None, acceleration=None, angular_velocity=None):
        if not isfinite(stamp) or not isfinite(yaw):
            return
        if self._imu and stamp <= self._imu[-1][0]:
            if stamp < self._imu[-1][0]-.5:
                self.reset_slip()
            return
        self._imu.append((stamp, yaw))
        if self._slip is None:
            return
        forward = None
        if (attitude is not None and acceleration is not None and angular_velocity is not None
                and all(isfinite(v) for v in (*attitude, *acceleration, *angular_velocity))):
            norm = sqrt(sum(v*v for v in attitude))
            if norm > 1.e-6:
                ax, ay, az, yaw_rate = level_imu(*(v/norm for v in attitude), acceleration, angular_velocity)
                candidate = ax*cos(yaw) + ay*sin(yaw) + self.rear_to_body*yaw_rate**2
                if 2. < az < 22. and abs(candidate) < 30.:
                    forward = candidate
        self._slip.add_accel(stamp, forward)

    def odom_at(self, stamp):
        """Align wheel odometry to the image without requiring an IMU sample."""
        sample = sample_at(tuple(self._odom), stamp, self.tolerance, blend_odom)
        if sample is None:
            return None
        values = odom_values(sample) if isinstance(sample, EgoState) else sample
        return EgoState(stamp, *values)

    def at(self, stamp):
        odom = self.odom_at(stamp)
        imu = sample_at(
            tuple(self._imu), stamp, self.tolerance,
            lambda first, second, w: wrap(first + w * wrap(second - first)),
        )
        if odom is None or imu is None:
            return None
        x, y, yaw, speed = odom_values(odom)
        if self._imu_offset is None:
            self._imu_offset = wrap(yaw - imu)
        aligned = wrap(imu + self._imu_offset)
        heading = wrap(yaw + self.imu_weight * wrap(aligned - yaw))
        if self.rear_to_body:
            # The reported wheel displacement follows the bicycle's rear axle.
            # Express the camera/body centre in the same start-body odometry frame.
            x += self.rear_to_body*(cos(heading)-cos(self.start_yaw))
            y += self.rear_to_body*(sin(heading)-sin(self.start_yaw))
        return EgoState(stamp,x,y,heading,speed)


class VisualEgoBuffer(EgoBuffer):
    """Interpolate the metric body pose produced by the RGB rig."""

    def __init__(self, tolerance):
        super().__init__(tolerance, imu_weight=0.)

    at = EgoBuffer.odom_at


class ImuEgoBuffer:
    """Estimate planar rear-axle travel from the simulator's absolute IMU pose and acceleration."""

    physical_period_s = .01

    def __init__(self, tolerance, rear_to_body_m, *, settle_s=.40):
        self.tolerance = tolerance
        self.rear_to_body = rear_to_body_m
        self.settle_s = settle_s
        self.reset()

    def reset(self):
        self._samples = deque(maxlen=400)
        self._last = None
        self._heading_zero = None
        self._bias_samples = []
        self._bias_since = None
        self._bias = None
        self._lost = False
        self._still_since = None
        self.zero_velocity_updates = 0
        self._rear_x = self._rear_y = self._speed = self.progress_m = 0.

    @property
    def latest_stamp(self):
        return self._samples[-1][0] if self._samples and not self._lost else None

    def add_sample(self, stamp, attitude, acceleration, angular_velocity, *, braking=False):
        values = (*attitude, *acceleration, *angular_velocity)
        if stamp <= 0. or not all(isfinite(v) for v in (stamp, *values)):
            return False
        norm = sqrt(sum(v * v for v in attitude))
        if norm < 1.e-6:
            return False
        x, y, z, w = (v / norm for v in attitude)
        yaw = quaternion_yaw(x, y, z, w)
        # Rotate specific force to the level world frame. Gravity contributes
        # only to the discarded vertical component.
        world_x, world_y, _, yaw_rate = level_imu(x, y, z, w, acceleration, angular_velocity)
        # The body-centre forward acceleration includes centripetal motion
        # about the rear axle, which is removed before integrating its speed.
        forward = world_x * cos(yaw) + world_y * sin(yaw) + self.rear_to_body * yaw_rate**2
        reset = self._last is not None and stamp < self._last[0] - .50
        if reset:
            self.reset()
        prev = self._last
        if prev is not None:
            gap = stamp - prev[0]
            if gap < 0.:
                return False
            if gap > .20 and self._bias is not None:
                self._lost = True
        self._last = stamp, yaw, forward
        if self._lost:
            return reset
        if self._bias is None:
            if abs(forward) > .18 or abs(yaw_rate) > .06:
                self._bias_since = None
                self._bias_samples.clear()
                return reset
            if self._bias_since is None:
                self._bias_since = stamp
            self._bias_samples.append(forward)
            if stamp - self._bias_since < self.settle_s:
                return reset
            self._bias = median(self._bias_samples)
            self._heading_zero = yaw
        else:
            # Unity emits one IMU sample per fixed physics step. Transport
            # stamps may be quantized or shared by distinct physics samples.
            dt = self.physical_period_s
            integrated = max(0., self._speed + (.5 * (prev[2] + forward) - self._bias) * dt)
            if braking and hypot(world_x, world_y) < .04 and abs(yaw_rate) < .015:
                if self._still_since is None:
                    self._still_since = stamp
                elif stamp - self._still_since >= .30:
                    if integrated > 1.e-6:
                        self.zero_velocity_updates += 1
                    integrated = 0.
            else:
                self._still_since = None
            travel = .5 * (integrated + self._speed) * dt
            middle = prev[1] + .5 * wrap(yaw - prev[1]) - self._heading_zero
            self._rear_x += travel * cos(middle)
            self._rear_y += travel * sin(middle)
            self.progress_m += travel
            self._speed = integrated
        heading = wrap(yaw - self._heading_zero)
        body_x = self._rear_x + self.rear_to_body * (cos(heading) - 1.)
        body_y = self._rear_y + self.rear_to_body * sin(heading)
        state = (stamp, EgoState(stamp, body_x, body_y, heading, self._speed))
        if self._samples and self._samples[-1][0] == stamp:
            self._samples[-1] = state
        else:
            self._samples.append(state)
        return reset

    def at(self, stamp):
        if stamp is None or self._lost:
            return None
        sample = sample_at(tuple(self._samples), stamp, self.tolerance, blend_odom)
        if sample is None:
            return None
        values = odom_values(sample) if isinstance(sample, EgoState) else sample
        return EgoState(stamp, *values)


class WheelImuOdometry:
    """Integrate wheel displacement along the IMU heading in the start frame."""

    def __init__(self, tolerance=0.095):
        self.alignment = EgoBuffer(tolerance, imu_weight=1.0)
        self.previous_wheel = None
        self.pose = None

    def update(self, wheel):
        if self.alignment.add_odom(wheel):
            self.previous_wheel = self.pose = None
        if self.pose is not None and wheel.stamp <= self.pose.stamp:
            return None
        aligned = self.alignment.at(wheel.stamp)
        if aligned is None:
            return None
        previous = self.previous_wheel
        if previous is not None:
            wheel_mid = previous.yaw + wrap(wheel.yaw - previous.yaw) / 2
            imu_mid = self.pose.yaw + wrap(aligned.yaw - self.pose.yaw) / 2
            c, s = cos(imu_mid - wheel_mid), sin(imu_mid - wheel_mid)
            dx, dy = wheel.x - previous.x, wheel.y - previous.y
            aligned = EgoState(wheel.stamp, self.pose.x + c * dx - s * dy,
                               self.pose.y + s * dx + c * dy, aligned.yaw, wheel.speed)
        self.previous_wheel, self.pose = wheel, aligned
        return aligned


class CourseGuide:
    """Approximate route cues from the public guide, using only odom progress.

    The cue informs a visually observed lane choice. It is never a steering
    command or a source of mission state.
    """

    def __init__(self, config):
        direction = config.get("direction", "straight")
        if direction not in {"straight", "left", "right", "course"}:
            raise ValueError("route direction must be straight, left, right, or course")
        self.direction = direction
        self.cues = tuple((float(x), turn) for x, turn in config.get("cues", []))
        self.approach = float(config.get("approach_m", 15.0))
        self.leave = float(config.get("leave_m", 12.0))
        self.finish_progress = config.get("finish_progress_m")
        self.finish_xy = config.get("finish_xy_in_odom")
        self.finish_radius = float(config.get("finish_radius_m", 5.0))

    def at(self, progress_m, ego):
        if self.direction != "course":
            return self.direction, False
        turn = "straight"
        for distance, cue in self.cues:
            if distance - self.approach <= progress_m <= distance + self.leave:
                turn = cue
                break
        arrived = bool(
            self.finish_progress is not None and self.finish_xy is not None
            and progress_m >= float(self.finish_progress)
            and hypot(ego.x - self.finish_xy[0], ego.y - self.finish_xy[1]) <= self.finish_radius
        )
        return turn, arrived
