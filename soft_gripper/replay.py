"""Replay the sensor-side decision from the gripper on a sequence of five ADC channels."""
from .filters import KalmanFilter


def grip_state(pressure, flex, failed_checks):
    """Apply the lab controller's strict thresholds to already filtered values."""
    if len(pressure) != 4:
        raise ValueError("Expected four pressure readings in top, bottom, left, right order.")
    if failed_checks >= 60:
        return "timeout"
    if any(value > 4 for value in pressure) or flex > 130:
        return "contact"
    return "closing"


def replay(samples):
    """Start a fresh filter on each channel and stop on contact or controller timeout.

    Values are ADC units. The final axis is the flex sensor (original channel 7).
    A row represents one closing-loop check; elapsed wall time is not simulated.
    """
    filters = [KalmanFilter(1e-5, 0.1**2, 1.0) for _ in range(5)]
    for failed_checks, row in enumerate(samples):
        if len(row) != len(filters):
            raise ValueError("Each sample must contain four pressures and one flex reading.")
        values = [filter_.apply(value) for filter_, value in zip(filters, row, strict=True)]
        state = grip_state(values[:4], values[4], failed_checks)
        yield state, tuple(values)
        if state != "closing":
            break
