import math
from collections.abc import Iterable


PX4_HORIZONTAL_POSITION_GAIN = .95


def _point3(values: Iterable[float], name: str) -> tuple[float, float, float]:
    point = tuple(float(value) for value in values)
    if len(point) != 3:
        raise ValueError(f"{name} must contain exactly three coordinates")
    if not all(math.isfinite(value) for value in point):
        raise ValueError(f"{name} coordinates must be finite")
    return point


def limited_position_setpoint(
    current: Iterable[float],
    target: Iterable[float],
    maximum_step: float,
) -> tuple[float, float, float]:
    """Return a setpoint no farther than maximum_step from current."""
    current_point = _point3(current, "current")
    target_point = _point3(target, "target")
    maximum_step = float(maximum_step)
    if not math.isfinite(maximum_step) or maximum_step <= 0.0:
        raise ValueError("maximum_step must be finite and greater than zero")

    distance = math.dist(current_point, target_point)
    if distance == 0.0 or distance <= maximum_step:
        return target_point

    scale = maximum_step / distance
    return tuple(
        current_value + (target_value - current_value) * scale
        for current_value, target_value in zip(current_point, target_point)
    )


def adaptive_position_setpoint(
    current: Iterable[float],
    target: Iterable[float],
    cruise_step: float,
    approach_step: float,
    slowdown_distance: float,
    *,
    arrival_target=None,
) -> tuple[tuple[float, float, float], bool]:
    """Limit position error and use a shorter lookahead near the destination."""
    current_point = _point3(current, "current")
    target_point = _point3(target, "target")
    cruise_step = float(cruise_step)
    approach_step = float(approach_step)
    slowdown_distance = float(slowdown_distance)

    parameters = (cruise_step, approach_step, slowdown_distance)
    if not all(math.isfinite(value) and value > 0.0 for value in parameters):
        raise ValueError("setpoint distances must be finite and greater than zero")
    if approach_step > cruise_step:
        raise ValueError("approach_step must not exceed cruise_step")

    arrival_point = target_point if arrival_target is None else _point3(arrival_target, "arrival_target")
    distance = math.dist(current_point, arrival_point)
    approaching = distance <= slowdown_distance
    maximum_step = approach_step if approaching else cruise_step
    return (
        limited_position_setpoint(current_point, target_point, maximum_step),
        approaching,
    )


def ramp_horizontal_setpoint(current, target, previous_velocity, speed_limit, acceleration, dt):
    """Slew the XY velocity implied by PX4's position error and preserve target Z."""
    desired = tuple(PX4_HORIZONTAL_POSITION_GAIN * (target[i] - current[i]) for i in range(2))
    desired_speed = math.hypot(*desired)
    if desired_speed > speed_limit:
        desired = tuple(component * speed_limit / desired_speed for component in desired)
        desired_speed = speed_limit
    change = tuple(wanted - previous for wanted, previous in zip(desired, previous_velocity))
    change_speed = math.hypot(*change)
    maximum_change = acceleration * dt
    if change_speed > maximum_change:
        velocity = tuple(previous + delta * maximum_change / change_speed
                         for previous, delta in zip(previous_velocity, change))
    else:
        velocity = desired
    # A slowdown or a hold from the path controller is the upper speed bound.
    speed = math.hypot(*velocity)
    if sum(a * b for a, b in zip(velocity, desired)) <= 0.0:
        velocity = (0.0, 0.0)
    elif speed > desired_speed:
        velocity = tuple(component * desired_speed / speed for component in velocity)
    return (*(current[i] + velocity[i] / PX4_HORIZONTAL_POSITION_GAIN for i in range(2)), target[2]), velocity


def vertical_position_setpoint(
    current, target, horizontal_speed, cruise_step, approach_step,
    slowdown_distance, alignment_tolerance=0.2, alignment_speed=0.2,
):
    """Brake/align XY before changing Z, then hold a fixed vertical column."""
    position = _point3(current, "current")
    destination = _point3(target, "target")
    if (
        math.hypot(destination[0] - position[0], destination[1] - position[1])
        > alignment_tolerance
        or horizontal_speed > alignment_speed
    ):
        point, _ = adaptive_position_setpoint(
            position, (destination[0], destination[1], position[2]),
            cruise_step, approach_step, slowdown_distance,
        )
        return point, "ALIGNING_FOR_VERTICAL"
    point, _ = adaptive_position_setpoint(
        (destination[0], destination[1], position[2]), destination,
        cruise_step, approach_step, slowdown_distance,
    )
    return point, "VERTICAL"
