import math

import pytest

from uav_control.position_setpoint import (
    adaptive_position_setpoint,
    limited_position_setpoint,
    ramp_horizontal_setpoint,
    vertical_position_setpoint,
)


def test_limited_setpoint_preserves_direction_in_three_dimensions():
    setpoint = limited_position_setpoint(
        (0.0, 0.0, 0.0),
        (3.0, 4.0, 12.0),
        2.0,
    )

    assert math.dist((0.0, 0.0, 0.0), setpoint) == pytest.approx(2.0)
    assert setpoint == pytest.approx((6.0 / 13.0, 8.0 / 13.0, 24.0 / 13.0))


def test_limited_setpoint_returns_final_target_inside_step():
    target = (1.0, -2.0, 3.0)
    assert limited_position_setpoint((0.8, -2.0, 3.0), target, 0.6) == target


def test_local_lookahead_does_not_trigger_final_approach_far_from_delivery_goal():
    point,approaching=adaptive_position_setpoint((0,0,10),(1.5,0,10),1.6,.6,4.,
        arrival_target=(30,0,10))
    assert point==(1.5,0.,10.)
    assert not approaching
    point,approaching=adaptive_position_setpoint((0,0,10),(1.5,0,10),1.6,.6,4.,
        arrival_target=(3,0,10))
    assert point==(.6,0.,10.)
    assert approaching


def test_arrival_target_validation_and_legacy_slowdown_are_preserved():
    assert adaptive_position_setpoint((0,0,10),(1.5,0,10),1.6,.6,4.)==((.6,0.,10.),True)
    with pytest.raises(ValueError):
        adaptive_position_setpoint((0,0,10),(1.5,0,10),1.6,.6,4.,arrival_target=(float('nan'),0,10))


def test_adaptive_setpoint_uses_shorter_step_near_target():
    far_setpoint, far_approaching = adaptive_position_setpoint(
        (0.0, 0.0, 0.0),
        (10.0, 0.0, 0.0),
        cruise_step=2.0,
        approach_step=0.6,
        slowdown_distance=4.0,
    )
    near_setpoint, near_approaching = adaptive_position_setpoint(
        (7.0, 0.0, 0.0),
        (10.0, 0.0, 0.0),
        cruise_step=2.0,
        approach_step=0.6,
        slowdown_distance=4.0,
    )

    assert far_setpoint == pytest.approx((2.0, 0.0, 0.0))
    assert far_approaching is False
    assert near_setpoint == pytest.approx((7.6, 0.0, 0.0))
    assert near_approaching is True


@pytest.mark.parametrize("invalid_step", [0.0, -0.1, float("inf")])
def test_limited_setpoint_rejects_invalid_step(invalid_step):
    with pytest.raises(ValueError):
        limited_position_setpoint((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), invalid_step)


def test_adaptive_setpoint_rejects_approach_step_above_cruise_step():
    with pytest.raises(ValueError):
        adaptive_position_setpoint(
            (0.0, 0.0, 0.0),
            (1.0, 0.0, 0.0),
            cruise_step=0.5,
            approach_step=0.6,
            slowdown_distance=4.0,
        )


def test_fast_horizontal_setpoint_ramps_to_speed_limit_and_can_hold_immediately():
    point = (0., 0., 8.)
    target = (30., 40., 10.)
    velocity = (0., 0.)
    for _ in range(20):
        previous = velocity
        setpoint, velocity = ramp_horizontal_setpoint(point, target, previous, 2.5, 1.6, .1)
        assert math.dist(velocity, previous) <= .16 + 1e-9
        assert setpoint[2] == target[2]
    assert velocity == pytest.approx((1.5, 2.0))
    assert ramp_horizontal_setpoint(point, point, velocity, 2.5, 1.6, .1) == (point, (0., 0.))


@pytest.mark.parametrize("target_z", [8.0, 33.6])
def test_vertical_setpoint_holds_xy_and_only_steps_z(target_z):
    point, phase = vertical_position_setpoint(
        (42.1, 8.4, 15.0), (42.0, 8.5, target_z), 0.05, 2.0, 0.6, 4.0
    )
    assert point[:2] == (42.0, 8.5)
    assert abs(point[2] - 15.0) <= 2.0
    assert phase == "VERTICAL"


@pytest.mark.parametrize("current,speed", [((42.4, 8.5, 15.0), 0.0),
                                         ((42.0, 8.5, 15.0), 0.4)])
def test_vertical_setpoint_aligns_and_brakes_before_changing_height(current, speed):
    point, phase = vertical_position_setpoint(
        current, (42.0, 8.5, 33.6), speed, 2.0, 0.6, 4.0
    )
    assert point[2] == 15.0
    assert phase == "ALIGNING_FOR_VERTICAL"
