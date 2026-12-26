"""Every traffic light: a cycle length, a green share and an amber time."""

import pytest
from pydantic import ValidationError

from motor_lab.planning.lights.events import light_phases, signal_probability
from motor_lab.route import RouteEvent
from motor_lab.settings import Settings


def light(**extra):
    return RouteEvent(distance_m=100, kind="traffic_light", **extra)


def test_a_light_has_a_cycle_a_green_share_and_an_amber():
    event = light(cycle_s=60, green_share=0.5, amber_s=4)
    assert light_phases(event, Settings(), None) == pytest.approx((30, 4, 26))


def test_blank_values_use_the_settings_and_the_speed_limit():
    settings = Settings()
    assert settings.traffic_light_cycle_s == 93
    assert settings.traffic_light_green_share == pytest.approx(0.43)
    # Amber from the limit: 3 s up to 40 km/h, 4 s up to 60 km/h, 5 s above.
    green, amber, red = light_phases(light(), settings, 50 / 3.6)
    assert green == pytest.approx(93 * 0.43)
    assert amber == 4
    assert red == pytest.approx(93 - 93 * 0.43 - 4)


def test_the_old_open_and_closed_fields_are_gone():
    with pytest.raises(ValidationError):
        light(open_s=40)
    with pytest.raises(ValidationError):
        light(closed_s=50)
    with pytest.raises(ValidationError):
        Settings(traffic_light_open_s=40)
    with pytest.raises(ValidationError):
        Settings(traffic_light_closed_s=50)
    with pytest.raises(ValidationError):
        Settings(traffic_light_probability_closed=0.5)


@pytest.mark.parametrize(
    "values",
    [
        {"cycle_s": 29},
        {"cycle_s": 301},
        {"amber_s": 2.9},
        {"amber_s": 6.1},
        {"green_share": 0},
        {"green_share": 1},
    ],
)
def test_light_values_have_sensible_bounds(values):
    with pytest.raises(ValidationError):
        light(**values)


@pytest.mark.parametrize(
    "values",
    [
        {"traffic_light_cycle_s": 29},
        {"traffic_light_cycle_s": 301},
        {"traffic_light_green_share": 0},
        {"traffic_light_green_share": 1},
    ],
)
def test_setting_defaults_have_the_same_bounds(values):
    with pytest.raises(ValidationError):
        Settings(**values)


@pytest.mark.parametrize(
    "values",
    [
        {"cycle_s": 40, "green_share": 0.1, "amber_s": 3},  # 4 s green
        {"cycle_s": 40, "green_share": 0.8, "amber_s": 4},  # 4 s red
    ],
)
def test_a_light_needs_five_seconds_of_green_and_of_red(values):
    with pytest.raises(ValueError, match="at least 5 s"):
        light_phases(light(**values), Settings(), None)


def test_the_binary_chance_of_red_is_the_share_not_green():
    assert signal_probability(light(cycle_s=60, green_share=0.25), Settings()) == (
        pytest.approx(0.75)
    )
    assert signal_probability(light(), Settings()) == pytest.approx(0.57)
    # An explicit chance still wins in the binary model.
    assert signal_probability(light(probability_closed=0.2), Settings()) == 0.2
