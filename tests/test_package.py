from importlib.metadata import version

import motor_lab


def test_installed_distribution_exposes_motor_lab() -> None:
    assert version("lrh-motor-lab")
    assert motor_lab.__name__ == "motor_lab"
