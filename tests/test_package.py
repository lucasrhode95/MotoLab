from importlib.metadata import version

import moto_sim


def test_installed_distribution_exposes_moto_sim() -> None:
    assert version("moto-sim")
    assert moto_sim.__name__ == "moto_sim"
