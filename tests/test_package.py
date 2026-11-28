from importlib.metadata import version

import motolab


def test_installed_distribution_exposes_motolab() -> None:
    assert version("motolab")
    assert motolab.__name__ == "motolab"
