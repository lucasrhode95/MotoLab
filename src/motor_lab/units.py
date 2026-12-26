"""Units, and the checks every input shares."""

from math import pi
from typing import Annotated

import numpy as np
from pydantic import BaseModel, ConfigDict, Field

RPM_TO_RAD_S = 2 * pi / 60
POWER_UNITS = {"cv": 735.49875, "kW": 1000.0, "hp": 745.699872}
TORQUE_UNITS = {"kgf_m": 9.80665, "Nm": 1.0}
Numeric = float | np.ndarray
Positive = Annotated[float, Field(gt=0)]
Fraction = Annotated[float, Field(ge=0, le=1)]
Name = Annotated[str, Field(min_length=1, max_length=80)]


class Input(BaseModel):
    model_config = ConfigDict(
        extra="forbid", allow_inf_nan=False, str_strip_whitespace=True
    )
