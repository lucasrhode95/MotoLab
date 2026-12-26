"""What describes a manual or an automatic gearbox."""

from typing import Annotated, Literal, Self

from pydantic import Field, model_validator

from ..units import Input


class Gearing(Input):
    """Ratios and losses shared by manual and automatic gearboxes."""

    primary_ratio: Annotated[float, Field(ge=0.1, le=20)]
    final_ratio: Annotated[float, Field(ge=0.1, le=20)]
    gears: list[Annotated[float, Field(ge=0.25, le=10)]] = Field(
        min_length=1, max_length=10
    )
    # Share of the torque that survives the loaded gears, chain and joints.
    efficiency: Annotated[float, Field(ge=0.5, le=1)] = 0.91
    # Oil churning and bearings: torque lost at the gearbox input at any load.
    drag_nm: Annotated[float, Field(ge=0, le=50)] = 0
    drag_nm_per_krpm: Annotated[float, Field(ge=0, le=10)] = 0

    @model_validator(mode="after")
    def descending_gears(self) -> Self:
        if any(a <= b for a, b in zip(self.gears, self.gears[1:])):
            raise ValueError("Gear ratios must decrease from first to highest gear")
        return self


class ManualGearbox(Gearing):
    kind: Literal["manual"]
    shift_time_s: Annotated[float, Field(ge=0.1, le=2)] = 0.35
    click_time_s: Annotated[float, Field(ge=0.05, le=2)] = 0.25
    clutch_capacity_nm: Annotated[float, Field(gt=0, le=3000)] = 16
    # Fixed part of every clutch re-engagement, before the inertia-dependent sync.
    clutch_engage_s: Annotated[float, Field(ge=0, le=1)] = 0.28


class AutomaticGearbox(Gearing):
    """Planetary gearbox behind a torque converter. It picks its own gears."""

    kind: Literal["automatic"]
    # Engine speed at full throttle with the car held still.
    stall_rpm: Annotated[float, Field(ge=1000, le=5000)] = 2300
    # How much the converter multiplies torque at that point.
    stall_torque_ratio: Annotated[float, Field(ge=1, le=3)] = 1.9
    # Gearbox input speed above which the converter locks, from second gear up.
    lockup_rpm: Annotated[float, Field(ge=500, le=5000)] = 1200


Gearbox = Annotated[ManualGearbox | AutomaticGearbox, Field(discriminator="kind")]
