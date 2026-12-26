"""What describes a manual or an automatic gearbox."""

from collections.abc import Iterable
from itertools import pairwise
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
    efficiency: Annotated[float, Field(ge=0.5, le=1)]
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
    clutch_capacity_nm: Annotated[float, Field(gt=0, le=3000)]
    # Fixed part of every clutch re-engagement, before the inertia-dependent sync.
    clutch_engage_s: Annotated[float, Field(ge=0, le=1)] = 0.28
    # Longest time the slipping clutch takes to match the speeds on top of that.
    clutch_sync_max_s: Annotated[float, Field(ge=0, le=5)] = 0.45


class ConverterPoint(Input):
    """A torque converter at one speed ratio, relative to a car held still."""

    # Gearbox speed over engine speed.
    speed_ratio: Annotated[float, Field(ge=0, lt=1)]
    # Share left of the extra torque it gives at rest.
    gain_share: Annotated[float, Field(ge=0, le=1)]
    # Engine speed for the same engine torque.
    engine_speed: Annotated[float, Field(gt=0, le=20)]


class ShiftPoint(Input):
    """When the gearbox shifts at one accelerator position.

    Speeds are those of the gearbox input, as a share of the engine speed at
    peak power, which lets one map serve engines of other sizes.
    """

    pedal: Annotated[float, Field(ge=0, le=1)]
    up: Annotated[float, Field(gt=0, le=2)]
    down: Annotated[float, Field(ge=0, le=2)]


# Makers do not publish these two tables. The defaults are those of a GM 6T40
# six-speed, measured by EPA (SAE 2015-01-1140, Fig. 7 and Fig. 2).
BORROWED_CONVERTER = (
    (0, 1, 1),
    (0.1, 0.889, 1),
    (0.2, 0.778, 1),
    (0.3, 0.667, 0.98),
    (0.4, 0.556, 0.98),
    (0.5, 0.444, 0.965),
    (0.6, 0.333, 0.96),
    (0.7, 0.235, 0.96),
    (0.8, 0.123, 0.975),
    (0.85, 0.037, 1.01),
    (0.9, 0, 1.12),
    (0.925, 0, 1.24),
    (0.95, 0, 1.63),
    (0.96, 0, 1.89),
    (0.98, 0, 3.5),
)
BORROWED_SHIFT_MAP = (
    (0, 0.27, 0.175),
    (0.2, 0.29, 0.175),
    (0.4, 0.47, 0.26),
    (0.6, 0.77, 0.44),
    (0.8, 0.93, 0.55),
    (1, 1, 0.60),
)


def _borrowed[T: Input](kind: type[T], rows: Iterable[tuple[float, ...]]) -> list[T]:
    names = kind.model_fields
    return [kind(**dict(zip(names, row, strict=True))) for row in rows]


class AutomaticGearbox(Gearing):
    """Planetary gearbox behind a torque converter. It picks its own gears."""

    kind: Literal["automatic"]
    # Engine speed at full throttle with the car held still.
    stall_rpm: Annotated[float, Field(ge=1000, le=5000)] = 2300
    # How much the converter multiplies torque at that point.
    stall_torque_ratio: Annotated[float, Field(ge=1, le=3)] = 1.9
    # The converter locks above this gearbox input speed, from this gear up.
    lockup_rpm: Annotated[float, Field(ge=500, le=5000)] = 1200
    lockup_from_gear: Annotated[int, Field(ge=1, le=10)] = 2
    converter: list[ConverterPoint] = Field(
        default_factory=lambda: _borrowed(ConverterPoint, BORROWED_CONVERTER),
        min_length=2,
        max_length=50,
    )
    shift_map: list[ShiftPoint] = Field(
        default_factory=lambda: _borrowed(ShiftPoint, BORROWED_SHIFT_MAP),
        min_length=2,
        max_length=50,
    )
    # It shifts up at this share of the redline whatever the map says.
    upshift_redline_share: Annotated[float, Field(ge=0.5, le=1)] = 0.97
    # Accelerator position that just gets the car going (Fig. 17 of the same
    # source). From there it follows the power asked for.
    pedal_at_no_load: Annotated[float, Field(ge=0, le=0.5)] = 0.08

    @model_validator(mode="after")
    def usable_tables(self) -> Self:
        first = self.converter[0]
        if first.speed_ratio != 0 or first.gain_share != 1:
            raise ValueError(
                "The converter table starts at speed ratio 0, gain share 1"
            )
        # Gearbox speed for one unit of gearbox torque: it must keep rising.
        extra = self.stall_torque_ratio - 1
        speeds = [
            point.speed_ratio
            * point.engine_speed
            / (1 + extra * point.gain_share) ** 0.5
            for point in self.converter
        ]
        ratios = [point.speed_ratio for point in self.converter]
        for values in (ratios, speeds):
            if any(a >= b for a, b in pairwise(values)):
                raise ValueError("Converter speeds must rise from row to row")
        pedals = [point.pedal for point in self.shift_map]
        if pedals[0] != 0 or pedals[-1] != 1:
            raise ValueError("The shift map covers accelerator positions from 0 to 1")
        if any(a >= b for a, b in pairwise(pedals)):
            raise ValueError("Accelerator positions must rise from row to row")
        if any(point.down >= point.up for point in self.shift_map):
            raise ValueError("Shifts down must happen at lower speeds than shifts up")
        return self


Gearbox = Annotated[ManualGearbox | AutomaticGearbox, Field(discriminator="kind")]
