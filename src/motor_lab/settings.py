"""The settings of a run, and the draft that holds everything it needs."""

from typing import Annotated, Literal, Self

from pydantic import Field, model_validator

from .route import Route
from .units import Fraction, Input
from .vehicles import Vehicle


class Settings(Input):
    objective: Literal["economy", "performance", "balanced"] = "balanced"
    step_min_m: Annotated[float, Field(ge=0.5, le=50, multiple_of=0.5)] = 1
    step_max_m: Annotated[float, Field(ge=2, le=250, multiple_of=0.5)] = 100
    interval_budget: Annotated[int, Field(ge=20, le=20000)] | None = None
    launch_release_time_s: Annotated[float, Field(gt=0, le=10)] | None = None
    launch_max_accel_mps2: Annotated[float, Field(gt=0, le=20)] | None = None
    start_speed_mps: Annotated[float, Field(ge=0, le=80)] = 0
    finish: Literal["rolling", "stop", "start_speed"] = "stop"
    speed_step_mps: Annotated[float, Field(ge=0.1, le=5)] = 0.5
    # Fuel-equivalent cost of each declutch-and-re-engage cycle (effort, wear).
    clutch_penalty_ml: Annotated[float, Field(ge=0, le=50)] = 0.1
    brake_threshold: Fraction | None = None
    corner_threshold: Fraction | None = None
    # Engine-use comfort penalties. High revs are penalized above this share
    # of the redline; wide throttle is penalized below the lugging ceiling,
    # fading to zero at that ceiling, once load exceeds the load threshold.
    high_rpm_threshold: Fraction = 0.85
    # Blank uses the fuel system's lugging ceiling.
    lug_ceiling_fraction: Fraction | None = None
    lug_load_threshold: Fraction = 0.25
    wet_grip_multiplier: Annotated[float, Field(ge=0.2, le=1)] = 0.8
    # Hours for a wet road to dry: grip recovers linearly from the wet
    # multiplier at a rain age of 0 to full dry grip at this age.
    drying_time_hours: Annotated[float, Field(gt=0, le=48)] = 2
    payload_kg: Annotated[float, Field(ge=0, le=600)] = 80
    initial_fuel_l: Annotated[float, Field(gt=0, le=200)] | None = 10
    # Distance driven since a cold start when the route begins. 0 starts with a
    # cold engine, None with a warm one.
    cold_start_m: Annotated[float, Field(ge=0)] | None = None
    use_speed_targets: bool = True
    # Off: the run ignores the route's traffic lights, stop signs and give-way signs.
    use_events: bool = True
    fuel_weight: Fraction = 0.5
    below_weight: Annotated[float, Field(ge=0, le=10000)] = 22
    above_weight: Annotated[float, Field(ge=0, le=10000)] = 55
    reference_weight: Annotated[float, Field(ge=0, le=10000)] = 5
    reference_deadband: Fraction = 0.1
    event_visibility_m: Annotated[float, Field(ge=20, le=1000)] = 100
    signal_bucket_s: Annotated[float, Field(ge=0.25, le=5)] = 1
    stop_deceleration_mps2: Annotated[float, Field(gt=0, le=10)] = 3
    signal_state_limit: Annotated[int, Field(ge=16, le=8192)] = 512
    signal_draws: Annotated[int, Field(ge=100, le=5000)] = 1000
    signal_seed: Annotated[int, Field(ge=0, le=2**32 - 1)] = 0
    traffic_light_cycle_s: Annotated[float, Field(ge=30, le=300)] = 93
    traffic_light_green_share: Annotated[float, Field(gt=0, lt=1)] = 0.43
    traffic_light_wait_s: Annotated[float, Field(ge=0, le=600)] = 25
    stop_sign_wait_s: Annotated[float, Field(ge=0, le=600)] = 3

    @model_validator(mode="after")
    def ordered_steps(self) -> Self:
        if self.step_min_m > self.step_max_m:
            raise ValueError(
                "The minimum distance step must be at most the maximum step"
            )
        return self

    def fuel_in_tank_l(self, vehicle: Vehicle) -> float | None:
        if self.initial_fuel_l is None:
            return None
        return min(self.initial_fuel_l, vehicle.chassis.tank_l)


class Draft(Input):
    route: Route
    vehicle_id: str = "haojue-chopper-road-150"
    settings: Settings = Field(default_factory=Settings)
