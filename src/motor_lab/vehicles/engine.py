"""What describes an engine: catalog figures, fuel system and losses."""

from typing import Annotated, Literal, Self

from pydantic import Field, model_validator

from ..units import RPM_TO_RAD_S, Fraction, Input, Positive


class CatalogPower(Input):
    value: Positive
    unit: Literal["cv", "kW", "hp"]
    rpm: Positive


class CatalogTorque(Input):
    value: Positive
    unit: Literal["kgf_m", "Nm"]
    rpm: Positive


class TorqueSample(Input):
    rpm: Positive
    torque_nm: Positive | None = None
    power_w: Positive | None = None

    @model_validator(mode="after")
    def one_measurement(self) -> Self:
        if (self.torque_nm is None) == (self.power_w is None):
            raise ValueError("Each crankshaft sample needs either torque_nm or power_w")
        return self

    @property
    def torque(self) -> float:
        return (
            self.torque_nm
            if self.torque_nm is not None
            else self.power_w / (self.rpm * RPM_TO_RAD_S)
        )


class FuelMetering(Input):
    """What every fuel system shares.

    A share of the air is measured from the closed throttle (0) to full load (1).
    """

    # The mixture blends from idle to part load over this much air above the
    # closed throttle, and grows richer towards full load above the second share.
    idle_blend_air: Annotated[float, Field(ge=0.01, le=1)] = 0.2
    enrich_above_air: Annotated[float, Field(ge=0, le=0.99)] = 0.8


class Carburetor(FuelMetering):
    """Fixed-jet metering: fuel follows air volume, so mixture richens as air thins."""

    kind: Literal["carburetor"] = "carburetor"
    part_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.08
    idle_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.15
    full_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.15
    jetting_air_density_kg_m3: Annotated[float, Field(ge=0.6, le=1.5)] = 1.225
    # Provisional drivability terms, to be calibrated with roll-on tests.
    # Wide throttle is penalized below idle + lug_ceiling_fraction * (rated - idle).
    lug_ceiling_fraction: Fraction = 0.25
    # A throttle opening hesitates for tip_in_lag_s plus tip_in_cycles power
    # cycles, scaled by the opening, and burns tip_in_enrichment extra fuel then.
    tip_in_cycles: Annotated[float, Field(ge=0, le=100)] = 10
    tip_in_lag_s: Annotated[float, Field(ge=0, le=2)] = 0.1
    tip_in_enrichment: Annotated[float, Field(ge=0, le=1)] = 0.2


class FuelInjection(FuelMetering):
    """Closed-loop metering with altitude compensation and overrun fuel cut-off."""

    kind: Literal["injection"] = "injection"
    part_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.0
    idle_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.0
    full_load_equivalence: Annotated[float, Field(ge=0.8, le=1.6)] = 1.10
    fuel_cut_rpm: Annotated[float, Field(ge=0, le=24000)] | None = 2000
    # Provisional drivability terms, to be calibrated with roll-on tests.
    # Wide throttle is penalized below idle + lug_ceiling_fraction * (rated - idle).
    lug_ceiling_fraction: Fraction = 0.125
    # A throttle opening hesitates for tip_in_lag_s plus tip_in_cycles power
    # cycles, scaled by the opening, and burns tip_in_enrichment extra fuel then.
    tip_in_cycles: Annotated[float, Field(ge=0, le=100)] = 3
    tip_in_lag_s: Annotated[float, Field(ge=0, le=2)] = 0.05
    tip_in_enrichment: Annotated[float, Field(ge=0, le=1)] = 0.05


FuelSystem = Annotated[Carburetor | FuelInjection, Field(discriminator="kind")]


class FrictionMep(Input):
    """Mechanical friction mean effective pressure, a + b·krpm + c·krpm², in bar."""

    constant_bar: Annotated[float, Field(ge=0, le=5)] = 0.6
    per_krpm_bar: Annotated[float, Field(ge=0, le=1)] = 0.10
    per_krpm2_bar: Annotated[float, Field(ge=0, le=0.2)] = 0.012


class CatalogCurve(Input):
    """Full-load torque away from the two catalog peaks, where nothing was measured.

    The share at idle fits a 2.5 L engine that EPA measured (SAE 2015-01-1140,
    Fig. 4 and 15) within 10%. The shares at the redline are estimates; the lower
    of the two counts.
    """

    idle_torque_share: Annotated[float, Field(ge=0.05, le=1)] = 0.6
    redline_torque_share: Annotated[float, Field(ge=0.05, le=1)] = 0.68
    redline_power_share: Annotated[float, Field(ge=0.05, le=1)] = 0.86


class ColdStart(Input):
    """Extra fuel until the engine is warm.

    The defaults follow the EMEP/EEA guidebook for petrol cars (COPERT, 1.A.3.b)
    within 0.2 percentage points between -10 and 30 °C.
    """

    # Extra share of fuel when setting off at 0 °C.
    extra_fuel_at_0c: Annotated[float, Field(ge=0, le=2)] = 0.304
    # The extra falls with the square of the distance to this air temperature.
    no_extra_at_c: Annotated[float, Field(ge=30, le=200)] = 58.5
    warm_after_km: Annotated[float, Field(gt=0, le=100)] = 12.7


class Engine(Input):
    displacement_cc: Annotated[float, Field(ge=20, le=8500)]
    cylinders: Annotated[int, Field(ge=1, le=16)]
    compression_ratio: Annotated[float, Field(ge=4, le=18)]
    idle_rpm: Annotated[float, Field(ge=400, le=4000)]
    redline_rpm: Annotated[float, Field(gt=400, le=24000)]
    peak_power: CatalogPower | None = None
    peak_torque: CatalogTorque | None = None
    samples: list[TorqueSample] = Field(default_factory=list, max_length=200)
    fuel_system: FuelSystem = Field(default_factory=Carburetor)
    # A measured value. Blank estimates it from the compression and cylinder size.
    indicated_efficiency: Annotated[float, Field(ge=0.15, le=0.5)] | None = None
    friction: FrictionMep = Field(default_factory=FrictionMep)
    closed_pumping_mep_bar: Annotated[float, Field(ge=0, le=1.0)] = 0.8
    crank_inertia_kg_m2: Annotated[float, Field(gt=0, le=1)]
    # Alternator, ignition and lights drawn from the crankshaft whenever it turns.
    accessory_power_w: Annotated[float, Field(ge=0, le=5000)]
    catalog_curve: CatalogCurve = Field(default_factory=CatalogCurve)
    # Heat lost to the walls of a half-litre cylinder. Smaller ones lose more. The
    # default fits EPA's fuel map of a 2.5 L engine (SAE 2015-01-1140, Fig. 10).
    wall_heat_share: Annotated[float, Field(ge=0, le=0.5)] = 0.17
    # The rev limiter takes the torque away over this range below the redline.
    limiter_range_rpm: Annotated[float, Field(ge=1, le=3000)] = 150
    # Slowest engine speed that pulls in gear. Blank means 15% above idle.
    lowest_pull_rpm: Annotated[float, Field(ge=400, le=8000)] | None = None
    cold_start: ColdStart = Field(default_factory=ColdStart)

    @property
    def pull_rpm(self) -> float:
        if self.lowest_pull_rpm is not None:
            return self.lowest_pull_rpm
        return 1.15 * self.idle_rpm
