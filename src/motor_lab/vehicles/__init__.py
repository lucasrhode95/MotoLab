"""A whole vehicle, put together from its parts."""

from typing import Annotated, Any, Literal, Self

from pydantic import Field, TypeAdapter, model_validator

from ..units import Input, Name
from .chassis import CarChassis, MotorcycleChassis
from .engine import Engine
from .gearbox import Gearbox, ManualGearbox


class StartStop(Input):
    enabled: bool = False
    minimum_stop_s: Annotated[float, Field(ge=0, le=60)] = 3
    restart_fuel_idle_s: Annotated[float, Field(ge=0, le=60)] = 5


class Fuel(Input):
    name: Name = "Reference gasoline blend (assumed)"
    density_kg_l: Annotated[float, Field(ge=0.65, le=0.9)] = 0.755
    lower_heating_value_mj_kg: Annotated[float, Field(ge=20, le=50)] = 38.4


class VehicleBase(Input):
    schema_version: Literal[4] = 4
    name: Name
    description: str = Field(default="", max_length=2000)
    engine: Engine
    fuel: Fuel = Field(default_factory=Fuel)
    start_stop: StartStop = Field(default_factory=StartStop)
    sources: str = Field(default="", max_length=20000)

    @model_validator(mode="after")
    def reference_mass(self) -> Self:
        if self.mass_kg(0, 0) <= 0:
            raise ValueError("Reference mass must exceed the fuel mass included in it")
        return self

    def mass_kg(self, fuel_kg: float, payload_kg: float) -> float:
        return (
            self.chassis.reference_mass_kg
            + self.chassis.operating_fluids_kg
            - self.chassis.reference_fuel_l * self.fuel.density_kg_l
            + fuel_kg
            + payload_kg
        )

    def wheel_mass_kg(self) -> float:
        """Translational mass equivalent to all wheels' spin inertia."""
        return self.chassis.wheel_inertia_kg_m2 / self.chassis.wheel_radius_m**2


class Motorcycle(VehicleBase):
    kind: Literal["motorcycle"] = "motorcycle"
    drivetrain: ManualGearbox
    chassis: MotorcycleChassis


class Car(VehicleBase):
    kind: Literal["car"] = "car"
    drivetrain: Gearbox
    chassis: CarChassis


Vehicle = Annotated[Motorcycle | Car, Field(discriminator="kind")]
vehicle_adapter = TypeAdapter(Vehicle)


def parse_vehicle(data: Any) -> Motorcycle | Car:
    """Validate a vehicle profile; its ``kind`` selects the model."""
    return vehicle_adapter.validate_python(data)
