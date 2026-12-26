"""What describes the chassis of a motorcycle or a car."""

from typing import Annotated, Literal, Self

from pydantic import Field, model_validator

from ..units import Input, Numeric


class ChassisBase(Input):
    """Fields and checks shared by every road vehicle."""

    mass_basis: Literal["running_order", "dry"] = "running_order"
    wheel_inertia_kg_m2: Annotated[float, Field(ge=0, le=10)] = 0.7
    rear_share: Annotated[float, Field(ge=0.1, le=0.9)] = 0.55
    rolling_coefficient: Annotated[float, Field(ge=0.003, le=0.2)]
    grip_coefficient: Annotated[float, Field(ge=0.1, le=1.5)] = 0.75
    brake_limit_mps2: Annotated[float, Field(gt=0, le=15)] = 6

    @model_validator(mode="after")
    def mass_reference(self) -> Self:
        if self.reference_fuel_l > self.tank_l:
            raise ValueError("Reference fuel exceeds tank capacity")
        if self.mass_basis == "dry" and self.reference_fuel_l:
            raise ValueError("Dry mass cannot include reference fuel")
        if self.mass_basis == "running_order" and self.operating_fluids_kg:
            raise ValueError("Running-order mass already includes operating fluids")
        return self


class MotorcycleChassis(ChassisBase):
    reference_mass_kg: Annotated[float, Field(ge=20, le=1000)]
    reference_fuel_l: Annotated[float, Field(ge=0, le=80)] = 0
    operating_fluids_kg: Annotated[float, Field(ge=0, le=20)] = 0
    tank_l: Annotated[float, Field(gt=0, le=80)]
    wheel_radius_m: Annotated[float, Field(ge=0.12, le=0.6)]
    cg_height_m: Annotated[float, Field(ge=0.1, le=2.5)] = 0.59
    wheelbase_m: Annotated[float, Field(ge=0.5, le=3)] = 1.285
    drag_area_m2: Annotated[float, Field(ge=0.1, le=2)]

    def driven_load_n(self, normal_n: Numeric, transfer_n: Numeric) -> Numeric:
        """Vertical load on the driven rear wheel, given the load moved rearward."""
        return normal_n * self.rear_share + transfer_n


class CarChassis(ChassisBase):
    reference_mass_kg: Annotated[float, Field(ge=500, le=4500)]
    reference_fuel_l: Annotated[float, Field(ge=0, le=200)] = 0
    operating_fluids_kg: Annotated[float, Field(ge=0, le=100)] = 0
    tank_l: Annotated[float, Field(gt=0, le=200)]
    wheel_radius_m: Annotated[float, Field(ge=0.25, le=0.5)]
    cg_height_m: Annotated[float, Field(ge=0.3, le=1.2)] = 0.5
    wheelbase_m: Annotated[float, Field(ge=1.8, le=4)] = 2.6
    drag_area_m2: Annotated[float, Field(ge=0.4, le=3)]
    drive_axle: Literal["front", "rear", "all"]

    def driven_load_n(self, normal_n: Numeric, transfer_n: Numeric) -> Numeric:
        """Vertical load on the driven wheels, given the load moved rearward."""
        if self.drive_axle == "front":
            return normal_n * (1 - self.rear_share) - transfer_n
        if self.drive_axle == "rear":
            return normal_n * self.rear_share + transfer_n
        return normal_n
