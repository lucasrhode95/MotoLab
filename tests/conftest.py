import pytest

from motor_lab.storage import BUILTIN, Store
from motor_lab.vehicles import Vehicle
from motor_lab.vehicles.engine import FuelInjection


@pytest.fixture(scope="session")
def store(tmp_path_factory) -> Store:
    """The built-in vehicles. Tests that save something make their own store."""
    return Store(tmp_path_factory.mktemp("store"))


@pytest.fixture(scope="session")
def bike(store) -> Vehicle:
    return store.vehicle(BUILTIN)


@pytest.fixture(scope="session")
def manual(store) -> Vehicle:
    return store.vehicle("hyundai-hb20-1-6-mt-2018")


@pytest.fixture(scope="session")
def automatic(store) -> Vehicle:
    return store.vehicle("hyundai-hb20-1-6-at-2018")


@pytest.fixture(scope="session")
def injected_bike(bike) -> Vehicle:
    engine = bike.engine.model_copy(update={"fuel_system": FuelInjection()})
    return bike.model_copy(update={"engine": engine})
