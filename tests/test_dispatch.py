import os
import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

if "SUMO_HOME" not in os.environ:
    os.environ["SUMO_HOME"] = pytest.importorskip("sumo").SUMO_HOME

import uamTraCI

HUBS = ("uam_0_1", "uam_hub_junction_0_1_uam_hub_junction_1_0")
PARKING_AREA_EDGES = {"-uam_0_1": {"uam_parking_area0"}, "-uam_1_0": {"uam_parking_area1"}}


@pytest.fixture
def simulation(monkeypatch):
    """Two hubs with one air taxi each. Returns the taxi states and the dispatched groups."""
    states = {"near": 0, "far": 0}
    dispatched = []

    def dispatch(taxi, reservations):
        states[taxi] = 1
        dispatched.append((taxi, reservations))

    vehicle, parkingarea = uamTraCI.traci.vehicle, uamTraCI.traci.parkingarea
    monkeypatch.setattr(vehicle, "getTaxiFleet", lambda state: tuple(t for t, s in states.items() if s == state))
    monkeypatch.setattr(vehicle, "getPersonCapacity", lambda taxi: 4)
    monkeypatch.setattr(vehicle, "getPosition", lambda taxi: {"near": (0, 0), "far": (900, 0)}[taxi])
    monkeypatch.setattr(vehicle, "dispatchTaxi", dispatch)
    monkeypatch.setattr(parkingarea, "getIDList", lambda: ("uam_parking_area0", "uam_parking_area1"))
    monkeypatch.setattr(parkingarea, "getVehicleIDs",
                        lambda area: {"uam_parking_area0": ("near",), "uam_parking_area1": ("far",)}[area])
    monkeypatch.setattr(uamTraCI.traci.person, "getPosition", lambda person: (0, 0))
    return states, dispatched


def group(size, waiting_time=0):
    return {HUBS: {"total_waiting_time": waiting_time, "waiting_ped_count": size,
                   "id_list": [f"p{i}" for i in range(size)],
                   "reservation_id_list": [f"r{i}" for i in range(size)]}}


def test_pedestrians_without_a_seat_take_the_next_taxi(simulation):
    _, dispatched = simulation
    reservations = group(6)

    uamTraCI.dispatch_uam_vehicles(reservations, PARKING_AREA_EDGES)

    first = ["r0", "r1", "r2", "r3"]
    assert dispatched == [("near", first + first)]
    assert reservations[HUBS]["id_list"] == ["p4", "p5"]
    assert reservations[HUBS]["waiting_ped_count"] == 2

    # the remaining pair waits for others, at most for the group finding time
    uamTraCI.dispatch_uam_vehicles(reservations, PARKING_AREA_EDGES)
    assert len(dispatched) == 1
    reservations[HUBS]["total_waiting_time"] = uamTraCI.config.group_finding_time
    uamTraCI.dispatch_uam_vehicles(reservations, PARKING_AREA_EDGES)
    assert dispatched[1] == ("far", ["r4", "r5", "r4", "r5"])
    assert reservations == {}


def test_seats_are_limited_by_the_vehicle_type(simulation, monkeypatch):
    _, dispatched = simulation
    monkeypatch.setattr(uamTraCI.config, "uam_vehicle_capacity", 6)
    reservations = group(6)

    uamTraCI.dispatch_uam_vehicles(reservations, PARKING_AREA_EDGES)

    assert len(dispatched[0][1]) == 2 * 4
    assert reservations[HUBS]["id_list"] == ["p4", "p5"]


def test_busy_taxis_are_not_dispatched_again(simulation):
    states, dispatched = simulation
    states.update(near=1, far=2)
    reservations = group(4)

    uamTraCI.dispatch_uam_vehicles(reservations, PARKING_AREA_EDGES)

    assert dispatched == []
    assert reservations[HUBS]["waiting_ped_count"] == 4


@pytest.mark.parametrize("verbosity", [uamTraCI.Verbosity.NONE, uamTraCI.Verbosity.SPARSE])
def test_vehicles_without_a_sidewalk_nearby_are_skipped(monkeypatch, verbosity):
    traci = uamTraCI.traci
    monkeypatch.setattr(uamTraCI.config, "verbosity", verbosity)
    monkeypatch.setattr(uamTraCI.config, "uam_density", 1.0)
    monkeypatch.setattr(uamTraCI, "allowed_on_edge", lambda v_class, edge: False)
    monkeypatch.setattr(uamTraCI, "find_alternative_edge", lambda v_class, edge: "")
    monkeypatch.setattr(traci.simulation, "getTime", lambda: 0)
    monkeypatch.setattr(traci.vehicle, "getTypeID", lambda vehicle: "car")
    monkeypatch.setattr(traci.vehicle, "getRoute", lambda vehicle: ("first", "last"))
    monkeypatch.setattr(traci.vehicletype, "getVehicleClass", lambda vehicle_type: "passenger")

    assert uamTraCI.create_uam_customers({"car0"}, 0, None, set(), {}) == set()
