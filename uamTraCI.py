#!/usr/bin/env python
import csv
import math
import os
import re
import sys
import argparse
import random
from datetime import datetime
from enum import IntEnum
import xml.etree.ElementTree as ET
import simConfig as config
import uamHubConfig

# we need to import some python modules from the $SUMO_HOME/tools directory
if 'SUMO_HOME' in os.environ:
    tools = os.path.join(os.environ['SUMO_HOME'], 'tools')
    sys.path.append(tools)
else:
    sys.exit("please declare environment variable 'SUMO_HOME'")

from sumolib import checkBinary  # Checks for the binary in environ vars
import traci
import sumolib


class FloatRange(object):
    def __init__(self, start, end):
        self.start = start
        self.end = end

    def __eq__(self, other):
        return self.start <= other <= self.end

    def __contains__(self, item):
        return self.__eq__(item)

    def __iter__(self):
        yield self

    def __repr__(self):
        return '[{0},{1}]'.format(self.start, self.end)


def get_options():
    """
    Command line options using the argparse library
    """
    arg_parser = argparse.ArgumentParser()
    uam_group = arg_parser.add_argument_group("uam options")
    loop_group = arg_parser.add_argument_group("loop options")
    arg_parser.add_argument("--nogui", action="store_true", default=False, help="run the commandline version of sumo")
    arg_parser.add_argument("-v", "--verbosity", dest="verbosity", type=str,
                            choices=("none", "sparse", "normal", "verbose"),
                            help="Default = " + str(config.verbosity) + " verbosity of the command line output.")
    arg_parser.add_argument("--scenario", dest="scenario", type=str,
                            choices=config.scenarios.keys(),
                            help="Default = " + config.scenario + ". Defines the scenario you want to simulate. "
                                                                  "Choices are: " + str(list(config.scenarios.keys())))

    arg_parser.add_argument("--scenario_path", dest="scenario_path", type=str,
                            help="Alternative to --scenario: defines the path to the .sumoconfigg you want to simulate. "
                                 "Value should be an existing path to a valid .sumoconfigg file.")

    arg_parser.add_argument("--time_steps", dest="time_steps", type=int,
                            help="Default = " + str(
                                config.seconds_to_simulate) + ". Defines the amount of seconds simulated after which the simulation will terminate. "
                                                              "Does not equal real time seconds. A value of 3600 would mean that one hour would get "
                                                              "simulated.")

    arg_parser.add_argument("--step_length", dest="step_length", type=int,
                            help="Default = " + str(
                                config.step_length) + ". Defines the length of each simulated step. "
                                                      "Setting this to 1 equals one step per simulated second. 0.25 equals four steps. "
                                                      "This setting heavily impacts simulation time and complexity.")

    uam_group.add_argument("--uam_vehicles_per_hub", dest="uam_vehicles_per_hub", type=int,
                           help="Default = " + str(
                               config.uam_vehicles_per_hub) + ". Defines the amount of uam vehicles generated per uam hub. "
                                                              "Should be lower than the maximum capacity of the parking areas for the uam taxis.")

    uam_group.add_argument("--uam_vehicle_capacity", dest="uam_vehicle_capacity", type=int,
                           help="Defines the amount of pedestrians that are able to board an uam vehicles at the same "
                                "condition is fulfilled first.")

    uam_group.add_argument("--group_finding_time", dest="group_finding_time", type=int,
                           help="Default = " + str(
                               config.group_finding_time) + ". Defines the maximum time in seconds that a pedestrian intent on boarding an uam "
                                                            "vehicle has to wait for other potential passengers that want to fly to the same "
                                                            "destination until boarding the uam vehicle.")


    loop_group.add_argument("-l", "--loop", action="store_true", dest="loop",
                            help="Default = " + str(
                                config.loop) + ". Run the simulation multiple times in a row, looping through uam and micromobility density.")
    loop_group.add_argument("--uam_step_size", dest="uam_step_size", type=float,
                            choices=FloatRange(0.0, 1.0),
                            help="default = " + str(
                                config.uam_step_size) + ". Only useful when the --loop option is set. "
                                                        "Defines the step size for the density of uam users in the loop. "
                                                        "Value should be between 0.0 and 1.0 as float. "
                                                        "Setting this value to exactly 0.0 disables looping over av_density instead. ")
    loop_group.add_argument("--uam_start_density", dest="uam_start_density", type=float,
                            choices=FloatRange(0.0, 1.0),
                            help="default = " + str(config.uam_start_density) + ". "
                                                                                "Only useful when combined with the --loop option. Defines the lower bound for the "
                                                                                "used uam density in the loop. Value should be between 0.0 and 1.0 as float.")
    loop_group.add_argument("--uam_upper_bound", dest="uam_upper_bound", type=float,
                            choices=FloatRange(0.0, 1.0),
                            help="default = " + str(config.uam_start_density) + ". "
                                                                               "Only useful when combined with the --loop option. Defines the upper bound for the "
                                                                               "used uam density in the loop. "
                                                                               "Value should be between 0.0 and 1.0 as float.")

    args = arg_parser.parse_args()
    return args


class Verbosity(IntEnum):
    NONE = 0
    SPARSE = 1
    NORMAL = 2
    VERBOSE = 3

# UAM
def check_for_new_reservations(reservation_dict, step, uam_log_writer, waiting_peds, uam_log_dict):
    new_reservations = traci.person.getTaxiReservations(1)
    for new_reservation in new_reservations:
        plan_dispatch(new_reservation, reservation_dict, step, uam_log_writer, waiting_peds, uam_log_dict)

# UAM
def plan_dispatch(new_reservation, reservation_dict, step, uam_log_writer, waiting_peds: set[str], uam_log_dict):
    from_edge = new_reservation.fromEdge
    to_edge = new_reservation.toEdge
    person_id = new_reservation.persons[0]
    if (from_edge, to_edge) not in reservation_dict:
        reservation_dict_entry = {"total_waiting_time": 0, "waiting_ped_count": 1,
                                  "id_list": [person_id],
                                  "reservation_id_list": [new_reservation.id]}
        reservation_dict[from_edge, to_edge] = reservation_dict_entry
    else:
        reservation_dict[from_edge, to_edge]["waiting_ped_count"] += 1
        reservation_dict[from_edge, to_edge]["id_list"].append(person_id)
        reservation_dict[from_edge, to_edge]["reservation_id_list"].append(new_reservation.id)
    if config.verbosity >= Verbosity.VERBOSE:
        print("The following pedestrians issued a UAM taxi reservation in the current step: " + str(person_id))

    try:
        waiting_peds.add(person_id)
        entry = [datetime.now(), step, config.scenario, person_id, "NULL", "waiting",
                 round(traci.person.getPosition(person_id)[0]), round(traci.person.getPosition(person_id)[1]),
                 uam_log_dict[person_id]['routeStartX'], uam_log_dict[person_id]['routeStartY'],
                 uam_log_dict[person_id]['routeDestX'], uam_log_dict[person_id]['routeDestY'],
                 uam_log_dict[person_id]['originalVehicleId'], config.uam_density,
                 config.uam_vehicles_per_hub, config.uam_vehicle_capacity, config.group_finding_time,
                 config.uam_hub_count]
        uam_log_writer.writerow(entry)
    except:
        print("Error: uam_log.csv row not written. Problem with person \"" + person_id + "\".")

# UAM
def increment_reservation_waiting_time(reservation_dict):
    for entry in reservation_dict:
        reservation_dict[entry]["total_waiting_time"] += config.step_length

# UAM
def dispatch_uam_vehicles(reservation_dict, parking_area_edges):
    for entry, group in list(reservation_dict.items()):
        if (group["total_waiting_time"] >= config.group_finding_time
                or group["waiting_ped_count"] >= config.uam_vehicle_capacity):
            starting_coordinate = traci.person.getPosition(group["id_list"][0])
            closest_taxi = get_best_uam_vehicle(entry[0], parking_area_edges, starting_coordinate)
            if closest_taxi == "error":
                continue
            seats = min(config.uam_vehicle_capacity, traci.vehicle.getPersonCapacity(closest_taxi))
            reservations = group["reservation_id_list"][:seats]
            # the first occurrence of a reservation is the pick-up, the second one the drop-off
            traci.vehicle.dispatchTaxi(closest_taxi, reservations + reservations)
            if len(group["reservation_id_list"]) > seats:
                # the pedestrians without a seat form the next group
                group["total_waiting_time"] = 0
                group["waiting_ped_count"] -= seats
                del group["id_list"][:seats]
                del group["reservation_id_list"][:seats]
            else:
                del reservation_dict[entry]

# UAM
def get_best_uam_vehicle(from_edge, parking_area_edges, starting_coordinate):
    # a taxi that is dispatched again while it serves other customers would abandon them
    idle_taxis = set(traci.vehicle.getTaxiFleet(0))

    # iterate over parking areas on departure edge
    # for parking_area in (parking_area_edges[from_edge]):
    for parking_area in (parking_area_edges["-" + from_edge]):
        # get taxis currently parked at the current parking area
        parking_taxis = traci.parkingarea.getVehicleIDs(parking_area)
        if len(parking_taxis) != 0:
            for taxi in parking_taxis:
                # check if taxi has no pending reservation
                if taxi in idle_taxis:
                    return taxi

    # no taxi is available at a parking area at the departure edge, search for alternative taxi
    closest_distance = 100000000
    closest_taxi = "none"
    for parking_area in traci.parkingarea.getIDList():
        # only look at taxi parking areas
        if "uam" not in parking_area:
            continue
        for taxi in traci.parkingarea.getVehicleIDs(parking_area):
            if taxi not in idle_taxis:
                continue
            distance = math.dist(starting_coordinate, traci.vehicle.getPosition(taxi))
            if distance < closest_distance:
                closest_distance = distance
                closest_taxi = taxi

    if closest_taxi != "none":
        return closest_taxi
    else:
        return "error"



# UAM
def create_uam_taxis(parking_area_edges):
    parking_areas = traci.parkingarea.getIDList()
    for parking_area in parking_areas:
        if (parking_area == uamHubConfig.fake_parking_area_id) or "uam" not in parking_area:
            continue
        edge_id = traci.lane.getEdgeID(traci.parkingarea.getLaneID(parking_area))
        parking_area_edges.setdefault(edge_id, set()).add(parking_area)
        route_id = parking_area + "_route"
        traci.route.add(route_id, [edge_id])
        traci.route.setParameter(parking_area + "_route", "stop", parking_area)
        for x in range(config.uam_vehicles_per_hub):
            traci.vehicle.add("uam_taxi_" + parking_area + "_" + str(x), route_id, "uamtaxi")

# UAM
def recolour_uam_taxis():
    for idle_taxi in traci.vehicle.getTaxiFleet(0):
        traci.vehicle.setColor(idle_taxi, (0, 255, 0, 255))
    for on_route_taxi in traci.vehicle.getTaxiFleet(1):
        traci.vehicle.setColor(on_route_taxi, (0, 255, 255, 255))
    for active_taxi in traci.vehicle.getTaxiFleet(2):
        traci.vehicle.setColor(active_taxi, (255, 0, 0, 255))

# UAM
def create_uam_customers(new_vehicles: set[str], step, uam_log_writer, uam_customers: set[str], uam_log_dict) -> set[
    str]:
    current_time = traci.simulation.getTime()
    removed_vehicles = set()
    for vehicle in new_vehicles:  # adjust all newly added vehicles
        if (traci.vehicletype.getVehicleClass(traci.vehicle.getTypeID(
                vehicle)) in config.conversion_vClasses) and random.random() <= config.uam_density:  # with a chance of <uam_density>
            new_id = vehicle + "_uam_ped"
            route = traci.vehicle.getRoute(vehicle)  # get route of vehicle. We need 1st and last edge
            start_edge = route[0]
            if not allowed_on_edge("pedestrian", start_edge):
                start_edge = find_alternative_edge("pedestrian", start_edge)
                if start_edge == "":  # no alternative found in config.alternative_edge_radius
                    if config.verbosity >= Verbosity.SPARSE:
                        print("Could not find an alternative start edge for " + vehicle + ". Skipping.")
                        continue
            dest_edge = route[-1]
            if not allowed_on_edge("pedestrian", dest_edge):
                dest_edge = find_alternative_edge("pedestrian", dest_edge)
                if dest_edge == "":  # no alternative found in config.alternative_edge_radius
                    if config.verbosity >= Verbosity.SPARSE:
                        print("Could not find an alternative destination edge for " + vehicle + ". Skipping.")
                        continue

            start_coords = traci.junction.getPosition(traci.edge.getFromJunction(start_edge))
            dest_coords = traci.junction.getPosition(traci.edge.getFromJunction(dest_edge))


            # this makes it either walking or Taxi - as UAM is the only allowed taxi in this simulation
            # a taxi MUST be present
            #
            # TODO: to allow for other combinations, we should add "car"
            # see https://sumo.dlr.de/docs/TraCI/Simulation_Value_Retrieval.html
            # "car", "public", "bicycle" or space separated combination -> add "car" to make
            stages = traci.simulation.findIntermodalRoute(start_edge, dest_edge,
                                                          modes="taxi")  # calculate best route (using taxis) from 1st to last edge
            if len(stages) == 0:  # no route possible
                if config.verbosity >= Verbosity.VERBOSE:
                    print("Could not find a route from \"" + start_edge + "\" to \"" + dest_edge + "\". Skipping.")
                try:
                    entry = [datetime.now(), step, config.scenario, new_id, "NULL", "noRoute",
                             "NULL", "NULL", round(start_coords[0]), round(start_coords[1]), round(dest_coords[0]),
                             round(dest_coords[1]), vehicle, config.uam_density,
                             config.uam_vehicles_per_hub, config.uam_vehicle_capacity, config.group_finding_time,
                             config.uam_hub_count]
                    uam_log_writer.writerow(entry)
                    continue
                except:
                    print("Error: uam_log.csv row not written at \"Could not find a route\"")
                    continue
            if len(stages) == 1:  # route possible, but uam not faster than walking         TODO: clean up duplicate code
                if config.verbosity >= Verbosity.VERBOSE:
                    print(
                        "Intermodal route with UAM taxi not faster on route from \"" + start_edge + "\" to \"" + dest_edge + "\". Walking the entire route.")
                traci.person.add(new_id, start_edge, pos=0, depart=current_time)  # adds new person to simulation
                traci.person.appendStage(new_id, stages[0])
                traci.vehicle.remove(vehicle)
                removed_vehicles.add(vehicle)
                uam_customers.add(new_id)

                uam_log_dict[new_id] = {'routeStartX': round(start_coords[0]),
                                        'routeStartY': round(start_coords[1]),
                                        'routeDestX': round(dest_coords[0]),
                                        'routeDestY': round(dest_coords[1]),
                                        'originalVehicleId': vehicle}
                if not config.no_gui:
                    traci.person.setColor(new_id, (255, 123, 0, 255))  # recolor new pedestrian for visual effect
                try:
                    entry = [datetime.now(), step, config.scenario, new_id, "NULL", "onlyWalking",
                             round(traci.person.getPosition(new_id)[0]), round(traci.person.getPosition(new_id)[1]),
                             round(start_coords[0]), round(start_coords[1]), round(dest_coords[0]),
                             round(dest_coords[1]),
                             vehicle, config.uam_density,
                             config.uam_vehicles_per_hub, config.uam_vehicle_capacity, config.group_finding_time,
                             config.uam_hub_count]
                    uam_log_writer.writerow(entry)
                    continue
                except:
                    print("Error: uam_log.csv row not written at \"only walking\"")
                    continue
            if len(stages) >= 2:  # intermodal route with uam
                if config.verbosity >= Verbosity.SPARSE:
                    print("Removed \"" + vehicle + "\" and added \"" + new_id + "\" as a new UAM customer.\n"
                                                                                "Traveling from \"" + start_edge + "\" to \"" + dest_edge + "\".")
                traci.person.add(new_id, start_edge, pos=0, depart=current_time)  # adds new person to simulation
                for stage in stages:
                    traci.person.appendStage(new_id, stage)  # append all walking and driving stages to person
                traci.vehicle.remove(vehicle)
                removed_vehicles.add(vehicle)
                uam_customers.add(new_id)
                uam_log_dict[new_id] = {'routeStartX': round(start_coords[0]),
                                        'routeStartY': round(start_coords[1]),
                                        'routeDestX': round(dest_coords[0]),
                                        'routeDestY': round(dest_coords[1]),
                                        'originalVehicleId': vehicle}
                if not config.no_gui:
                    traci.person.setColor(new_id, (255, 0, 0, 255))  # recolor new pedestrian for visual effect
                try:
                    entry = [datetime.now(), step, config.scenario, new_id, "NULL", "walking",
                             round(traci.person.getPosition(new_id)[0]), round(traci.person.getPosition(new_id)[1]),
                             round(start_coords[0]), round(start_coords[1]), round(dest_coords[0]),
                             round(dest_coords[1]),
                             vehicle, config.uam_density,
                             config.uam_vehicles_per_hub, config.uam_vehicle_capacity, config.group_finding_time,
                             config.uam_hub_count]
                    uam_log_writer.writerow(entry)
                    continue
                except:
                    print("Error: uam_log.csv row not written at \"intermodal route with uam\"")
                    continue

    return removed_vehicles

# both
def allowed_on_edge(v_class: str, edge_id: str) -> bool:
    lane_count = traci.edge.getLaneNumber(edge_id)
    for lane_index in range(lane_count):
        lane_id = edge_id + '_' + str(lane_index)
        if v_class in traci.lane.getAllowed(lane_id):
            return True
    return False

# both
def find_alternative_edge(v_class: str, edge_id: str) -> str:
    from_junction_coordinates = traci.junction.getPosition(traci.edge.getFromJunction(edge_id))
    nearby_edges = net.getNeighboringEdges(from_junction_coordinates[0], from_junction_coordinates[1],
                                           config.alternative_edge_radius, includeJunctions=False)
    if len(nearby_edges) > 0:
        nearby_edges_sorted = sorted([(dist, edge) for edge, dist in nearby_edges], key=lambda x: x[0])
    else:
        nearby_edges_sorted = nearby_edges
    for nearby_edge in nearby_edges_sorted:
        edge_id = nearby_edge[1].getID()
        if allowed_on_edge(v_class, edge_id):
            return edge_id
    return ""


# UAM
def log_started_flights(uam_log_writer, step, waiting_peds: set[str], flying_peds: set[str], uam_log_dict) -> set[str]:
    to_remove_peds = set()
    for waiting_customer in waiting_peds:
        if traci.person.getVehicle(waiting_customer) != "":
            to_remove_peds.add(waiting_customer)
            flying_peds.add(waiting_customer)
            try:
                entry = [datetime.now(), step, config.scenario, waiting_customer,
                         traci.person.getVehicle(waiting_customer), "flying",
                         round(traci.person.getPosition(waiting_customer)[0]),
                         round(traci.person.getPosition(waiting_customer)[1]),
                         uam_log_dict[waiting_customer]['routeStartX'], uam_log_dict[waiting_customer]['routeStartY'],
                         uam_log_dict[waiting_customer]['routeDestX'], uam_log_dict[waiting_customer]['routeDestY'],
                         uam_log_dict[waiting_customer]['originalVehicleId'], config.uam_density,
                         config.uam_vehicles_per_hub, config.uam_vehicle_capacity, config.group_finding_time,
                         config.uam_hub_count]
                uam_log_writer.writerow(entry)
                continue
            except:
                print("Error: uam_log.csv row not written when trying to log a started flight.")
    return to_remove_peds


# UAM
def log_finished_flights(uam_log_writer, step, flying_peds: set[str], uam_log_dict) -> set[str]:
    to_remove_peds = set()
    for flying_customer in flying_peds:
        if traci.person.getVehicle(flying_customer) == "":
            to_remove_peds.add(flying_customer)
            try:
                entry = [datetime.now(), step, config.scenario, flying_customer, "NULL", "walking",
                         round(traci.person.getPosition(flying_customer)[0]),
                         round(traci.person.getPosition(flying_customer)[1]),
                         uam_log_dict[flying_customer]['routeStartX'], uam_log_dict[flying_customer]['routeStartY'],
                         uam_log_dict[flying_customer]['routeDestX'], uam_log_dict[flying_customer]['routeDestY'],
                         uam_log_dict[flying_customer]['originalVehicleId'], config.uam_density,
                         config.uam_vehicles_per_hub, config.uam_vehicle_capacity, config.group_finding_time,
                         config.uam_hub_count]
                uam_log_writer.writerow(entry)
                continue
            except:
                print("Error: uam_log.csv row not written when logging finished flight")
    return to_remove_peds


# UAM
def log_terminated_customers(uam_log_writer, step, terminated_peds: set[str], uam_log_dict):
    for terminated_ped in terminated_peds:
        try:
            entry = [datetime.now(), step, config.scenario, terminated_ped, "NULL", "terminated",
                     "NULL", "NULL",
                     uam_log_dict[terminated_ped]['routeStartX'], uam_log_dict[terminated_ped]['routeStartY'],
                     uam_log_dict[terminated_ped]['routeDestX'], uam_log_dict[terminated_ped]['routeDestY'],
                     uam_log_dict[terminated_ped]['originalVehicleId'], config.uam_density,
                     config.uam_vehicles_per_hub, config.uam_vehicle_capacity, config.group_finding_time,
                     config.uam_hub_count]
            uam_log_writer.writerow(entry)
            continue
        except:
            print("Error: uam_log.csv row not written for terminated customer.")

# UAM
def log_taxis(uam_taxi_log_writer, step):
    idle_taxis = traci.vehicle.getTaxiFleet(0)
    on_route_taxis = traci.vehicle.getTaxiFleet(1)
    active_taxis = traci.vehicle.getTaxiFleet(2)
    all_taxis = idle_taxis + on_route_taxis + active_taxis
    state = "error"
    ped_count = 0
    customers = "NULL"

    for taxi in all_taxis:
        if taxi in idle_taxis:
            state = "idle"
        if taxi in on_route_taxis:
            state = "onRoute"
        if taxi in active_taxis:
            state = "active"
            ped_count = traci.vehicle.getPersonNumber(taxi)
            customers = "-".join(traci.vehicle.getPersonIDList(taxi))
        try:
            entry = [datetime.now(), step, config.scenario, taxi, state, round(traci.vehicle.getPosition(taxi)[0]),
                     round(traci.vehicle.getPosition(taxi)[1]), str(ped_count), customers, config.uam_hub_count]
            uam_taxi_log_writer.writerow(entry)
            continue
        except:
            print("Error: uam_log.csv row not written for UAM taxi \"" + taxi + "\".")


# UAM
def count_uam_hubs():
    parking_areas = traci.parkingarea.getIDList()
    uam_hub_count = 0
    for parking_area in parking_areas:
        if (parking_area == uamHubConfig.fake_parking_area_id) or "uam" not in parking_area:
            continue
        uam_hub_count += 1
    config.uam_hub_count = uam_hub_count


# contains TraCI control loop
def run():
    parking_area_edges = {}

    count_uam_hubs()
    create_uam_taxis(parking_area_edges)

    step = 0
    reservation_dict = {}
    uam_customers = set()
    last_step_vehicles = set()
    last_step_peds = set()
    waiting_peds = set()
    flying_peds = set()
    uam_log_dict = {}

    uam_ped_log_file_name = "uam-log-{}.csv".format(os.path.basename(results_folder))
    uam_ped_log_file_path = os.path.join(results_folder, uam_ped_log_file_name)
    uam_ped_log_file = open(uam_ped_log_file_path, 'w', newline='')

    uam_ped_log_writer = csv.writer(uam_ped_log_file, delimiter=';')
    uam_ped_log_header = ['timestamp', 'step', 'scenario', 'pedestrianID', 'vehicleID', 'state', 'x', 'y',
                          'routeStartX', 'routeStartY', 'routeDestX', 'routeDestY', 'originalVehicleId', 'uamDensity',
                          'uam_vehicles_per_hub', 'uam_vehicle_capacity', 'group_finding_time',
                          'uam_hub_count']
    uam_ped_log_writer.writerow(uam_ped_log_header)

    uam_taxi_log_file_name = "uam-taxi-log-{}.csv".format(os.path.basename(results_folder))
    uam_taxi_log_file_path = os.path.join(results_folder, uam_taxi_log_file_name)
    uam_taxi_log_file = open(uam_taxi_log_file_path, 'w', newline='')

    uam_taxi_log_writer = csv.writer(uam_taxi_log_file, delimiter=';')
    uam_taxi_log_header = ['timestamp', 'step', 'scenario', 'vehicleID', 'state', 'x', 'y', 'pedCount', 'customerIds',
                           'uam_hub_count']
    uam_taxi_log_writer.writerow(uam_taxi_log_header)


    # start of the main simulation loop
    while traci.simulation.getTime() <= config.seconds_to_simulate:
        traci.simulationStep()

        if config.verbosity >= Verbosity.NORMAL:
            print("-----------------------------------------------")
            print("Simulation step: " + str(step))

        peds = set(traci.person.getIDList())
        vehicles = set(traci.vehicle.getIDList())

        # determine terminated vehicles and pedestrians
        terminated_vehicles = last_step_vehicles - vehicles
        terminated_peds = last_step_peds - peds

        terminated_uam_customers = set.intersection(terminated_peds, uam_customers)

        log_terminated_customers(uam_ped_log_writer, step, terminated_uam_customers, uam_log_dict)

        # clean up uam log dict
        for terminated_uam_customer in terminated_uam_customers:
            if terminated_uam_customer in uam_log_dict:
                del uam_log_dict[terminated_uam_customer]


        # clean up flying peds to remove rare crash
        flying_peds -= terminated_peds

        uam_customers = uam_customers - terminated_uam_customers

        new_vehicles = vehicles - last_step_vehicles
        new_pedestrians = peds - last_step_peds

        new_vehicles -= create_uam_customers(new_vehicles, step, uam_ped_log_writer, uam_customers, uam_log_dict)

        increment_reservation_waiting_time(reservation_dict)
        check_for_new_reservations(reservation_dict, step, uam_ped_log_writer, waiting_peds, uam_log_dict)
        dispatch_uam_vehicles(reservation_dict, parking_area_edges)

        if not config.no_gui:
            if step % 1 == 0:
                recolour_uam_taxis()

        log_taxis(uam_taxi_log_writer, step)

        waiting_peds -= log_started_flights(uam_ped_log_writer, step, waiting_peds, flying_peds, uam_log_dict)
        flying_peds -= log_finished_flights(uam_ped_log_writer, step, flying_peds, uam_log_dict)

        last_step_vehicles = set(traci.vehicle.getIDList())  # save current vehicles for the next simulation step
        last_step_peds = set(traci.person.getIDList())  # save current vehicles for the next simulation step
        step += config.step_length
    traci.close()
    uam_ped_log_file.close()
    uam_taxi_log_file.close()
    sys.stdout.flush()

# UAM
def has_walkingareas(net_path: str) -> bool:
    edges = sumolib.xml.parse_fast(net_path, "edge", ["id", "function"])
    return any(edge.function == "walkingarea" for edge in edges)


# both
def generate_start_config(sumo_binary: str, results_folder, net_path: str) -> list[str]:
    """
    Appends all start arguments as defined in simConfig.py and their respective file locations to a list of strings.
    This list is then returned and used to start traci with the appropriate start arguments.

    :param sumo_binary: string with information about the binary (sumo or sumo-gui)
    :param net_path: path of the network file of the scenario
    """
    if options.scenario_path:
        start_config = [sumo_binary, "-c", options.scenario_path]
    else:
        start_config = [sumo_binary, "-c", config.scenarios[config.scenario]]
    if config.loop:
        start_config.append("--start")
        start_config.append("--quit-on-end")
    start_config.append("--device.taxi.dispatch-algorithm") # UAM
    start_config.append("traci")
    start_config.append("--device.taxi.idle-algorithm") # UAM
    start_config.append("taxistand")
    if has_walkingareas(net_path): # UAM
        # Taxis may use the lane of a hub, so netconvert builds no walking area that leads to it. Pedestrians then reach
        # the hub only through the access elements of its stop, which SUMO uses only if transfers take place at stops.
        start_config += ["--persontrip.transfer.walk-taxi", "ptStops", "--persontrip.transfer.taxi-walk", "ptStops"]
    start_config.append("--lateral-resolution")
    start_config.append(str(config.lateral_resolution))
    start_config.append("--step-length")
    start_config.append(str(config.step_length))
    start_config.append("--gui-settings-file")
    start_config.append(os.path.join("defaultView.xml"))

    if config.outputFilesActive:
        if config.statsOutput:
            start_config.append("--statistic-output")
            start_config.append(os.path.join(results_folder, "stats.xml"))

        if config.tripinfoOutput:
            start_config.append("--tripinfo-output")
            start_config.append(os.path.join(results_folder, "tripinfo.xml"))

        if config.personsummaryOutput:
            start_config.append("--person-summary-output")
            start_config.append(os.path.join(results_folder, "personsummary.xml"))

        if config.summaryOutput:
            start_config.append("--summary")
            start_config.append(os.path.join(results_folder, "summary.xml"))

        if config.vehroutesOutput:
            start_config.append("--vehroute-output")
            start_config.append(os.path.join(results_folder, "vehroutes.xml"))

        if config.fcdOutput:
            start_config.append("--fcd-output")
            start_config.append(os.path.join(results_folder, "fcd.xml"))

        if config.fullOutput:
            start_config.append("--full-output")
            start_config.append(os.path.join(results_folder, "full.xml"))

        if config.queueOutput:
            start_config.append("--queue-output")
            start_config.append(os.path.join(results_folder, "queue.xml"))

        if config.edgedataOutput:
            start_config.append("--edgedata-output")
            start_config.append(os.path.join(results_folder, "edgedata.xml"))

        if config.lanedataOutput:
            start_config.append("--lanedata-output")
            start_config.append(os.path.join(results_folder, "lanedata.xml"))

        if config.lanechangeOutput:
            start_config.append("--lanechange-output")
            start_config.append(os.path.join(results_folder, "lanechange.xml"))

        if config.amitranOutput:
            start_config.append("--amitran-output")
            start_config.append(os.path.join(results_folder, "amitran.xml"))

        if config.ndumpOutput:
            start_config.append("--ndump")
            start_config.append(os.path.join(results_folder, "ndump.xml"))

        if config.linkOutput:
            start_config.append("--link-output")
            start_config.append(os.path.join(results_folder, "link.xml"))

        if config.personinfoOutput:
            start_config.append("--personinfo-output")
            start_config.append(os.path.join(results_folder, "personinfo.xml"))

        if config.emissionOutput:
            start_config.append("--emission-output")
            start_config.append(os.path.join(results_folder, "emission.xml"))

    return start_config

# both
def generate_base_results_folder(path: str):
    hubs_and_name = extract_info(path)
    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    folder_name = hubs_and_name[0] + "_hubs_" + config.scenario + "_" + str(timestamp)
    config.results_folder_path = os.path.join(config.results_folder_path, folder_name)


# creates new folder for results in next simulation
# both
def get_new_results_folder():
    data_output_path = os.path.join(config.results_folder_path,
                                    "{}-uam{:.3f}-{}".format(config.scenario, config.uam_density,
                                                                     
                                                                      datetime.now().strftime("%Y%m%d-%H%M%S")))

    if not os.path.exists(data_output_path):
        os.makedirs(data_output_path)
        return data_output_path
    else:
        return ""

# both
def extract_info(filename):
    # Remove ".sumocfg" and "scooters_" if present
    filename = filename.replace("scooters_", "").replace(".sumocfg", "")

    # Extract the number before "_uam_hubs"
    uam_hubs_number = re.search(r"(\d+)_uam_hubs", filename)

    # Extract remaining part of the filename (after removing "<number>_uam_hubs")
    remaining_string = re.sub(r"\d+_uam_hubs", "", filename).strip('_')

    return uam_hubs_number.group(1) if uam_hubs_number else "NULL", remaining_string

# both
def process_options():
    if options.verbosity is not None:
        match options.verbosity:
            case "none":
                config.verbosity = Verbosity.NONE
            case "sparse":
                config.verbosity = Verbosity.SPARSE
            case "normal":
                config.verbosity = Verbosity.NORMAL
            case "verbose":
                config.verbosity = Verbosity.VERBOSE
    if options.time_steps is not None:
        config.seconds_to_simulate = options.time_steps
    if options.step_length is not None:
        config.step_length = options.step_length
    if options.loop is not None:
        config.loop = options.loop
    if options.uam_vehicles_per_hub is not None:
        config.uam_vehicles_per_hub = options.uam_vehicles_per_hub
    if options.uam_vehicle_capacity is not None:
        config.uam_vehicle_capacity = options.uam_vehicle_capacity
    if options.group_finding_time is not None:
        config.group_finding_time = options.group_finding_time
    #if options.lateral_resolution is not None:
    #    config.lateral_resolution = options.lateral_resolution
    if options.uam_upper_bound is not None:
        config.uam_upper_bound = options.uam_upper_bound
    if options.uam_step_size is not None:
        config.uam_step_size = options.uam_step_size
    if options.uam_start_density is not None:
        config.uam_density = options.uam_start_density
        config.uam_start_density = options.uam_start_density
    if options.nogui is not None:
        config.no_gui = options.nogui
    if options.scenario is not None:
        config.scenario = options.scenario
    if options.scenario_path is not None:
        hubs_and_name = extract_info(os.path.basename(options.scenario_path))
        config.scenario = hubs_and_name[1]


# both
if __name__ == '__main__':

    options = get_options()
    process_options()
    if config.scenario not in config.scenarios.keys():
        net_path = os.path.join(os.path.dirname(options.scenario_path), ET.parse(options.scenario_path).getroot().find(
            ".//net-file").get("value").split("/")[0])
        scenario_path = options.scenario_path
    else:
        net_path = os.path.join(os.path.dirname(config.scenarios[config.scenario]),
                                ET.parse(config.scenarios[config.scenario]).getroot().find(
                                    ".//net-file").get("value").split("/")[0])
        scenario_path = config.scenarios[config.scenario]

    net = sumolib.net.readNet(net_path)

    # check binary
    if config.no_gui:
        sumoBinary = checkBinary('sumo')
        config.no_gui = True
    else:
        sumoBinary = checkBinary('sumo-gui')
        config.no_gui = False

    generate_base_results_folder(scenario_path)

    if not config.loop:  # run simulation once
        results_folder = get_new_results_folder()
        traci_start_config = generate_start_config(sumoBinary, results_folder, net_path)
        # traci starts sumo as a subprocess and then this script connects and runs
        traci.start(traci_start_config)
        run()
    else:  # run multiple simulations in a row, looping through uam density
        while config.uam_density <= config.uam_upper_bound:
            print("uam_density: " + str(config.uam_density) + ", uam_upper_bound: " + str(
                config.uam_upper_bound) + ", uam_step_size: " + str(config.uam_step_size))
            if config.uam_density > 1.0:  # we can't convert over 100% of vehicles to alternatives
                break
            results_folder = get_new_results_folder()
            traci_start_config = generate_start_config(sumoBinary, results_folder, net_path)
            # traci starts sumo as a subprocess and then this script connects and runs
            traci.start(traci_start_config)
            run()
            if config.uam_step_size == 0.0:
                break
            config.uam_density += config.uam_step_size
        config.uam_density = config.uam_start_density
