#!/usr/bin/env python

import argparse
from multiprocessing.connection import Client
import time
import threading
import os, sys
import traci
import traci.constants as tc
import json
import math
import functools

from include.UtilityFunctions import SocketServerSimple
from include.UtilityFunctions import SumoVehicle
from include.UtilityFunctions import TrafficLight
from include.UtilityFunctions import Junction
from include.UtilityFunctions import SumoSimulationStepInfo
from include.path_calculator import find_reference_path, flatten_and_remove_duplicates
from include.vehicle_manager import VehicleManager
from include.simulation_utils import is_valid_json, clamp_value

debugWithoutUntiy = False

# Performance optimization: use lookup table for path lookahead calculations
# Set to False if you experience freezing issues
USE_LOOKUP_CACHE = False  # Disabled - causes blocking during table builds

# Print step timing only every N steps (console output is slow, especially on Windows)
LOG_EVERY_N_STEPS = 100

# TraCI subscriptions: all variables of an actor arrive in one batch per step
# instead of one socket round trip per getter call.
VEHICLE_SUBSCRIPTION_VARS = [tc.VAR_POSITION, tc.VAR_ANGLE, tc.VAR_SPEED, tc.VAR_SIGNALS,
                             tc.VAR_VEHICLECLASS, tc.VAR_LANE_ID]
PERSON_SUBSCRIPTION_VARS = [tc.VAR_POSITION, tc.VAR_ANGLE, tc.VAR_SPEED,
                            tc.VAR_VEHICLECLASS, tc.VAR_VEHICLE]

# Global caches
# vehicle id -> last known route polyline (used while the vehicle is inside a junction).
# Entries are removed when the vehicle leaves the simulation.
globalPreviousPathDict = {}

# Lane shape cache for performance (bounded by the number of lanes in the network)
lane_shape_cache = {}

def get_cached_lane_shape(lane_id):
    """Get lane shape with caching to avoid repeated TraCI calls."""
    global lane_shape_cache
    if lane_id not in lane_shape_cache:
        lane_shape_cache[lane_id] = traci.lane.getShape(lane_id)
    return lane_shape_cache[lane_id]

@functools.lru_cache(maxsize=4096)
def get_route_polyline(lane_route):
    """Flattened, de-duplicated polyline of a lane route (tuple of lane ids).
    Lane shapes never change, so the result can be cached; maxsize bounds memory."""
    return tuple(flatten_and_remove_duplicates([get_cached_lane_shape(l) for l in lane_route]))

def sync_subscriptions(domain, subscribed_ids, variables):
    """Subscribe new actors of a TraCI domain and forget the ones that left.
    Returns (current id list, set of ids that left since the last call)."""
    id_list = domain.getIDList()
    current = set(id_list)
    for actor_id in id_list:
        if actor_id not in subscribed_ids:
            domain.subscribe(actor_id, variables)
    left = subscribed_ids - current
    subscribed_ids.clear()
    subscribed_ids.update(current)
    return id_list, left

def predict_future_position(vehicle_id, current_lane, pos, speed, minLookaheadDistance, maxLookaheadDistance, num_points=10):
    """Returns the reference path: num_points points sampled evenly between the
    current position and the lookahead point. The last element is the lookahead point."""
    global globalPreviousPathDict

    # Internal (junction) lanes start with ':'. "" means the vehicle is not on a lane
    # (e.g. teleporting); treat it like a junction and reuse the last path.
    if current_lane and not current_lane.startswith(":"):
        # The current lane may change as a result of lane changes that can occur locally
        lanebasedRoute = [current_lane]
        # link = (approachedLane, hasPrio, isOpen, hasFoe, approachedInternal, state, direction, length)
        for link in traci.vehicle.getNextLinks(vehicle_id):
            if link[4]:  # empty if the network has no internal links
                lanebasedRoute.append(link[4])
            if link[0]:
                lanebasedRoute.append(link[0])

        path = get_route_polyline(tuple(lanebasedRoute))
        globalPreviousPathDict[vehicle_id] = path
    else:
        # if we are inside a junction. we cannot update as the vehicle does not know its
        # next lane in sumo. this is stupid, bus that's how sumo works here. The reasion
        # is the getNextLinks Function.
        path = globalPreviousPathDict.get(vehicle_id)
        if path is None:
            return [(0, 0)] * num_points  # No path available yet

    current_position = (pos[0],pos[1])

    # speed dependent lookahead value, to increase control stability
    # speed is in m/s, so lookaheadGain is the preview time in seconds
    lookaheadGain = 1.0
    lookaheadDistance = clamp_value(speed * lookaheadGain, minLookaheadDistance, maxLookaheadDistance)

    try:
        return find_reference_path(path, current_position, lookaheadDistance, num_points)
    except ValueError as e:
        print(e)
        return [(0, 0)] * num_points
    except Exception as e:
        print(f"Error in predict_future_position for {vehicle_id}: {e}")
        return [(0, 0)] * num_points

def calculate_point_ahead(current_pos, sumo_angle_degrees, distance):
    """
    Point `distance` metres ahead of current_pos along a SUMO heading.
    SUMO angles are measured clockwise from north (0 = +y, 90 = +x),
    so the unit direction vector is (sin(angle), cos(angle)).
    returns: tuple (x, y)
    """
    angle_rad = math.radians(sumo_angle_degrees)
    return (current_pos[0] + distance * math.sin(angle_rad),
            current_pos[1] + distance * math.cos(angle_rad))

def TraciServer(server,sumoCfgPath,dt,use_sumo_gui):
    useWarmStart = False # beta feature, not fully implemented yet
    sumoBinary = "sumo-gui" if use_sumo_gui else "sumo"

    if useWarmStart:
        traci.start([sumoBinary,"-c", sumoCfgPath,"--num-clients", "1", "--load-state", "Assets/SumoProject/warm_up/warm_up_state.xml", "-S"])
    else:
        traci.start([sumoBinary,"-c", sumoCfgPath,"--num-clients", "1", "-S"])



        

    traci.setOrder(0)

    subscribedVehicles = set()
    subscribedPersons = set()

    step = 0
    try:
        while not server.is_stopped():
            start_time = time.time()
            traci.simulationStep() # Trgger one timestep in the sumo simulation
            step += 1

            simulationTime = traci.simulation.getTime()

            # Subscribe newly inserted actors; vehicles that left get their cached path removed
            vehicleIdList, leftVehicles = sync_subscriptions(traci.vehicle, subscribedVehicles, VEHICLE_SUBSCRIPTION_VARS)
            personIdList, _ = sync_subscriptions(traci.person, subscribedPersons, PERSON_SUBSCRIPTION_VARS)
            for vid in leftVehicles:
                globalPreviousPathDict.pop(vid, None)

            vehicleData = traci.vehicle.getAllSubscriptionResults()
            personData = traci.person.getAllSubscriptionResults()


            # ==============================
            # Send Data from SUMO to Unity
            # ==============================

            # ----====Vehicles====----

            # do not get confused by the name vehicle list. this should be actor list ;)
            vehicleList = list()
            # Get common vehicles
            for id in vehicleIdList:

                if id == "bike1":
                    # lookaheadPos = (0,0)
                    continue

                values = vehicleData.get(id)
                if not values:
                    continue  # no subscription data yet

                pos = values[tc.VAR_POSITION]
                rot = values[tc.VAR_ANGLE]
                rot = rot+180
                speed = values[tc.VAR_SPEED]
                signals = values[tc.VAR_SIGNALS]
                vehType = values[tc.VAR_VEHICLECLASS]
                current_lane = values[tc.VAR_LANE_ID]

                # get lookahaed point
                minLookaheadDistance = 7
                maxLookaheadDistance = 10
                numReferencePoints = 10
                referencePath = predict_future_position(id, current_lane, pos, speed, minLookaheadDistance, maxLookaheadDistance, numReferencePoints)
                lookaheadPos = referencePath[-1]  # unchanged behaviour for existing consumers

                isInsideVehicle = False

                stop_state = 0
                veh = SumoVehicle(id,pos,rot,speed,signals,vehType,lookaheadPos,stop_state, isInsideVehicle, referencePath)
                vehicleList.append(veh.__dict__)

            # ----====Persons====----
            # Get persons/pedestrians
            for id in personIdList:
                values = personData.get(id)
                if not values:
                    continue  # no subscription data yet

                pos = values[tc.VAR_POSITION]
                rot = values[tc.VAR_ANGLE]
                rot = rot-90
                speed = values[tc.VAR_SPEED]
                vehType = values[tc.VAR_VEHICLECLASS]
                signals = -1

                # not valid for car (todo implement pedestrian class)
                # Check if person is inside a vehicle (VAR_VEHICLE is the vehicle id, "" if walking)
                isInsideVehicle = values[tc.VAR_VEHICLE] != ""

                # Calculate lookahead point based on position and heading

                # Define lookahead distance
                lookahead_dist = 2.0  # 2 meters ahead

                # Calculate lookahead point along the SUMO heading (not the rotated `rot` sent to Unity)
                sumoAngle = values[tc.VAR_ANGLE]
                lookaheadPos = calculate_point_ahead(pos, sumoAngle, lookahead_dist)

                # Reference path: points evenly spaced along the heading up to the lookahead point
                numReferencePoints = 10
                referencePath = [calculate_point_ahead(pos, sumoAngle, lookahead_dist * (k + 1) / numReferencePoints)
                                 for k in range(numReferencePoints)]

                stop_state = 0
                veh = SumoVehicle(id,pos,rot,speed,signals,vehType,lookaheadPos,stop_state,isInsideVehicle,referencePath)
                vehicleList.append(veh.__dict__)


            # ----====TrafficLights====----
            # get tls
            junctionIDList = traci.trafficlight.getIDList()
            junctionList = list()
            for junctionID in junctionIDList:
                tlsStateAllStreams = traci.trafficlight.getRedYellowGreenState(junctionID)
                controlledLanes = traci.trafficlight.getControlledLanes(junctionID)
                tlsState = ''
                armPos = []
                last_edge = ''
                for i, lane in enumerate(controlledLanes): #Assumes simple signal plan, no priority left turning etc.
                    edge = lane.rsplit("_", 1)[0]  # lane id = <edge id>_<lane index>, index may have >1 digit
                    if edge != last_edge:
                        last_edge = edge
                        try:
                            armPos.append(traci.lane.getShape(traci.trafficlight.getControlledLinks(junctionID)[i][0][2])[0])
                            tlsState += tlsStateAllStreams[i] # tlsState a string with with one Char for each arm
                        except:
                            traci.simulation.writeMessage('Cant find lane since pedestrian crossing')
                tls = TrafficLight(tlsState)
                jxn = Junction(junctionID,traci.junction.getPosition(junctionID),traci.trafficlight.getPhase(junctionID),tlsState,armPos)
                junctionList.append(jxn.__dict__)




            sumoSimStep = SumoSimulationStepInfo(simulationTime,vehicleList,junctionList).__dict__
            server.messageToSend = json.dumps(sumoSimStep)

            # ====================================
            # Receive Values from SUMO to Unity
            # ====================================
            # moveToXY must be applied every step (otherwise SUMO drives the vehicle itself),
            # so the last received message is re-applied. Skip until Unity sent something.
            if server.messageReceived:
                try:
                    msg = json.loads(server.messageReceived)
                    edgeID = ""
                    laneVal = 1
                    x = msg["positionX"]
                    y = msg["positionY"]
                    angleVal = msg["rotation"]+90
                    keepRouteVal = 2
                    matchThresholdVal = 100
                    traci.vehicle.moveToXY(msg["id"], edgeID, laneVal, x, y, angleVal, keepRoute=keepRouteVal, matchThreshold=matchThresholdVal)
                except Exception as e:
                    print("Error: ", str(e))

            # Sleep only for the rest of the time step so one loop takes dt
            execution_time = time.time() - start_time
            temp_dt = dt - execution_time

            if temp_dt < 0:
                print(f"Warning: Execution time exceeds the specified time step. temp_dt: {temp_dt}")
                temp_dt = 0

            if step % LOG_EVERY_N_STEPS == 0:
                print("Step:", step, "Time:", simulationTime, "Execution Time:", execution_time, "Temp DT:", temp_dt)

            # like time.sleep, but returns immediately when a shutdown is requested
            server.stop_event.wait(temp_dt)
    finally:
        # Always shut SUMO down, also when the loop dies with an exception;
        # otherwise the sumo process keeps running and holds its port.
        try:
            traci.close()
        except Exception:
            pass
        # If the simulation ended on its own (or crashed), close the Unity connection too
        server.stop()
        print("Simulation stopped.")

def ServerStarted(server):
    if(debugWithoutUntiy):
        pass
    else:
        print("Waiting for Unity...")
        while not server.is_connected():
            if server.is_stopped():
                return  # shutdown requested before Unity connected
            time.sleep(0.1)
    TraciServer(server, SUMO_CFG_PATH, dt, USE_SUMO_GUI)

def parse_arguments():
    parser = argparse.ArgumentParser(description='SUMO-Unity Bridge Server')
    parser.add_argument('--sumocfg_path', 
                        type=str,
                        required=True,
                        help='Path to the SUMO configuration file')
    parser.add_argument('--dt', 
                       type=float, 
                       required=True,
                       help='Simulation timestep in seconds')
    parser.add_argument('--gui', 
                        action='store_true', 
                        help='Run SUMO with GUI')
    return parser.parse_args()

# ---=========---
#      MAIN
# ---=========---
if __name__ == '__main__':
    args = parse_arguments()
    # dt must be aligned with the unity simulation
    dt = args.dt
    USE_SUMO_GUI = args.gui
    SUMO_CFG_PATH = args.sumocfg_path

    server = SocketServerSimple("127.0.0.1", 25001, dt)
    server.messageToSend = "default"

    thread1 = threading.Thread(target=server.start, name="UnitySocket")
    thread1.start()

    thread2 = threading.Thread(target=ServerStarted, args=(server,), name="TraCI")
    thread2.start()

    # Keep the main thread alive so Ctrl+C is received here, then shut both threads down.
    # join() with a timeout, because a plain join() blocks Ctrl+C on Windows.
    try:
        while thread1.is_alive() or thread2.is_alive():
            thread1.join(0.5)
            thread2.join(0.5)
    except KeyboardInterrupt:
        print("Ctrl+C received, shutting down...")
        server.stop()
        thread1.join(5)
        thread2.join(5)
