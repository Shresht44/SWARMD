"""How one drone flies: limits, steering, avoidance and neighbour lookup."""
import math
from collections import defaultdict

from pygame.math import Vector2 as V

import radio

W, H, N = 1000, 700, 15
# A small quadcopter, at 10 px = 1 m.
MAX_SPEED = 100.0         # 10 m/s
MAX_ACC = 40.0            # 4 m/s2; also limits how tightly a drone can turn
MANUAL_CRUISE = 50.0      # flocking and formation speed, 5 m/s
MANUAL_LOOK_AHEAD = 2.0
LOOK_AHEAD = 1.5          # seconds of closest-approach prediction
COMM_RANGE, SAFE_DIST = 150.0, 35.0
HIT_DIST = 14.0

# Survey-area setup (Stage 2.2.1 / 2.2.2)
MIN_SURVEY_SIZE = 80

# Waypoint tracking: the drone must be both close to a waypoint and nearly
# stationary before it advances. Braking speed is derived from distance.
WAYPOINT_ARRIVAL = 14.0
WAYPOINT_ARRIVAL_SPEED = 9.0
WAYPOINT_MAX_SPEED = 70.0      # survey cruise, 7 m/s
WAYPOINT_RESPONSE = 3.2
WAYPOINT_BRAKE_ACCEL = 25.0    # below MAX_ACC, leaving room to correct

# Desired minimum separation used by predictive local safety sensing.
SEPARATION_RADIUS = SAFE_DIST
DOCK = V(150, 350)        # every drone takes off and lands here
AVOID_TRIGGER = 78.0      # manual modes ignore drones farther than this
# During missions, avoidance acts only on a real conflict, so routes hold.
MISSION_AVOID_DIST = 28.0


def slot_position(slot, target):
    """Where V-formation slot `slot` sits for a given target."""
    row, side = (slot + 1) // 2, 1 if slot % 2 else -1
    return target + V(-40 * row, 35 * row * side)


def predicted_offset(relative_pos, relative_vel, horizon):
    """Where a neighbour will be, relative to us, at its closest approach."""
    speed_sq = relative_vel.length_squared()
    t = 0.0
    if speed_sq > 1e-8:
        t = max(0.0, min(horizon, -relative_pos.dot(relative_vel) / speed_sq))
    return relative_pos + relative_vel * t


def mission_avoidance(drone, others):
    """Tight avoidance, so survey routes hold."""
    # Local predictive safety sensing is independent of lossy radio memory.
    # It only acts if a neighbour is, or is about to be, inside `radius`.
    radius = MISSION_AVOID_DIST
    safety = V()
    for other in others:
        relative_pos = other.pos - drone.pos
        current = relative_pos.length()
        if current <= 1e-6:
            continue
        predicted = predicted_offset(relative_pos, other.vel - drone.vel, LOOK_AHEAD)
        risk = min(predicted.length(), current)
        if risk >= radius:
            continue
        away = -predicted if predicted.length_squared() > 1e-6 else -relative_pos
        away.normalize_ip()
        # Small right-hand turn so head-on pairs don't stall face to face.
        side = V(-relative_pos.y, relative_pos.x) / current
        urgency = (radius - risk) / radius
        safety += (away + side * 0.4) * (80.0 + 220.0 * urgency)

    if safety.length_squared() > MAX_ACC ** 2:
        safety.scale_to_length(MAX_ACC)
    return safety


def manual_avoidance(drone, others):
    """Wider avoidance for flocking and formation changes."""
    # Local predictive safety sensing is independent of lossy radio memory.
    safety = V()
    trigger_radius = AVOID_TRIGGER
    trigger_sq = trigger_radius * trigger_radius

    for other in others:
        relative_pos = other.pos - drone.pos
        distance_sq = relative_pos.length_squared()
        if distance_sq <= 1e-8 or distance_sq >= trigger_sq:
            continue

        predicted = predicted_offset(relative_pos, other.vel - drone.vel,
                                     MANUAL_LOOK_AHEAD)
        predicted_sq = predicted.length_squared()
        if predicted_sq >= trigger_sq and distance_sq >= SEPARATION_RADIUS ** 2:
            continue

        away = -predicted
        if away.length_squared() <= 1e-8:
            away = -relative_pos
        away_dist = max(away.length(), 1e-6)
        predicted_dist = math.sqrt(predicted_sq)
        current_dist = math.sqrt(distance_sq)
        risk_dist = min(predicted_dist, current_dist)
        urgency = max(0.0, (trigger_radius - risk_dist) / trigger_radius)
        magnitude = 190.0 * urgency * urgency

        if distance_sq < SEPARATION_RADIUS ** 2:
            magnitude = max(magnitude, 150.0 + 50.0 *
                (SEPARATION_RADIUS - current_dist) / SEPARATION_RADIUS)

        safety += away * (magnitude / away_dist)

    if safety.length_squared() > MAX_ACC ** 2:
        safety.scale_to_length(MAX_ACC)
    return safety


def dock_pad(i):
    """Drone i's landing spot at the docking station: 3 wide, 55 px apart."""
    return DOCK + V((i % 3 - 1) * 55, (i // 3 - 2) * 55)


def navigate(drone, target, formation, waypoint_mode):
    """The acceleration that would take `drone` where it is meant to go.

    Knows nothing about collisions; `Drone.control` deals with those.
    """
    if waypoint_mode:
        offset = target - drone.estimate
        distance_sq = offset.length_squared()
        if distance_sq > 1e-8:
            distance = math.sqrt(distance_sq)
            braking_distance = max(distance - WAYPOINT_ARRIVAL, 0.0)
            braking_speed = math.sqrt(2.0 * WAYPOINT_BRAKE_ACCEL * braking_distance)
            desired_speed = min(WAYPOINT_MAX_SPEED, braking_speed)
            desired_velocity = offset * (desired_speed / distance)
        else:
            desired_velocity = V()
        acc = (desired_velocity - drone.vel) * WAYPOINT_RESPONSE
    elif formation:
        slot = slot_position(drone.slot, target)
        acc = (slot - drone.estimate) * 2.0 - drone.vel * 2.0
    else:
        acc = (target - drone.estimate) * 0.6 - drone.vel * 0.5
        if drone.memory:
            count = len(drone.memory)
            centre = sum((p for p, _ in drone.memory.values()), V()) / count
            heading = sum((v for _, v in drone.memory.values()), V()) / count
            acc += (centre - drone.estimate) * 0.5
            acc += (heading - drone.vel)
    return acc


class Drone:
    def __init__(self, i):
        self.id = i
        self.pad = dock_pad(i)
        self.pos = V(self.pad)
        self.vel = V()
        self.gps_error = V()
        self.estimate = V(self.pos)      # what the drone believes; see gps.py
        self.fix_timer = 0.0
        self.slot = i
        self.wind_estimate = V()     # what the drone has learned to push against
        self.alive = True
        self.memory = {}  # neighbour id -> (last known position, velocity)
        self.route = ()   # immutable tuple: fixed marker coordinates per mission
        self.waypoint_index = 0
        self.navigation_complete = False

    def set_route(self, waypoints):
        self.route = tuple(V(point) for point in waypoints)
        self.waypoint_index = 0
        self.navigation_complete = not self.route

    def advance_waypoint(self):
        """Advance only after entering the arrival radius at low speed."""
        if self.navigation_complete:
            return False
        waypoint = self.route[self.waypoint_index]
        if (self.estimate.distance_squared_to(waypoint) <= WAYPOINT_ARRIVAL ** 2
                and self.vel.length_squared() <= WAYPOINT_ARRIVAL_SPEED ** 2):
            self.waypoint_index += 1
            if self.waypoint_index >= len(self.route):
                self.navigation_complete = True
            return True
        return False

    def current_waypoint(self):
        if self.navigation_complete:
            return None
        return self.route[self.waypoint_index]

    def receive(self, nearby, loss):
        radio.update_neighbour_table(self, nearby, COMM_RANGE, loss)

    def control(self, target, formation, waypoint_mode=False, safety_neighbours=()):
        """Where navigation wants to go, overruled by avoidance when needed."""
        acc = navigate(self, target, formation, waypoint_mode)
        avoid = mission_avoidance if waypoint_mode else manual_avoidance
        safety = avoid(self, safety_neighbours)
        if not waypoint_mode:
            # Don't steer for more speed than the drone can brake from.
            wanted = self.vel + acc * 0.5
            if wanted.length_squared() > MANUAL_CRUISE ** 2:
                wanted.scale_to_length(MANUAL_CRUISE)
                acc = (wanted - self.vel) / 0.5
        # Avoidance gets first call on the limited acceleration.
        spare = MAX_ACC - safety.length()
        if spare <= 0.01:                  # nothing left over
            acc = V()
        elif acc.length_squared() > spare ** 2:
            acc.scale_to_length(spare)
        acc += safety
        acc -= self.wind_estimate
        if acc.length_squared() > MAX_ACC ** 2:
            acc.scale_to_length(MAX_ACC)
        return acc

    def move(self, acceleration, dt, push=V()):
        self.vel += (acceleration + push) * dt
        # Like a real flight controller, learn the disturbance over about 0.5 s.
        self.wind_estimate += (push - self.wind_estimate) * min(1.0, 2.0 * dt)
        speed_sq = self.vel.length_squared()
        if speed_sq > MAX_SPEED * MAX_SPEED:
            self.vel.scale_to_length(MAX_SPEED)
        self.pos += self.vel * dt
        # Stay inside the window.
        if not 7 <= self.pos.x <= W - 7:
            self.pos.x, self.vel.x = max(7, min(W - 7, self.pos.x)), 0
        if not 7 <= self.pos.y <= H - 7:
            self.pos.y, self.vel.y = max(7, min(H - 7, self.pos.y)), 0


def build_grid(drones):
    """Build a uniform spatial hash; local queries avoid all-pairs scans."""
    grid = defaultdict(list)
    inv_cell = 1.0 / COMM_RANGE
    for drone in drones:
        cell = (int(drone.pos.x * inv_cell), int(drone.pos.y * inv_cell))
        grid[cell].append(drone)
    return grid


def neighbours(drone, grid):
    """Yield candidates from the 3 x 3 cells around this drone."""
    inv_cell = 1.0 / COMM_RANGE
    cx, cy = int(drone.pos.x * inv_cell), int(drone.pos.y * inv_cell)
    for x in (cx - 1, cx, cx + 1):
        for y in (cy - 1, cy, cy + 1):
            yield from grid.get((x, y), ())


def find_collisions(drones, grid):
    """Check collision pairs using the already-built current-position grid."""
    hit_sq = HIT_DIST * HIT_DIST
    return {
        (drone.id, other.id)
        for drone in drones
        for other in neighbours(drone, grid)
        if drone.id < other.id
        and drone.pos.distance_squared_to(other.pos) < hit_sq
    }


def assign_demo_routes(drones):
    """Create one fixed, spatially separated four-point loop per drone.

    Routes are placed within the drone's assigned grid cell. This is a
    navigation test route, not yet an area-coverage planner.
    """
    cols = 5
    cell_w, cell_h = W / cols, H / 3
    half_w = min(48.0, cell_w * 0.28)
    half_h = min(55.0, cell_h * 0.24)
    for drone in drones:
        col, row = drone.id % cols, drone.id // cols
        cx = (col + 0.5) * cell_w
        cy = (row + 0.5) * cell_h
        waypoints = (
            (cx + half_w, cy - half_h),
            (cx + half_w, cy + half_h),
            (cx - half_w, cy + half_h),
            (cx - half_w, cy - half_h),
        )
        drone.set_route(waypoints)


def assign_slots(drones, target):
    free = list(drones)
    for i in range(len(drones)):
        spot = slot_position(i, target)
        drone = min(free, key=lambda item: item.pos.distance_squared_to(spot))
        free.remove(drone)
        drone.slot = i
