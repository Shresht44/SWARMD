"""2D drone swarm simulator.

Controls
--------
Mouse click : move the shared target (flocking / formation modes)
Arrow keys  : nudge the shared target
F           : flocking / V-formation
L           : cycle packet loss (0, 30, 70 %)
M           : toggle waypoint mission on / off (progress is preserved)
R           : reset progress on the same fixed waypoint mission
C           : reset collision count
SPACE       : pause simulation
Esc         : quit

Waypoint markers and routes are fixed for the lifetime of a mission. Press R
explicitly to create a new mission.
"""
import math
import random
from collections import defaultdict

import pygame
from pygame.math import Vector2 as V

import radio
import render
from mission import SurveyMission

W, H, N = 1000, 700, 15
MAX_SPEED, MAX_ACC = 120.0, 200.0
COMM_RANGE, SAFE_DIST = 150.0, 35.0
HIT_DIST = 14.0

# Survey-area setup (Stage 2.2.1 / 2.2.2)
MIN_SURVEY_SIZE = 80
SURVEY_MARGIN = 12

# Waypoint tracking: the drone must be both close to a waypoint and nearly
# stationary before it advances. Braking speed is derived from distance.
WAYPOINT_ARRIVAL = 14.0
WAYPOINT_ARRIVAL_SPEED = 9.0
WAYPOINT_MAX_SPEED = 95.0
WAYPOINT_RESPONSE = 3.2
WAYPOINT_BRAKE_ACCEL = 150.0

# Desired minimum separation used by predictive local safety sensing.
SEPARATION_RADIUS = SAFE_DIST
# During missions, avoidance acts only on a real conflict, so routes hold.
MISSION_AVOID_DIST = 28.0
RADIO_RANGE = 250         # px (25 m); survey messages hop between drones


def slot_position(slot, target):
    """Where V-formation slot `slot` sits for a given target."""
    row, side = (slot + 1) // 2, 1 if slot % 2 else -1
    return target + V(-40 * row, 35 * row * side)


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
        relative_vel = other.vel - drone.vel
        speed_sq = relative_vel.length_squared()
        t_closest = 0.0
        if speed_sq > 1e-8:
            t_closest = max(0.0, min(1.0, -relative_pos.dot(relative_vel) / speed_sq))
        predicted = relative_pos + relative_vel * t_closest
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
    trigger_radius = 78.0
    trigger_sq = trigger_radius * trigger_radius
    horizon = 1.0

    for other in others:
        relative_pos = other.pos - drone.pos
        distance_sq = relative_pos.length_squared()
        if distance_sq <= 1e-8 or distance_sq >= trigger_sq:
            continue

        relative_vel = other.vel - drone.vel
        rel_speed_sq = relative_vel.length_squared()
        t_closest = 0.0
        if rel_speed_sq > 1e-8:
            t_closest = max(0.0, min(horizon,
                -relative_pos.dot(relative_vel) / rel_speed_sq))

        predicted = relative_pos + relative_vel * t_closest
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


class Drone:
    def __init__(self, i):
        self.id = i
        # Spread initial positions across a 5 x 3 grid. Each drone gets a
        # local test route in its own cell, avoiding an artificial pile-up of
        # all route markers around the same spawn region.
        cols = 5
        rows = 3
        col, row = i % cols, i // cols
        cell_w, cell_h = W / cols, H / rows
        self.pos = V(
            col * cell_w + cell_w * 0.5 + random.uniform(-18, 18),
            row * cell_h + cell_h * 0.5 + random.uniform(-18, 18),
        )
        self.vel = V()
        self.slot = i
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
        if (self.pos.distance_squared_to(waypoint) <= WAYPOINT_ARRIVAL ** 2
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
        if waypoint_mode:
            offset = target - self.pos
            distance_sq = offset.length_squared()
            if distance_sq > 1e-8:
                distance = math.sqrt(distance_sq)
                braking_distance = max(distance - WAYPOINT_ARRIVAL, 0.0)
                braking_speed = math.sqrt(2.0 * WAYPOINT_BRAKE_ACCEL * braking_distance)
                desired_speed = min(WAYPOINT_MAX_SPEED, braking_speed)
                desired_velocity = offset * (desired_speed / distance)
            else:
                desired_velocity = V()
            acc = (desired_velocity - self.vel) * WAYPOINT_RESPONSE
        elif formation:
            slot = slot_position(self.slot, target)
            acc = (slot - self.pos) * 2.0 - self.vel * 2.0
        else:
            acc = (target - self.pos) * 0.6 - self.vel * 0.5
            if self.memory:
                count = len(self.memory)
                centre = sum((p for p, _ in self.memory.values()), V()) / count
                heading = sum((v for _, v in self.memory.values()), V()) / count
                acc += (centre - self.pos) * 0.5
                acc += (heading - self.vel)

        avoid = mission_avoidance if waypoint_mode else manual_avoidance
        safety = avoid(self, safety_neighbours)
        acc += safety
        if acc.length_squared() > MAX_ACC ** 2:
            acc.scale_to_length(MAX_ACC)
        return acc

    def move(self, acceleration, dt):
        self.vel += acceleration * dt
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


class Swarm:
    """The whole simulation, with no window or keyboard.

    Commands are ignored when they don't apply to the current mode.
    """

    def __init__(self, count=N, radio_range=RADIO_RANGE):
        self.radio_range = radio_range
        self.drones = [Drone(i) for i in range(count)]
        self.target = V(W / 2, H / 2)
        self.formation = False
        self.in_mission = False
        self.survey_mission = False
        self.hits = 0
        self.mission = None
        self._losses, self._loss_index = (0.0, 0.3, 0.7), 0
        self._touching = find_collisions(self.drones, build_grid(self.drones))

    @property
    def loss(self):
        return self._losses[self._loss_index]

    @property
    def flying(self):
        """In a mission, drones without a route stay landed."""
        return [d for d in self.drones
                if d.alive and (d.route or not self.in_mission)]

    def kill(self, drone_id):
        """Drop a drone out of the sky. It stays down until the program restarts."""
        drone = self.drones[drone_id]
        drone.alive = False
        drone.vel = V()
        drone.memory = {}

    @property
    def has_routes(self):
        return any(d.route for d in self.drones)

    def set_target(self, point):
        if not self.in_mission:
            self.target = V(point)

    def toggle_formation(self):
        if not self.in_mission:
            self.formation = not self.formation
            if self.formation:
                assign_slots([d for d in self.drones if d.alive], self.target)

    def start_survey(self, area):
        if not self.in_mission:
            self.mission = SurveyMission(self.drones, area, self.radio_range)
            self.survey_mission = self.in_mission = True

    # What the current (or last) survey knows.
    @property
    def coverage(self):
        return self.mission.coverage if self.mission else 0.0

    @property
    def survey_done(self):
        return bool(self.mission) and self.mission.done

    @property
    def owners(self):
        return self.mission.owners if self.mission else {}

    @property
    def choosing(self):
        return bool(self.mission) and self.mission.choosing

    @property
    def lost(self):
        return self.mission.lost if self.mission else set()

    @property
    def strips_done(self):
        return self.mission.strips_done if self.mission else (0, 0)

    @property
    def finished(self):
        return bool(self.mission) and self.mission.finished

    def toggle_mission(self):
        if not (self.in_mission or self.has_routes or self.survey_mission):
            assign_demo_routes(self.drones)
        self.in_mission = not self.in_mission

    def restart_mission(self):
        if self.survey_mission:               # deploy the survivors afresh
            self.in_mission = False
            self.start_survey(self.mission.area)
            return
        if not self.has_routes:
            assign_demo_routes(self.drones)
            self.survey_mission = False
        else:
            for d in self.drones:
                d.waypoint_index = 0
                d.navigation_complete = not d.route
        self.in_mission = True

    def cycle_loss(self):
        self._loss_index = (self._loss_index + 1) % len(self._losses)

    def reset_hits(self):
        self.hits = 0

    def update(self, dt):
        """Advance one tick: radio, steering, movement, collision count."""
        if self.in_mission and self.survey_mission:
            self.mission.coordinate(dt, self.loss)
        flying = self.flying
        grid = build_grid(flying)
        for d in flying:
            d.receive(neighbours(d, grid), self.loss)

        accelerations = []
        for d in flying:
            near = tuple(o for o in neighbours(d, grid)
                         if o.id != d.id
                         and d.pos.distance_squared_to(o.pos) < 78.0 ** 2)
            destination = self.target
            if self.in_mission:
                d.advance_waypoint()
                waypoint = d.current_waypoint()
                destination = waypoint if waypoint is not None else d.pos
            accelerations.append(
                d.control(destination, self.formation, self.in_mission, near))
        for d, acceleration in zip(flying, accelerations):
            d.move(acceleration, dt)
        if self.in_mission and self.survey_mission:
            self.mission.paint(flying)

        contacts = find_collisions(flying, build_grid(flying))
        self.hits += len(contacts - self._touching)
        self._touching = contacts


def main():
    pygame.init()
    screen = pygame.display.set_mode((W, H))
    pygame.display.set_caption("SWARMD - 2D autonomous swarm")
    font = pygame.font.SysFont(None, 24)
    clock = pygame.time.Clock()
    swarm = Swarm()
    paused = False
    area_edit_mode = False
    survey_area = None
    partition_preview = False
    drag_start = None
    drag_current = None

    running = True
    while running:
        dt = min(clock.tick(60) / 1000.0, 0.05)
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                running = False
            elif (event.type == pygame.MOUSEBUTTONDOWN and swarm.in_mission
                  and event.button == 1):
                for drone in swarm.flying:
                    if drone.pos.distance_to(event.pos) <= 12:
                        swarm.kill(drone.id)
                        break
            elif event.type == pygame.MOUSEBUTTONDOWN and not swarm.in_mission:
                if area_edit_mode and event.button == 1:
                    drag_start = V(event.pos)
                    drag_current = V(event.pos)
                elif not area_edit_mode and event.button == 1:
                    swarm.set_target(event.pos)
            elif event.type == pygame.MOUSEMOTION and drag_start is not None:
                drag_current = V(event.pos)
            elif event.type == pygame.MOUSEBUTTONUP and event.button == 1 and drag_start is not None:
                drag_current = V(event.pos)
                left = max(0, min(drag_start.x, drag_current.x))
                top = max(0, min(drag_start.y, drag_current.y))
                right = min(W, max(drag_start.x, drag_current.x))
                bottom = min(H, max(drag_start.y, drag_current.y))
                if right - left >= MIN_SURVEY_SIZE and bottom - top >= MIN_SURVEY_SIZE:
                    survey_area = pygame.Rect(round(left), round(top),
                                              round(right - left), round(bottom - top))
                    partition_preview = False
                drag_start = None
                drag_current = None
            elif event.type == pygame.KEYDOWN:
                if event.key == pygame.K_ESCAPE:
                    running = False
                elif event.key == pygame.K_f:
                    swarm.toggle_formation()
                elif event.key == pygame.K_a and not swarm.in_mission:
                    area_edit_mode = not area_edit_mode
                    drag_start = None
                    drag_current = None
                elif event.key == pygame.K_p and not swarm.in_mission:
                    if survey_area is not None:
                        partition_preview = not partition_preview
                elif event.key == pygame.K_m:
                    area_edit_mode = False
                    drag_start = drag_current = None
                    swarm.toggle_mission()
                elif event.key == pygame.K_s:
                    if survey_area is not None and not swarm.in_mission:
                        swarm.start_survey(survey_area)
                        area_edit_mode = False
                elif event.key == pygame.K_r:
                    swarm.restart_mission()
                elif event.key == pygame.K_l:
                    swarm.cycle_loss()
                elif event.key == pygame.K_SPACE:
                    paused = not paused
                elif event.key == pygame.K_c:
                    swarm.reset_hits()

        keys = pygame.key.get_pressed()
        nudge = V(keys[pygame.K_RIGHT] - keys[pygame.K_LEFT],
                  keys[pygame.K_DOWN] - keys[pygame.K_UP]) * 200.0 * dt
        swarm.set_target(swarm.target + nudge)

        if not paused:
            swarm.update(dt)

        render.draw(screen, font, swarm, render.View(
            area_edit_mode, survey_area, partition_preview,
            drag_start, drag_current))
        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()
