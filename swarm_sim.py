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

from coordination import Teammate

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
SENSOR_RADIUS = 20
COVER_CELL = 5            # coverage is measured on a grid of this size
MIN_STRIP_WIDTH = 90      # one drone per this much survey width
SURVEY_DONE_AT = 95.0     # percent covered
MAX_LANE_GAP = 36         # under twice the sensor radius, so passes overlap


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
        # Keep only reachable neighbours. A dropped packet keeps the last known
        # state until a new one arrives or the neighbour leaves radio range.
        old_memory = self.memory
        new_memory = {}
        range_sq = COMM_RANGE * COMM_RANGE
        for other in nearby:
            if other.id == self.id or self.pos.distance_squared_to(other.pos) > range_sq:
                continue
            if random.random() >= loss:
                new_memory[other.id] = (V(other.pos), V(other.vel))
            elif other.id in old_memory:
                new_memory[other.id] = old_memory[other.id]
        self.memory = new_memory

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


def drones_for_area(area, available=N):
    return max(1, min(available, int(area.width // MIN_STRIP_WIDTH)))


def assign_survey_routes(drones, area):
    """Deploy only as many drones as the area has room for, one per strip.

    The closest drones are picked and matched to strips from left to right,
    which keeps their paths to the strips from crossing much.
    """
    count = drones_for_area(area, len(drones))
    strip_width = area.width / count
    margin_y = min(14.0, area.height * 0.08)
    top, bottom = area.top + margin_y, area.bottom - margin_y
    centre = V(area.center)
    chosen = sorted(drones, key=lambda d: (d.pos.distance_squared_to(centre), d.id))[:count]
    chosen.sort(key=lambda d: (d.pos.x, d.id))

    for drone in drones:
        drone.set_route(())
        drone.memory = {}
        drone.vel = V()

    for index, drone in enumerate(chosen):
        left = area.left + index * strip_width
        points = []
        lanes = max(3, math.ceil(strip_width / MAX_LANE_GAP))
        for lane in range(lanes):
            x = left + (lane + 0.5) * strip_width / lanes
            ends = (top, bottom) if lane % 2 == 0 else (bottom, top)
            points += [(x, ends[0]), (x, ends[1])]
        if drone.pos.distance_squared_to(points[-1]) < drone.pos.distance_squared_to(points[0]):
            points.reverse()
        drone.set_route(points)
        drone.survey_strip = index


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

    def __init__(self, count=N):
        self.drones = [Drone(i) for i in range(count)]
        self.target = V(W / 2, H / 2)
        self.formation = False
        self.in_mission = False
        self.survey_mission = False
        self.hits = 0
        self._area = None
        self._cells, self.covered = 0, set()
        self._team, self._strips, self._flown = {}, {}, {}
        self._clock = 0.0
        self._losses, self._loss_index = (0.0, 0.3, 0.7), 0
        self._touching = find_collisions(self.drones, build_grid(self.drones))

    @property
    def coverage(self):
        """Percentage of the survey area a sensor has passed over."""
        return 100.0 * len(self.covered) / self._cells if self._cells else 0.0

    @property
    def survey_done(self):
        return self.coverage >= SURVEY_DONE_AT

    def _paint(self, drone):
        area, size, reach = self._area, COVER_CELL, SENSOR_RADIUS
        x, y = drone.pos.x - area.left, drone.pos.y - area.top
        cols, rows = math.ceil(area.width / size), math.ceil(area.height / size)
        for i in range(max(0, int((x - reach) // size)),
                       min(cols, int((x + reach) // size) + 1)):
            for j in range(max(0, int((y - reach) // size)),
                           min(rows, int((y + reach) // size) + 1)):
                if ((i + 0.5) * size - x) ** 2 + ((j + 0.5) * size - y) ** 2 <= reach ** 2:
                    self.covered.add((i, j))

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
            for d in self.drones:
                d.set_route(())
            assign_survey_routes([d for d in self.drones if d.alive], area)
            self.survey_mission = self.in_mission = True
            self._area = pygame.Rect(area)
            self._cells = (math.ceil(area.width / COVER_CELL)
                           * math.ceil(area.height / COVER_CELL))
            self.covered = set()
            self._brief_team()

    def _brief_team(self):
        """Give each deployed drone its strip and the list of all strips."""
        deployed = [d for d in self.drones if d.route]
        self._strips = {d.survey_strip: [tuple(p) for p in d.route] for d in deployed}
        self._team = {d.id: Teammate(d.id, d.survey_strip, self._strips)
                      for d in deployed}
        self._flown = {d.id: d.survey_strip for d in deployed}

    @property
    def lost(self):
        """Drones that any surviving teammate presumes dead."""
        return {i for me, mate in self._team.items()
                if self.drones[me].alive for i in mate.lost}

    @property
    def strips_done(self):
        done = set().union(*(m.done for m in self._team.values()))
        return len(done), len(self._strips)

    @property
    def finished(self):
        done, total = self.strips_done
        return total > 0 and done == total

    def _coordinate(self, flying, dt):
        """Exchange heartbeats, then let each drone decide what to fly."""
        self._clock += dt
        beats = [self._team[d.id].heartbeat() for d in flying]
        for d in flying:
            for beat in beats:        # relayed, so range doesn't limit delivery
                if beat.sender != d.id and random.random() >= self.loss:
                    self._team[d.id].hear(beat, self._clock)
        for d in flying:
            mate, strip = self._team[d.id], self._flown[d.id]
            if strip is not None and d.navigation_complete:
                mate.finish(strip)
            left = [d.pos, *d.route[d.waypoint_index:]]
            workload = sum(a.distance_to(b) for a, b in zip(left, left[1:]))
            mate.decide(self._clock, tuple(d.pos), workload)
            if strip not in mate.jobs:
                self._fly_next(d, mate)

    def _fly_next(self, drone, mate):
        strip = min(mate.jobs, key=mate.jobs.get, default=None)
        if strip is None:
            if self._flown[drone.id] is not None:
                drone.set_route((drone.pos,))       # hold here
        else:
            points = [V(p) for p in self._strips[strip]]
            if drone.pos.distance_to(points[-1]) < drone.pos.distance_to(points[0]):
                points.reverse()
            drone.set_route(points)
        self._flown[drone.id] = strip

    def toggle_mission(self):
        if not self.in_mission and not self.has_routes:
            assign_demo_routes(self.drones)
        self.in_mission = not self.in_mission

    def restart_mission(self):
        if self.survey_mission:               # deploy the survivors afresh
            self.in_mission = False
            self.start_survey(self._area)
            return
        if not self.has_routes:
            assign_demo_routes(self.drones)
            self.survey_mission = False
        else:
            for d in self.drones:
                d.waypoint_index = 0
                d.navigation_complete = not d.route
        self.in_mission = True
        self.covered = set()

    def cycle_loss(self):
        self._loss_index = (self._loss_index + 1) % len(self._losses)

    def reset_hits(self):
        self.hits = 0

    def update(self, dt):
        """Advance one tick: radio, steering, movement, collision count."""
        flying = self.flying
        if self.in_mission and self.survey_mission:
            self._coordinate(flying, dt)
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
            for d in flying:
                if d.waypoint_index:      # past its first marker
                    self._paint(d)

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
    drones = swarm.drones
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

        waypoint_mode = swarm.in_mission   # read-only, for drawing

        screen.fill((15, 18, 28))
        if swarm.survey_mission and survey_area is not None:
            for i, j in swarm.covered:
                screen.fill((30, 70, 55), (swarm._area.left + i * COVER_CELL,
                                           swarm._area.top + j * COVER_CELL,
                                           COVER_CELL, COVER_CELL))

        # Survey geometry is a planning overlay only at this milestone.
        # The existing waypoint mission and flight controller are unchanged.
        if survey_area is not None:
            pygame.draw.rect(screen, (80, 190, 220), survey_area, 2)
            if partition_preview:
                count = drones_for_area(survey_area, len(drones))
                strip_w = survey_area.width / count
                for i in range(count):
                    x = round(survey_area.left + i * strip_w)
                    strip = pygame.Rect(x, survey_area.top,
                                        max(1, round(strip_w)), survey_area.height)
                    pygame.draw.rect(screen, (65, 115, 145), strip, 1)
                    label = font.render(str(i + 1), True, (175, 210, 225))
                    screen.blit(label, (strip.centerx - label.get_width() // 2,
                                        survey_area.top + 6))
        if drag_start is not None and drag_current is not None:
            preview = pygame.Rect(round(min(drag_start.x, drag_current.x)),
                                  round(min(drag_start.y, drag_current.y)),
                                  round(abs(drag_current.x - drag_start.x)),
                                  round(abs(drag_current.y - drag_start.y)))
            pygame.draw.rect(screen, (255, 220, 100), preview, 2)

        if waypoint_mode:
            # Draw the immutable complete route. Completed markers remain
            # visible; only their colour changes as progress is made.
            for drone in drones:
                if len(drone.route) > 1:
                    pygame.draw.lines(screen, (65, 85, 115), False, drone.route, 1)
                for index, point in enumerate(drone.route):
                    if index < drone.waypoint_index:
                        colour = (75, 185, 125)
                    elif index == drone.waypoint_index and not drone.navigation_complete:
                        colour = (255, 210, 90)
                    else:
                        colour = (100, 115, 145)
                    pygame.draw.circle(screen, colour, (round(point.x), round(point.y)), 5, 1)

        for drone in swarm.flying:
            for neighbour_id in drone.memory:
                pygame.draw.line(screen, (45, 60, 90), drone.pos,
                                 drones[neighbour_id].pos)

        for drone in drones:
            if not drone.alive:                  # wreck: a red cross
                x, y = drone.pos
                for dx in (-6, 6):
                    pygame.draw.line(screen, (230, 80, 80),
                                     (x - dx, y - 6), (x + dx, y + 6), 3)
                continue
            if waypoint_mode and not drone.route:
                colour = (90, 90, 100)          # landed, not deployed
            elif waypoint_mode and drone.navigation_complete:
                colour = (110, 235, 160)
            else:
                colour = (90, 200, 255)
            pygame.draw.circle(screen, colour,
                               (round(drone.pos.x), round(drone.pos.y)), 7)
            endpoint = drone.pos + drone.vel * 0.15
            pygame.draw.line(screen, (255, 255, 255), drone.pos, endpoint, 2)

        if not waypoint_mode:
            pygame.draw.circle(screen, (255, 90, 90), swarm.target, 8, 2)

        if waypoint_mode:
            flying = swarm.flying
            completed = sum(drone.navigation_complete for drone in flying)
            mission_name = "Survey" if swarm.survey_mission else "Waypoint"
            progress = f"{completed}/{len(flying)} routes finished"
            if swarm.survey_mission:
                done, total = swarm.strips_done
                progress = f"{done}/{total} strips, {len(swarm.lost)} lost"
                if swarm.survey_done:
                    progress += ", area DONE"
                elif swarm.finished:
                    progress += ", area INCOMPLETE"
            mode_text = (f"{mission_name} mission {progress} "
                         "| M: exit mission | R: restart mission")
        else:
            mode_text = ("Manual mode - V-formation" if swarm.formation
                         else "Manual mode - Flocking")
            if any(drone.route for drone in drones):
                mode_text += " | M: resume mission"
        if area_edit_mode:
            mode_text = "Survey-area selection: drag left mouse to draw rectangle | A: exit"
        elif survey_area is not None:
            mode_text += " | A: draw area | P: preview strips | S: start survey"
        else:
            mode_text += " | A: define survey area"
        screen.blit(font.render(mode_text, True, (220, 220, 220)), (10, 10))
        status = (f"packet loss {int(swarm.loss * 100)}% | collisions {swarm.hits} "
                  "| F, L, M, R, C, A, P, S, SPACE, click drone in mission = kill")
        if swarm.survey_mission:
            status = f"covered {swarm.coverage:.0f}% | " + status
        screen.blit(font.render(status, True, (170, 170, 185)), (10, 32))
        pygame.display.flip()

    pygame.quit()


if __name__ == "__main__":
    main()
