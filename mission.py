"""One survey from briefing to finish: strips, team, takeover and coverage."""
import math
from dataclasses import dataclass
from enum import Enum, auto
from typing import Optional

import pygame
from pygame.math import Vector2 as V

import radio
from coordination import LAUNCH_TIME, Teammate

PIXELS_PER_METRE = 10
AREA_PER_DRONE = 400      # square metres
SENSOR_RADIUS = 20
COVER_CELL = 5            # coverage is measured on a grid of this size
MIN_STRIP_WIDTH = 90      # one drone per this much survey width
SURVEY_DONE_AT = 95.0     # percent covered
MAX_LANE_GAP = 36         # under twice the sensor radius, so passes overlap


def area_m2(area):
    return area.width * area.height / PIXELS_PER_METRE ** 2


def drones_for_area(area, available=15):
    """One drone per AREA_PER_DRONE, limited by how many strips fit across."""
    wanted = math.ceil(area_m2(area) / AREA_PER_DRONE)
    fits = int(area.width // MIN_STRIP_WIDTH)
    return max(1, min(available, wanted, fits))


def plan_strips(area, count, lane_gap):
    """Cut the area into `count` strips, each with a lawnmower path."""
    strip_width = area.width / count
    lanes = max(3, math.ceil(strip_width / lane_gap))
    margin_y = min(3.0, area.height * 0.08)     # drones turn up to 14 px early
    ends = (area.top + margin_y, area.bottom - margin_y)
    strips = {}
    for index in range(count):
        points = []
        for lane in range(lanes):
            x = area.left + index * strip_width + (lane + 0.5) * strip_width / lanes
            first, last = ends if lane % 2 == 0 else ends[::-1]
            points += [(x, first), (x, last)]
        strips[index] = points
    return strips


PAD_RADIUS = 18          # px: this close to its pad counts as landed
ESCORT_GAP = 35          # px between drones escorting a takeover


GPS_LANE_GAP = 16          # tighter lanes make up for position error


class Phase(Enum):
    TRANSIT = auto()      # flying to, or waiting at, its first marker
    SWEEP = auto()        # surveying its strip
    IDLE = auto()         # no strip: waiting, escorting or going home


@dataclass
class Task:
    """What one drone is doing right now. The only record of it."""
    phase: Phase = Phase.IDLE
    strip: Optional[int] = None


class SurveyMission:
    def __init__(self, drones, area, radio_range, noisy_gps=False):
        self.drones, self.radio_range = drones, radio_range
        self.area = pygame.Rect(area)
        live = [d for d in drones if d.alive]
        self._strips = plan_strips(area, drones_for_area(area, len(live)),
                                   GPS_LANE_GAP if noisy_gps else MAX_LANE_GAP)
        for d in drones:
            d.set_route(())
            d.memory, d.vel = {}, V()
        self._team = {d.id: Teammate(d.id, self._strips, len(live), radio_range,
                                    tuple(self.area.center)) for d in live}
        self._tasks = {i: Task() for i in self._team}
        self._clock = 0.0
        self._cells = (math.ceil(area.width / COVER_CELL)
                       * math.ceil(area.height / COVER_CELL))
        self.covered = set()

    @property
    def coverage(self):
        """Percentage of the survey area a sensor has passed over."""
        return 100.0 * len(self.covered) / self._cells if self._cells else 0.0

    @property
    def done(self):
        return self.coverage >= SURVEY_DONE_AT

    @property
    def owners(self):
        """Which strips each live drone currently holds."""
        return {i: sorted(m.jobs) for i, m in self._team.items()
                if m.jobs and self.drones[i].alive}

    @property
    def choosing(self):
        return self._clock < LAUNCH_TIME

    @property
    def lost(self):
        """Drones that any surviving teammate presumes dead."""
        return {i for me, mate in self._team.items()
                if self.drones[me].alive and not mate.spare for i in mate.lost}

    @property
    def strips_done(self):
        done = set().union(*(m.done for m in self._team.values()))
        return len(done), len(self._strips)

    @property
    def finished(self):
        done, total = self.strips_done
        return total > 0 and done == total

    @staticmethod
    def _to_fly(drone):
        left = [drone.estimate, *drone.route[drone.waypoint_index:]]
        return sum(a.distance_to(b) for a, b in zip(left, left[1:]))

    @property
    def out_of_contact(self):
        """Silent drones that teammates still expect back."""
        return {i for me, mate in self._team.items()
                if self.drones[me].alive and not mate.spare
                for i in mate.out_of_contact}

    def coordinate(self, dt, loss):
        """Exchange heartbeats, then let each drone decide what to do."""
        self._clock += dt
        team = [d for d in self.drones if d.alive and d.id in self._team]
        beats = [self._team[d.id].heartbeat(tuple(d.estimate), self._to_fly(d))
                 for d in team]
        for d, beat in radio.relay(beats, team, self.radio_range, loss):
            self._team[d.id].hear(beat, self._clock)
        for d in team:
            mate, task = self._team[d.id], self._tasks[d.id]
            if d.navigation_complete:
                if task.phase is Phase.SWEEP:
                    mate.finish(task.strip)
                elif task.phase is Phase.TRANSIT:     # at the first marker
                    mate.arrive()
                    if mate.all_ready():
                        self._sweep(d, task.strip)
            mate.decide(self._clock, tuple(d.estimate), self._to_fly(d))
            if self.choosing:
                continue
            if mate.spare:
                self._stand_down(d)
                continue
            if mate.jobs:
                if task.strip not in mate.jobs:
                    self._take(d, mate)
            else:
                self._idle(d, mate)

    @staticmethod
    def _stand_down(drone):
        """A drone with no strip flies back to its pad and lands."""
        if drone.estimate.distance_to(drone.pad) >= PAD_RADIUS:
            if not drone.route or drone.route[-1] != drone.pad:
                drone.set_route((drone.pad,))
        elif drone.route and drone.navigation_complete:
            drone.set_route(())
            drone.vel = V()

    def _take(self, drone, mate):
        strip = min(mate.jobs, key=mate.jobs.get)
        if mate.ready:                  # a takeover: no need to line up again
            self._sweep(drone, strip)
        else:                           # first markers are all on one side
            drone.set_route((V(self._strips[strip][0]),))
            self._tasks[drone.id] = Task(Phase.TRANSIT, strip)

    def _sweep(self, drone, strip):
        points = [V(p) for p in self._strips[strip]]
        if drone.estimate.distance_to(points[-1]) < drone.estimate.distance_to(points[0]):
            points.reverse()
        drone.set_route(points)
        self._tasks[drone.id] = Task(Phase.SWEEP, strip)

    def _idle(self, drone, mate):
        """Nothing of its own left: go home, escort a takeover, or wait."""
        self._tasks[drone.id] = Task()
        worker = mate.covering_drone(self._clock)
        if mate.all_done:
            goal = drone.pad
        elif worker is not None:        # stay in a line beside it
            rank = drone.id // 2 + 1
            goal = V(worker) + V(ESCORT_GAP * rank * (1 if drone.id % 2 else -1), 0)
        elif drone.navigation_complete or not drone.route:
            return
        else:
            goal = drone.route[-1]
        if not drone.route or len(drone.route) > 1 or drone.route[0] != goal:
            drone.set_route((goal,))

    @property
    def docked(self):
        """Every surviving drone that took off is back on its pad."""
        return self.finished and all(
            d.estimate.distance_to(d.pad) < PAD_RADIUS for d in self.drones if d.alive and d.route)

    def paint(self, flying):
        """Mark what the sensors of drones on their strips can see."""
        for drone in flying:
            task = self._tasks.get(drone.id)
            if task and task.phase is Phase.SWEEP and drone.waypoint_index:
                self._paint_one(drone)

    def _paint_one(self, drone):
        area, size, reach = self.area, COVER_CELL, SENSOR_RADIUS
        x, y = drone.pos.x - area.left, drone.pos.y - area.top
        cols, rows = math.ceil(area.width / size), math.ceil(area.height / size)
        for i in range(max(0, int((x - reach) // size)),
                       min(cols, int((x + reach) // size) + 1)):
            for j in range(max(0, int((y - reach) // size)),
                           min(rows, int((y + reach) // size) + 1)):
                if ((i + 0.5) * size - x) ** 2 + ((j + 0.5) * size - y) ** 2 <= reach ** 2:
                    self.covered.add((i, j))
