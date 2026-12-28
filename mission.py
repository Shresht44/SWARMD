"""One survey from briefing to finish: strips, team, takeover and coverage."""
import math

import pygame
from pygame.math import Vector2 as V

import radio
from coordination import LAUNCH_TIME, Teammate

PIXELS_PER_METRE = 10
AREA_PER_DRONE = 400      # square metres
MEET_RADIUS = 60          # ring where finished drones gather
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


def plan_strips(area, count):
    """Cut the area into `count` strips, each with a lawnmower path."""
    strip_width = area.width / count
    lanes = max(3, math.ceil(strip_width / MAX_LANE_GAP))
    margin_y = min(14.0, area.height * 0.08)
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


class SurveyMission:
    def __init__(self, drones, area, radio_range):
        self.drones, self.radio_range = drones, radio_range
        self.area = pygame.Rect(area)
        live = [d for d in drones if d.alive]
        self._strips = plan_strips(area, drones_for_area(area, len(live)))
        for d in drones:
            d.set_route(())
            d.memory, d.vel = {}, V()
        self._team = {d.id: Teammate(d.id, self._strips, len(live)) for d in live}
        self._flown = dict.fromkeys(self._team)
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

    def coordinate(self, dt, loss):
        """Exchange heartbeats, then let each drone decide what to fly."""
        self._clock += dt
        team = [d for d in self.drones if d.alive and d.id in self._team]
        beats = [self._team[d.id].heartbeat() for d in team]
        for d, beat in radio.relay(beats, team, self.radio_range, loss):
            self._team[d.id].hear(beat, self._clock)
        for d in team:
            mate, strip = self._team[d.id], self._flown[d.id]
            if strip is not None and d.navigation_complete:
                mate.finish(strip)
            left = [d.pos, *d.route[d.waypoint_index:]]
            workload = sum(a.distance_to(b) for a, b in zip(left, left[1:]))
            mate.decide(self._clock, tuple(d.pos), workload)
            if not self.choosing and strip not in mate.jobs:
                self._fly_next(d, mate)

    def _fly_next(self, drone, mate):
        strip = min(mate.jobs, key=mate.jobs.get, default=None)
        if strip is None:
            if self._flown[drone.id] is not None:
                # Nothing left to fly: meet up, so progress gets reported.
                angle = math.tau * drone.id / len(self.drones)
                offset = V(math.cos(angle), math.sin(angle)) * MEET_RADIUS
                drone.set_route((V(self.area.center) + offset,))
        else:
            points = [V(p) for p in self._strips[strip]]
            if drone.pos.distance_to(points[-1]) < drone.pos.distance_to(points[0]):
                points.reverse()
            drone.set_route(points)
        self._flown[drone.id] = strip

    def paint(self, flying):
        """Mark what the sensors of drones on their strips can see."""
        for drone in flying:
            if drone.waypoint_index:          # past its first marker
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
