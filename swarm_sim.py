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

import pygame
from pygame.math import Vector2 as V

from flight import (W, H, N, MIN_SURVEY_SIZE, Drone, build_grid, neighbours, find_collisions, assign_demo_routes, assign_slots)
import render
from wind import Wind
from gps import Gps
from mission import SurveyMission

RADIO_RANGE = 250         # px (25 m); survey messages hop between drones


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
        self.wind = None
        self.gps = None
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
            self.mission = SurveyMission(self.drones, area, self.radio_range,
                                         noisy_gps=self.gps is not None)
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
    def out_of_contact(self):
        return self.mission.out_of_contact if self.mission else set()

    @property
    def docked(self):
        return bool(self.mission) and self.mission.docked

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

    def toggle_wind(self):
        self.wind = None if self.wind else Wind()

    def reset(self):
        """Back to how the program started: docked, calm, no mission."""
        self.__init__(len(self.drones), self.radio_range)

    def toggle_gps_noise(self):
        if self.in_mission:     # a survey's lane spacing is fixed at take-off
            return
        self.gps = None if self.gps else Gps()
        for d in self.drones:
            d.gps_error, d.estimate = V(), V(d.pos)

    def cycle_loss(self):
        self._loss_index = (self._loss_index + 1) % len(self._losses)

    def reset_hits(self):
        self.hits = 0

    def update(self, dt):
        """Advance one tick: radio, steering, movement, collision count."""
        if self.in_mission and self.survey_mission:
            self.mission.coordinate(dt, self.loss)
        if self.gps:
            self.gps.step(self.drones, dt)
        else:
            for d in self.drones:
                d.estimate = V(d.pos)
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
                # A drone that has arrived holds that spot, even in wind.
                hold = d.route[-1] if d.route else d.pos
                destination = waypoint if waypoint is not None else hold
            accelerations.append(
                d.control(destination, self.formation, self.in_mission, near))
        push = self.wind.step(dt) if self.wind else V()
        for d, acceleration in zip(flying, accelerations):
            d.move(acceleration, dt, push)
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
                elif event.key == pygame.K_BACKSPACE:
                    swarm.reset()
                    paused = area_edit_mode = partition_preview = False
                    survey_area = drag_start = drag_current = None
                elif event.key == pygame.K_g:
                    swarm.toggle_gps_noise()
                elif event.key == pygame.K_w:
                    swarm.toggle_wind()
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
