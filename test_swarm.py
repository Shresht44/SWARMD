import random
import unittest

import pygame

from coordination import LAUNCH_TIME
from pygame.math import Vector2 as V

from swarm_sim import Swarm


def launch(swarm):
    """Let the drones finish choosing strips before take-off."""
    for _ in range(int(LAUNCH_TIME * 60) + 2):
        swarm.update(1 / 60)


def run_survey(width, height, seconds=90):
    random.seed(1)
    swarm = Swarm()
    swarm.start_survey(pygame.Rect((1000 - width) // 2, (700 - height) // 2,
                                   width, height))
    for _ in range(seconds * 60):
        swarm.update(1 / 60)
        if swarm.finished:
            break
    return swarm


class Coverage(unittest.TestCase):
    def test_nothing_is_covered_before_a_survey(self):
        self.assertEqual(Swarm().coverage, 0.0)

    def test_a_finished_survey_covers_at_least_95_percent(self):
        for width, height in ((900, 600), (600, 400), (300, 300), (170, 300)):
            with self.subTest(width=width, height=height):
                self.assertGreaterEqual(run_survey(width, height).coverage, 95)

    def test_flying_to_the_first_marker_covers_nothing(self):
        random.seed(1)
        swarm = Swarm()
        swarm.start_survey(pygame.Rect(200, 150, 600, 400))
        for _ in range(60 * 60):          # give up after a simulated minute
            if any(d.waypoint_index for d in swarm.flying):
                return
            self.assertEqual(swarm.coverage, 0.0)
            swarm.update(1 / 60)
        self.fail("no drone reached its first marker")

    def test_survey_is_done_only_when_95_percent_is_covered(self):
        random.seed(1)
        swarm = Swarm()
        swarm.start_survey(pygame.Rect(200, 150, 600, 400))
        for _ in range(90 * 60):
            swarm.update(1 / 60)
            self.assertEqual(swarm.survey_done, swarm.coverage >= 95)
        self.assertTrue(swarm.survey_done)


class Kill(unittest.TestCase):
    def test_a_killed_drone_stops_flying_and_stays_down(self):
        random.seed(1)
        swarm = Swarm()
        area = pygame.Rect(200, 150, 600, 400)
        swarm.start_survey(area)
        launch(swarm)
        for _ in range(120):
            swarm.update(1 / 60)
        victim = swarm.flying[0]
        where = victim.pos.copy()

        swarm.kill(victim.id)
        for _ in range(120):
            swarm.update(1 / 60)

        self.assertNotIn(victim, swarm.flying)
        self.assertEqual(victim.pos, where)
        swarm.toggle_mission()                  # back to manual
        self.assertNotIn(victim, swarm.flying)
        swarm.start_survey(area)                # a fresh survey
        self.assertNotIn(victim, swarm.flying)


def survey_with_kills(kill_at, loss_steps=0, victims=1):
    """Run a 600 x 400 survey, killing drones `kill_at` seconds in."""
    random.seed(1)
    swarm = Swarm()
    for _ in range(loss_steps):
        swarm.cycle_loss()
    swarm.start_survey(pygame.Rect(200, 150, 600, 400))
    launch(swarm)
    for _ in range(int(kill_at * 60)):
        swarm.update(1 / 60)
    dead = [d.id for d in swarm.flying[:victims]]
    for drone_id in dead:
        swarm.kill(drone_id)
    return swarm, dead


def run(swarm, seconds):
    for _ in range(int(seconds * 60)):
        swarm.update(1 / 60)


class Detection(unittest.TestCase):
    def test_a_dead_drone_is_listed_as_lost_after_about_2_seconds(self):
        swarm, dead = survey_with_kills(1)
        run(swarm, 1.5)
        self.assertEqual(swarm.lost, set())
        run(swarm, 1.0)
        self.assertEqual(swarm.lost, set(dead))


class Takeover(unittest.TestCase):
    def test_survivors_still_cover_the_area(self):
        for loss_steps, victims in ((0, 1), (2, 1), (0, 3)):
            with self.subTest(loss_steps=loss_steps, victims=victims):
                swarm, _ = survey_with_kills(3, loss_steps, victims)
                run(swarm, 120)
                self.assertTrue(swarm.finished)
                self.assertGreaterEqual(swarm.coverage, 95)


class DroneCount(unittest.TestCase):
    def test_drone_count_follows_the_area(self):
        # (width px, height px) -> drones; 10 px = 1 m, one drone per 400 m2
        for size, expected in (((900, 100), 3), ((300, 300), 3),
                               ((600, 400), 6), ((900, 600), 10),
                               ((100, 600), 1)):
            with self.subTest(size=size):
                swarm = Swarm()
                swarm.start_survey(pygame.Rect((50, 60), size))
                launch(swarm)
                self.assertEqual(len(swarm.flying), expected)


class Launch(unittest.TestCase):
    def test_drones_give_every_strip_exactly_one_owner(self):
        for loss_steps in (0, 1, 2):            # 0%, 30%, 70% packet loss
            for seed in range(5):
                with self.subTest(loss_steps=loss_steps, seed=seed):
                    random.seed(seed)
                    swarm = Swarm()
                    for _ in range(loss_steps):
                        swarm.cycle_loss()
                    swarm.start_survey(pygame.Rect(50, 60, 900, 600))
                    self.assertEqual(swarm.owners, {})   # nothing pre-assigned
                    launch(swarm)
                    held = sorted(s for jobs in swarm.owners.values() for s in jobs)
                    self.assertEqual(held, list(range(10)))
                    self.assertTrue(all(len(j) == 1 for j in swarm.owners.values()))


class RadioRange(unittest.TestCase):
    def test_a_cut_off_drone_sticks_to_its_own_strip(self):
        random.seed(1)
        swarm = Swarm(radio_range=0)            # nobody can hear anybody
        swarm.start_survey(pygame.Rect(200, 150, 600, 400))
        launch(swarm)
        run(swarm, 5)
        self.assertTrue(all(len(j) == 1 for j in swarm.owners.values()))

    def test_survey_still_completes_with_short_or_no_radio(self):
        for radio_range in (0, 150, 250):
            with self.subTest(radio_range=radio_range):
                random.seed(1)
                swarm = Swarm(radio_range=radio_range)
                swarm.start_survey(pygame.Rect(50, 60, 900, 600))
                launch(swarm)
                swarm.kill(swarm.flying[0].id)
                # With no radio every drone ends up flying every strip.
                run(swarm, 450 if radio_range == 0 else 300)
                self.assertTrue(swarm.finished)
                self.assertGreaterEqual(swarm.coverage, 95)


class Limits(unittest.TestCase):
    """A small quadcopter: 10 m/s and 4 m/s2, at 10 px per metre."""

    def test_no_drone_exceeds_its_speed_or_acceleration(self):
        random.seed(1)
        swarm = Swarm()
        swarm.start_survey(pygame.Rect(200, 150, 600, 400))
        launch(swarm)
        for _ in range(20 * 60):
            before = [d.vel.copy() for d in swarm.drones]
            swarm.update(1 / 60)
            for drone, old in zip(swarm.drones, before):
                self.assertLessEqual(drone.vel.length(), 100.01)
                inside = 7 < drone.pos.x < 993 and 7 < drone.pos.y < 693
                if inside:          # the window edge stops a drone dead
                    self.assertLessEqual((drone.vel - old).length() * 60, 40.01)


class Wind(unittest.TestCase):
    def test_wind_moves_a_drone_that_would_otherwise_sit_still(self):
        random.seed(1)
        calm = Swarm(count=1)
        random.seed(1)
        windy = Swarm(count=1)
        windy.toggle_wind()
        for swarm in (calm, windy):
            swarm.set_target(swarm.drones[0].pos)
            run(swarm, 1)
        self.assertGreater(
            windy.drones[0].pos.distance_to(calm.drones[0].pos), 1)

    def test_survey_still_covers_the_area_in_wind(self):
        for width, height in ((900, 600), (600, 400), (300, 300)):
            with self.subTest(width=width, height=height):
                random.seed(1)
                swarm = Swarm()
                swarm.toggle_wind()
                swarm.start_survey(pygame.Rect(50, 60, width, height))
                launch(swarm)
                run(swarm, 90)
                self.assertTrue(swarm.finished)
                self.assertGreaterEqual(swarm.coverage, 95)


class Formation(unittest.TestCase):
    """Start together, sweep together, land together."""

    def survey(self, **options):
        random.seed(1)
        swarm = Swarm(**options)
        swarm.start_survey(pygame.Rect(350, 100, 600, 500))
        launch(swarm)
        return swarm

    def test_drones_start_at_one_docking_station(self):
        swarm = Swarm()
        for drone in swarm.drones:
            self.assertEqual(drone.pos, drone.pad)
            self.assertLess(drone.pos.distance_to((150, 350)), 130)

    def test_nobody_sweeps_until_everyone_is_at_a_first_marker(self):
        swarm = self.survey()
        arrived = set()
        for _ in range(60 * 60):
            arrived |= {d.id for d in swarm.flying if d.pos.y < 130}
            if len(arrived) == len(swarm.flying):
                return
            self.assertEqual(swarm.coverage, 0.0)
            swarm.update(1 / 60)
        self.fail("not every drone reached its first marker")

    def test_drones_land_only_after_the_whole_area_is_done(self):
        for victims in (0, 1):
            with self.subTest(victims=victims):
                swarm = self.survey()
                run(swarm, 8)
                for drone in swarm.flying[:victims]:
                    swarm.kill(drone.id)
                for _ in range(200 * 60):
                    swarm.update(1 / 60)
                    if not swarm.finished:
                        self.assertFalse(any(d.pos == d.pad or
                                             d.pos.distance_to(d.pad) < 14
                                             for d in swarm.flying
                                             if d.pos.x > 340))
                    if swarm.docked:
                        break
                self.assertTrue(swarm.docked)
                self.assertGreaterEqual(swarm.coverage, 95)
                for drone in swarm.flying:
                    self.assertLess(drone.pos.distance_to(drone.pad), 18)

    def test_drones_hold_their_pads_and_land_in_wind(self):
        random.seed(1)
        swarm = Swarm()
        swarm.toggle_wind()
        swarm.start_survey(pygame.Rect(350, 100, 600, 400))
        for _ in range(200 * 60):
            swarm.update(1 / 60)
            if swarm.docked:
                break
        self.assertTrue(swarm.docked)

    def test_no_strip_is_flown_twice_at_short_range(self):
        swarm = self.survey(radio_range=150)
        for _ in range(100 * 60):
            swarm.update(1 / 60)
            held = [s for jobs in swarm.owners.values() for s in jobs]
            self.assertEqual(len(held), len(set(held)))


class Reset(unittest.TestCase):
    def test_reset_puts_everything_back_to_the_start(self):
        random.seed(1)
        swarm = Swarm()
        swarm.toggle_wind()
        swarm.cycle_loss()
        swarm.start_survey(pygame.Rect(350, 100, 600, 400))
        run(swarm, 8)
        swarm.kill(swarm.flying[0].id)

        swarm.reset()

        self.assertFalse(swarm.in_mission or swarm.survey_mission or swarm.formation)
        self.assertIsNone(swarm.wind)
        self.assertEqual((swarm.loss, swarm.hits, swarm.coverage), (0.0, 0, 0.0))
        self.assertEqual(swarm.target, Swarm().target)
        self.assertEqual(len(swarm.flying), len(swarm.drones))
        self.assertTrue(all(d.alive and d.pos == d.pad and not d.route
                            for d in swarm.drones))

class CoverageRegression(unittest.TestCase):
    def test_short_areas_are_covered_to_the_ends_of_each_lane(self):
        for size in ((137, 126), (565, 217), (345, 228), (600, 100)):
            with self.subTest(size=size):
                random.seed(1)
                swarm = Swarm()
                swarm.start_survey(pygame.Rect((300, 200), size))
                run(swarm, 150)
                self.assertGreaterEqual(swarm.coverage, 97)

class Spares(unittest.TestCase):
    def test_unassigned_drones_return_to_the_dock_and_land(self):
        random.seed(1)
        swarm = Swarm()
        swarm.set_target((700, 350))            # fly everyone away first
        run(swarm, 15)
        swarm.start_survey(pygame.Rect(600, 100, 300, 300))
        launch(swarm)
        spares = [d for d in swarm.drones if d.id not in swarm.owners]
        self.assertEqual(len(spares), 12)
        run(swarm, 40)
        for drone in spares:
            self.assertLess(drone.pos.distance_to(drone.pad), 18)
            self.assertNotIn(drone, swarm.flying)   # landed

class GpsNoise(unittest.TestCase):
    def test_a_drone_only_knows_roughly_where_it_is(self):
        random.seed(1)
        swarm = Swarm()
        run(swarm, 1)
        # The estimate is set before each move, so it may lag by one frame.
        self.assertTrue(all(d.estimate.distance_to(d.pos) < 2 for d in swarm.drones))
        swarm.toggle_gps_noise()
        run(swarm, 10)
        errors = [d.estimate.distance_to(d.pos) for d in swarm.drones]
        mean = sum(errors) / len(errors)
        self.assertTrue(8 < mean < 30, mean)    # about 1.5 m at 10 px per metre

    def test_survey_still_works_with_gps_noise(self):
        for size in ((600, 400), (300, 300)):
            with self.subTest(size=size):
                random.seed(1)
                swarm = Swarm()
                swarm.toggle_gps_noise()
                swarm.start_survey(pygame.Rect((350, 100), size))
                run(swarm, 150)
                # Drones can park up to ~3 m off their pads with noise on,
                # because they land where they *believe* the pad is.
                self.assertTrue(swarm.finished)
                self.assertGreaterEqual(swarm.coverage, 95)
                self.assertLessEqual(swarm.hits, 1)

class Twitch(unittest.TestCase):
    def jerk(self, noisy):
        random.seed(1)
        swarm = Swarm()
        if noisy:
            swarm.toggle_gps_noise()
        swarm.start_survey(pygame.Rect(350, 100, 600, 400))
        launch(swarm)
        total, count, previous = 0.0, 0, {}
        for _ in range(20 * 60):
            swarm.update(1 / 60)
            for d in swarm.flying:
                old = previous.get(d.id)
                if old is not None and d.route:
                    total += ((d.vel - old) * 60).length()
                    count += 1
                previous[d.id] = V(d.vel)
        return total / count

    def test_gps_noise_does_not_make_drones_twitch(self):
        self.assertLessEqual(self.jerk(True), 1.5 * self.jerk(False))

class GpsSwitchedMidSurvey(unittest.TestCase):
    def test_pressing_g_during_a_survey_does_not_leave_gaps(self):
        random.seed(1)
        swarm = Swarm()
        swarm.start_survey(pygame.Rect(437, 63, 542, 256))  # lanes set for clean GPS
        launch(swarm)
        swarm.toggle_gps_noise()
        run(swarm, 200)
        self.assertGreaterEqual(swarm.coverage, 95)


if __name__ == "__main__":
    unittest.main()
