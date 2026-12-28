import random
import unittest

import pygame

from coordination import LAUNCH_TIME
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
                run(swarm, 300)
                self.assertTrue(swarm.finished)
                self.assertGreaterEqual(swarm.coverage, 95)


if __name__ == "__main__":
    unittest.main()
