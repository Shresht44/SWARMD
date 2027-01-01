import unittest

from coordination import LAUNCH_TIME, Heartbeat, Teammate

# Two strips 90 px apart; radio reaches 250 px.
ROUTES = {0: [(0, 0), (0, 300)], 1: [(90, 0), (90, 300)]}


def listen_then_silence(peer_at, seconds_of_silence, me_at=(0, 0)):
    """Drone 0 hears drone 1 (holding strip 1, 210 px left), then nothing."""
    mate = Teammate(0, ROUTES, team_size=3, radio_range=250, meet=(45, 150))
    other = Teammate(2, ROUTES, team_size=3, radio_range=250, meet=(45, 150))
    other.jobs = {}
    start = LAUNCH_TIME + 1
    mate.jobs = {0: 1.0}
    now = start
    while now < start + 1 + seconds_of_silence:
        if now < start + 1:
            mate.hear(Heartbeat(1, {1: 1.0}, {}, frozenset(), peer_at, 210.0), now)
        # A third drone stays in contact, so drone 0 never thinks it is alone.
        mate.hear(other.heartbeat((0, 40), 0.0), now)
        mate.decide(now, me_at, 100.0)
        now += 0.1
    return mate


class SilentDrone(unittest.TestCase):
    def test_vanishing_close_by_means_lost_and_its_strip_is_taken(self):
        mate = listen_then_silence(peer_at=(90, 50), seconds_of_silence=4)
        self.assertEqual(mate.lost, {1})
        self.assertIn(1, mate.jobs)

    def test_vanishing_at_the_edge_of_range_leaves_its_strip_alone(self):
        mate = listen_then_silence(peer_at=(245, 0), seconds_of_silence=8)
        self.assertEqual(mate.lost, set())
        self.assertEqual(mate.out_of_contact, {1})
        self.assertNotIn(1, mate.jobs)

    def test_a_drone_that_is_overdue_is_finally_lost(self):
        mate = listen_then_silence(peer_at=(245, 0), seconds_of_silence=30)
        self.assertEqual(mate.lost, {1})
        self.assertIn(1, mate.jobs)

    def test_strip_of_a_never_heard_drone_is_not_taken_straight_away(self):
        mate = Teammate(0, ROUTES, team_size=3, radio_range=250, meet=(45, 150))
        other = Teammate(2, ROUTES, team_size=3, radio_range=250, meet=(45, 150))
        mate.jobs, other.jobs = {0: 1.0}, {}
        for tick in range(50):                  # 5 s after take-off
            now = LAUNCH_TIME + tick / 10
            mate.hear(other.heartbeat((0, 40), 0.0), now)
            mate.decide(now, (0, 0), 100.0)
        self.assertNotIn(1, mate.jobs)


if __name__ == "__main__":
    unittest.main()
