"""A steady wind plus gusts, felt by drones as an extra acceleration."""
import math
import random

from pygame.math import Vector2 as V

from mission import PIXELS_PER_METRE

WIND_SPEED = 5.0       # m/s, steady part
WIND_FROM = 270.0      # compass bearing it blows from (270 = west)
GUST_SPEED = 2.0       # m/s, typical size of a gust
GUST_TIME = 2.0        # seconds a gust tends to last
DRAG = 0.3             # 1/s: how strongly moving air pushes a small drone


class Wind:
    def __init__(self, seed=0):
        # Its own generator, so wind doesn't disturb other random events.
        self._random = random.Random(seed)
        angle = math.radians(WIND_FROM + 90)     # direction it blows towards
        self.steady = V(math.cos(angle), math.sin(angle)) * WIND_SPEED
        self.gust = V()

    @property
    def velocity(self):
        """Current wind in m/s."""
        return self.steady + self.gust

    def step(self, dt):
        """Advance the gusts and return the push in pixels/s2."""
        kick = GUST_SPEED * math.sqrt(2 * dt / GUST_TIME)
        self.gust += (-self.gust * (dt / GUST_TIME)
                      + V(self._random.gauss(0, kick), self._random.gauss(0, kick)))
        return self.velocity * (DRAG * PIXELS_PER_METRE)
