"""GPS error: each drone's position fix wanders around the truth."""
import math
import random

from pygame.math import Vector2 as V

from mission import PIXELS_PER_METRE

GPS_ERROR = 1.5      # metres, typical error along each axis
DRIFT_TIME = 5.0     # seconds over which an error tends to change
FIX_INTERVAL = 0.2   # real receivers report about 5 times a second
FILTER_GAIN = 0.3    # how far each fix pulls the estimate towards itself


class Gps:
    def __init__(self, seed=0):
        # Its own generator, so noise doesn't disturb other random events.
        self._random = random.Random(seed)

    def step(self, drones, dt):
        """Update each drone's estimate: move it by its own motion, and pull it
        towards a fix whenever one arrives."""
        kick = GPS_ERROR * PIXELS_PER_METRE * math.sqrt(2 * dt / DRIFT_TIME)
        for d in drones:
            d.gps_error += (-d.gps_error * (dt / DRIFT_TIME)
                            + V(self._random.gauss(0, kick),
                                self._random.gauss(0, kick)))
            d.estimate += d.vel * dt          # dead reckoning between fixes
            d.fix_timer += dt
            if d.fix_timer >= FIX_INTERVAL:
                d.fix_timer = 0.0
                fix = d.pos + d.gps_error
                d.estimate += (fix - d.estimate) * FILTER_GAIN
