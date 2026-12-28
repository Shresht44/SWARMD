"""What one drone knows about its team, and how it decides what to survey.

No pygame and no central planner: each drone holds its own Teammate and only
learns about the others from the messages it receives.
"""
import math
from dataclasses import dataclass

LOST_AFTER = 2.0     # seconds of silence before a drone is presumed dead
BID_WINDOW = 0.5     # seconds to collect bids before deciding
LAUNCH_TIME = 3.0    # seconds spent choosing strips before take-off
LAUNCH_ROUND = 0.25  # bidding window while still on the ground
PATIENCE = 12.0      # idle seconds a cut-off drone waits before taking over


@dataclass(frozen=True)
class Heartbeat:
    sender: int
    jobs: dict       # strip -> winning cost, for unfinished strips it holds
    bids: dict       # strip -> cost, for strips up for auction
    done: frozenset  # strips it knows are finished


class Teammate:
    def __init__(self, me, routes, team_size):
        self.me = me
        self.team_size = team_size
        self.routes = routes            # every strip's waypoints, shared at launch
        self.jobs = {}                  # strip -> the cost it was won at
        self.spare = False              # got no strip at launch: stays down
        self.done = set()
        self.lost = set()
        self._heard = {}                # sender -> (time, last Heartbeat)
        self._idle_since = None
        self._bids, self._opened = {}, {}

    def heartbeat(self):
        return Heartbeat(self.me, dict(self.jobs), dict(self._bids),
                         frozenset(self.done))

    def hear(self, beat, now):
        self._heard[beat.sender] = (now, beat)
        self.done |= beat.done

    def finish(self, strip):
        self.done.add(strip)
        self.jobs.pop(strip, None)

    def _cost(self, position, strip):
        route = self.routes[strip]
        return min(math.dist(position, p) for p in (route[0], route[-1]))

    def _wins(self, strip, alive):
        offers = [(self._bids[strip], self.me)]
        offers += [(b.bids[strip], i) for i, b in alive.items() if strip in b.bids]
        return min(offers)[1] == self.me

    def decide(self, now, position, workload):
        """Notice lost drones, bid for their strips and settle auctions.

        `workload` is the distance this drone still has to fly.
        """
        self.lost = {i for i, (t, _) in self._heard.items() if now - t > LOST_AFTER}
        alive = {i: b for i, (_, b) in self._heard.items() if i not in self.lost}
        for strip in self.done:
            self.jobs.pop(strip, None)

        # Two drones may both claim a strip if messages dropped: cheaper wins.
        for other, beat in alive.items():
            for strip, cost in beat.jobs.items():
                if strip in self.jobs and (cost, other) < (self.jobs[strip], self.me):
                    del self.jobs[strip]

        claimed = set(self.jobs) | {s for b in alive.values() for s in b.jobs}
        unclaimed = set(self.routes) - claimed - self.done

        if now < LAUNCH_TIME:
            self._launch(now, position, unclaimed, alive)
            return
        if not self.jobs and not self._opened.get("flying"):
            self.spare = True
        self._opened["flying"] = True
        # Open for takeover: nobody alive holds it. That covers lost drones,
        # and strips that nobody managed to claim on the ground.
        self._bids = {s: c for s, c in self._bids.items() if s in unclaimed}
        if self.spare:
            return
        if self.jobs:
            self._idle_since = None
        elif self._idle_since is None:
            self._idle_since = now
        # Hearing nobody probably means we are the one out of range. Finish our
        # own work, then wait at the meeting point before assuming the worst.
        if self.team_size > 1 and not alive and (
                self.jobs or now - self._idle_since < PATIENCE):
            self._bids = {}
            return
        for strip in sorted(unclaimed):
            if strip not in self._bids:
                self._bids[strip] = workload + self._cost(position, strip)
                self._opened[strip] = now
            elif now - self._opened[strip] >= BID_WINDOW and self._wins(strip, alive):
                self.jobs[strip] = self._bids.pop(strip)

    def _launch(self, now, position, unclaimed, alive):
        """Each empty-handed drone bids for one strip at a time: its nearest."""
        if self.jobs:
            self._bids = {}
            return
        if not set(self._bids) <= unclaimed:
            self._bids = {}             # someone else got it: pick again
        if not self._bids:
            if unclaimed:
                strip = min(unclaimed, key=lambda s: (self._cost(position, s), s))
                self._bids = {strip: self._cost(position, strip)}
                self._opened[strip] = now
            return
        strip = next(iter(self._bids))
        if now - self._opened[strip] >= LAUNCH_ROUND and self._wins(strip, alive):
            self.jobs[strip] = self._bids.pop(strip)
