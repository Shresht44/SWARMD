"""What one drone knows about its team, and how it decides what to survey.

No pygame and no central planner: each drone holds its own Teammate and only
learns about the others from the messages it receives.
"""
import math
from dataclasses import dataclass

LOST_AFTER = 2.0     # seconds of silence before a drone is presumed dead
BID_WINDOW = 0.5     # seconds to collect bids before deciding


@dataclass(frozen=True)
class Heartbeat:
    sender: int
    jobs: dict       # strip -> winning cost, for unfinished strips it holds
    bids: dict       # strip -> cost, for strips up for auction
    done: frozenset  # strips it knows are finished


class Teammate:
    def __init__(self, me, strip, routes):
        self.me = me
        self.routes = routes            # every strip's waypoints, shared at launch
        self.jobs = {strip: -1.0}       # own strip always beats an auction claim
        self.done = set()
        self.lost = set()
        self._heard = {}                # sender -> (time, last Heartbeat)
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
        orphans = {s for i in self.lost for s in self._heard[i][1].jobs}
        orphans -= claimed | self.done
        self._bids = {s: c for s, c in self._bids.items() if s in orphans}

        for strip in sorted(orphans):
            if strip not in self._bids:
                entry = min(math.dist(position, p)
                            for p in (self.routes[strip][0], self.routes[strip][-1]))
                self._bids[strip] = workload + entry
                self._opened[strip] = now
            elif now - self._opened[strip] >= BID_WINDOW:
                offers = [(self._bids[strip], self.me)]
                offers += [(b.bids[strip], i) for i, b in alive.items()
                           if strip in b.bids]
                if min(offers)[1] == self.me:
                    self.jobs[strip] = self._bids.pop(strip)
