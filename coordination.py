"""What one drone knows about its team, and how it decides what to survey.

No pygame and no central planner: each drone holds its own Teammate and only
learns about the others from the messages it receives.
"""
import math
from dataclasses import dataclass

LOST_AFTER = 2.0     # seconds of silence before a drone is out of contact
EDGE = 0.8           # fraction of radio range that counts as "near the edge"
RETURN_SPEED = 70.0  # px/s a drone is expected to fly
RETURN_MARGIN = 10.0 # spare seconds before an absent drone is given up
FRESH = 0.25         # a drone heard this recently is in contact now
BID_WINDOW = 0.5     # seconds to collect bids before deciding
LAUNCH_TIME = 4.0    # seconds spent choosing strips before take-off
LAUNCH_ROUND = 0.25  # bidding window while still on the ground
PATIENCE = 12.0      # idle seconds a cut-off drone waits before taking over


@dataclass(frozen=True)
class Heartbeat:
    sender: int
    jobs: dict       # strip -> winning cost, for unfinished strips it holds
    bids: dict       # strip -> cost, for strips up for auction
    done: frozenset  # strips it knows are finished
    position: tuple
    remaining: float # distance it still has to fly
    ready: bool = False      # has been to its first marker
    covering: bool = False   # redoing a lost drone's strip


class Teammate:
    def __init__(self, me, routes, team_size, radio_range, meet):
        self.radio_range, self.meet = radio_range, meet
        self.out_of_contact = set()
        self.ready, self.covering = False, set()
        self._around = {}               # sender -> where others were, last time
        self.me = me
        self.team_size = team_size
        self.routes = routes            # every strip's waypoints, shared at launch
        self.jobs = {}                  # strip -> the cost it was won at
        self.spare = False              # got no strip at launch: stays down
        self.done = set()
        self.lost = set()
        self._heard = {}                # sender -> (time, last Heartbeat)
        self._idle_since = None
        self._launched = False
        self._bids, self._opened = {}, {}

    def heartbeat(self, position, workload):
        queued = sum(math.dist(a, b)
                     for strip in sorted(self.jobs, key=self.jobs.get)[1:]
                     for a, b in zip(self.routes[strip], self.routes[strip][1:]))
        return Heartbeat(self.me, dict(self.jobs), dict(self._bids),
                         frozenset(self.done), position, workload + queued,
                         self.ready, bool(self.covering & set(self.jobs)))

    def arrive(self):
        """This drone has reached its first marker; heartbeats will say so."""
        self.ready = True

    def all_ready(self):
        """Has every drone still presumed alive reached its first marker?"""
        return all(beat.ready for i, (_, beat) in self._heard.items()
                   if beat.jobs and i not in self.lost)

    @property
    def all_done(self):
        return len(self.done) == len(self.routes)

    def covering_drone(self, now):
        """Where a drone redoing a lost strip is, if we can hear one."""
        return next((beat.position for _, (t, beat) in sorted(self._heard.items())
                     if beat.covering and now - t <= FRESH), None)

    def _report_due(self, strip):
        """Latest time a drone that took this strip at launch should be heard."""
        route = self.routes[strip]
        length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
        length += math.dist(route[-1], self.meet)
        return LAUNCH_TIME + RETURN_MARGIN + length / RETURN_SPEED

    def _judge_silence(self, now, position):
        """Split silent drones into lost ones and ones merely out of contact.

        Vanishing among others suggests a failure. Vanishing far from everyone
        we still hear suggests it flew out of range, so it gets until it is
        overdue at the meeting point.
        """
        quiet = {i: (t, b) for i, (t, b) in self._heard.items()
                 if now - t > LOST_AFTER}
        fresh = {i: b.position for i, (t, b) in self._heard.items()
                 if now - t <= FRESH}
        for i in fresh:
            self._around[i] = {**fresh, self.me: position}
        lost = set()
        for i, (heard_at, beat) in quiet.items():
            others = [p for other, p in self._around.get(i, {}).items()
                      if other != i and (other in fresh or other == self.me)]
            gap = min((math.dist(beat.position, p) for p in others),
                      default=math.inf)
            due = heard_at + RETURN_MARGIN + (
                beat.remaining + math.dist(beat.position, self.meet)) / RETURN_SPEED
            if gap < EDGE * self.radio_range or now > due:
                lost.add(i)
        self.lost, self.out_of_contact = lost, set(quiet) - lost
        return set(quiet)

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
        quiet = self._judge_silence(now, position)
        alive = {i: b for i, (_, b) in self._heard.items() if i not in quiet}
        for strip in self.done:
            self.jobs.pop(strip, None)

        # Two drones may both claim a strip if messages dropped: cheaper wins.
        for other, beat in alive.items():
            for strip, cost in beat.jobs.items():
                if strip in self.jobs and (cost, other) < (self.jobs[strip], self.me):
                    del self.jobs[strip]

        claimed = set(self.jobs) | {s for b in alive.values() for s in b.jobs}
        claimed |= {s for i in self.out_of_contact for s in self._heard[i][1].jobs}
        if now >= LAUNCH_TIME and len(self._heard) < self.team_size - 1:
            # A drone we have never heard may be flying any strip nobody we
            # know of holds. Give it time to finish and report.
            dead = {s for i in self.lost for s in self._heard[i][1].jobs}
            claimed |= {s for s in self.routes
                        if s not in dead and now < self._report_due(s)}
        unclaimed = set(self.routes) - claimed - self.done

        if now < LAUNCH_TIME:
            self._launch(now, position, unclaimed, alive)
            return
        if not self._launched:
            self._launched = True
            self.spare = not self.jobs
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
                self.covering.add(strip)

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
