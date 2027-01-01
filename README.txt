SWARMD - Stage 2.4 survey coverage

Run:
  python -m pip install -r requirements.txt
  python swarm_sim.py

Test:
  python -m unittest

Survey workflow:
  A       Enter/exit survey-area selection mode
  Drag    Draw a rectangular survey area with the left mouse button
  P       Toggle equal-width strip partition preview
  S       Deploy one drone per 90 px of width and start the autonomous survey
  M       Exit/resume the active mission without losing route progress
  Click   Kill a drone during a mission (it shows as a red cross)
  Bksp    Reset everything to how it was at launch
  R       Restart the currently assigned survey routes from waypoint 0

Existing controls:
  F       Toggle flocking / V-formation in manual mode
  L       Cycle packet loss: 0%, 30%, 70%
  C       Reset collision counter
  SPACE   Pause/resume
  ESC     Quit

What this build does:
  - Defines a rectangular survey area interactively.
  - Previews equal-width vertical strips, one per deployed drone.
  - Pressing S converts those partitions into executable per-drone routes.
  - Each strip gets a lawnmower path with at least three lanes.
  - A 20 px sensor paints the ground once a drone passes its first marker.
  - The survey area counts as done at 95% coverage.
  - The drones nearest the area are matched to strips from left to right.
  - Each drone follows its assigned route using the existing waypoint controller
    and local predictive collision-avoidance logic.
  - Routes remain fixed after assignment. Press S again in manual mode to create
    a new assignment for the currently selected survey rectangle.

Lost drones (coordination.py, radio.py):
  - Drones send heartbeats; after 2 s of silence a drone near others is lost; one that left from the
    edge of range is "out of contact" until it is overdue.
  - Flying survivors bid for its unfinished strips and redo each one fully.
  - Radio range is 25 m (RADIO_RANGE); messages hop between drones.
  - A cut-off drone finishes its own strip, waits at the survey centre, and
    only takes over other strips after 12 s of hearing nobody.
  - Very short range can make two drones fly one strip and collide.
  - At launch, drones spend 3 s auctioning the strips among themselves.
    The number of strips comes from the survey area. Unassigned drones stay down.

Drone count: one per 400 m2 of survey area (10 px = 1 m), limited to one per
  9 m of width so that neighbouring lanes stay apart.

Files:
  swarm_sim.py     the Swarm class, keyboard and mouse
  flight.py        one drone: limits, steering and collision avoidance
  mission.py       one survey: strips, takeover, coverage
  coordination.py  what each drone knows and how it bids
  radio.py         range, relaying and packet loss
  render.py        drawing
  gps.py           wandering position error
  wind.py          steady wind and gusts

Wind: press W for 5 m/s from the west with gusts (settings in wind.py).

Scale and limits (10 px = 1 m, a small quadcopter):
  - Top speed 10 m/s, acceleration 4 m/s2 (this also limits turning).
  - Surveys cruise at 7 m/s; flocking and formation at 5 m/s.
  - Code values are in pixels and seconds.

Survey routine:
  - Drones take off from one docking station (left of the window).
  - Each waits at its first marker until all live drones have arrived.
  - After its strip each waits at the last marker; when every strip is done
    they all fly back to their pads.
  - While a lost drone's strip is redone, idle drones fly beside it.

GPS noise: press G before S, so the survey uses tighter lanes (G is ignored during a mission). About 1.5 m
  of wandering error; settings in gps.py. Orange dots show where each drone
  thinks it is. Collision avoidance still senses neighbours exactly.

GPS model: fixes arrive 5 times a second and a per-drone filter moves the
  estimate with the drone's own motion between fixes. With noise on, drones can
  park up to ~3 m off their pads, believing they have landed.

Important limitations:
  - Coverage is a simple 2D sensor circle, not a model of a real camera.
  - Strip assignment is a simple rule, not an optimal assignment.
  - Collision avoidance is reactive/predictive but is not formally guaranteed.
  - Graphical behaviour, completion rate, collision rate and FPS need testing
    on the target computer before this milestone is accepted.

Complexity:
  - Partition and route generation: proportional to the total number of lanes.
  - Choosing and ordering drones for strips: O(N log N).
  - Waypoint progression: O(1) per drone per simulation tick.
