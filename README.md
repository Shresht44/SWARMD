# SWARMD

SWARMD is a 2D pygame simulation of a 15-drone autonomous swarm. It supports
free-running flocking and formation modes, waypoint missions, partitioned
survey areas, simulated packet loss, drone failures, and decentralized
strip reassignment.

## Requirements

- Python 3
- pygame 2.5 or newer

Install dependencies:

```bash
python -m pip install -r requirements.txt
```

## Run

```bash
python swarm_sim.py
```

The simulation opens a 1000 x 700 window at 60 frames per second.

## Survey workflow

1. Press `A` and drag with the left mouse button to define a rectangular
   survey area. The rectangle must be at least 80 x 80 pixels.
2. Press `P` to preview equal-width vertical strips.
3. Press `S` to assign and launch the survey.
4. Use `M` to exit or resume the survey while preserving route progress.
5. Use `R` to redeploy the surviving drones and restart the survey.

The number of deployed drones is determined by the survey width: each strip is
at least 90 pixels wide, up to a maximum of 15 drones. Strips receive fixed
lawnmower routes with a lane spacing that keeps them within twice the sensor
radius.

After a drone passes its first waypoint, a 20-pixel sensor paints the survey
area onto a 5-pixel coverage grid. The area is reported as complete when at
least 95% of the grid is covered.

## Controls

| Key or action | Behavior |
| --- | --- |
| `A` | Enter or exit survey-area selection mode |
| Left-drag | Draw a survey rectangle |
| `P` | Toggle the strip partition preview |
| `S` | Assign drones to strips and start the survey |
| `M` | Exit or resume the active mission without clearing route progress |
| `R` | Restart the current mission; surveys redeploy surviving drones |
| Left-click drone | Kill that drone during a mission |
| `F` | Toggle flocking or V-formation in manual mode |
| `L` | Cycle packet loss between 0%, 30%, and 70% |
| `C` | Reset the collision counter |
| `SPACE` | Pause or resume |
| Arrow keys | Nudge the shared target in manual mode |
| Left-click | Move the shared target in manual mode |
| `ESC` | Quit |

## Drone coordination

Each flying drone exchanges heartbeat messages containing its assigned strip,
unfinished auction bids, and completed strips. Messages use the selected
packet-loss setting but are otherwise relayed, so radio range does not limit
communication.

If a drone receives no heartbeat for 2 seconds, surviving drones presume it is
lost. They bid for each orphaned strip, with a 0.5-second bid window and a cost
based on remaining workload plus distance to the strip. The cheapest bid owns
the strip and restarts it from its first waypoint.

Survey assignment at launch is centralized and uses a nearest-drone,
left-to-right matching rule. During a survey, takeover decisions are
decentralized across the surviving drones.

## Project files

- `swarm_sim.py`: pygame application, swarm state, movement, survey planning,
  coverage tracking, and drawing
- `coordination.py`: heartbeat, loss detection, and decentralized auction logic
- `test_swarm.py`: unittest coverage for surveys, coverage thresholds, drone
  loss, and takeover
- `requirements.txt`: Python dependencies
- `CHANGELOG.txt`: implementation history and milestone notes

## Tests

Run the test suite:

```bash
python -m unittest
```

The tests cover initial coverage, 95% completion, first-waypoint behavior,
drone killing, heartbeat loss detection, and survivor takeover at multiple
packet-loss levels.

## Limitations

- Coverage is modeled as a circular 2D sensor, not a real camera or terrain
  model.
- Survey strip assignment is a simple greedy rule, not an optimal assignment.
- Predictive collision avoidance is reactive and is not formally guaranteed.
- The 15-drone limit and 1000 x 700 simulation area are fixed constants.
