# SWARMD

**A 2D multi-drone swarm simulation and an evolving research framework.**

SWARMD is a Python-based simulator for experimenting with multi-drone navigation, coordination, survey missions, communication constraints, environmental effects, and positioning uncertainty. The current application uses a Pygame visualisation and a modular simulation codebase.

The long-term direction is two complementary products built on a shared simulation foundation:

- **Simulation application:** an accessible desktop tool for configuring and observing swarm missions.
- **Research framework:** a reproducible environment for comparing autonomy, coordination, planning, and sensing algorithms, with programmatic access through a Python API/SDK.

This README describes the current 2D project and distinguishes implemented capabilities from planned architecture. Where a behaviour is controlled by source constants, the code remains authoritative.

## Project status

SWARMD is under active development. The 2D simulator is the foundation; the desktop research application and 3D integration are future development stages.

### Current 2D capabilities

The codebase has modules for:

- Multi-drone state and flight/navigation behaviour.
- Waypoint following and local collision avoidance.
- Formation behaviour and target movement.
- Survey-area partitioning and strip-based route planning.
- Coverage tracking.
- Drone failure and task reassignment/coordination.
- Radio-range communication, relaying, and configurable packet loss.
- Wind and gust simulation.
- GPS-like position error and filtered position estimates.
- Pygame rendering and interactive controls.

Exact behaviour and configuration should be checked in the corresponding source module. The project is not yet a flight-certified system and is not a substitute for real-world testing.

## Requirements

- Python 3.10 or newer is recommended; use the version supported by the current dependency set.
- Pygame.
- Any additional packages listed in `requirements.txt`.

Install dependencies from the project root:

```bash
python -m pip install -r requirements.txt
```

If the dependency file is unavailable or incomplete, install the packages declared by the source imports and update `requirements.txt` as part of the relevant change.

## Run the simulator

From the directory containing `swarm_sim.py`:

```bash
python swarm_sim.py
```

The application opens a Pygame window. Use the controls below to interact with the swarm.

## Controls

The following controls are present in the current Pygame application:

| Input | Action |
|---|---|
| Left-click | Set the swarm target when not in a mission |
| Arrow keys | Nudge the target |
| `F` | Toggle formation mode |
| `A` | Enter/leave survey-area selection mode |
| Drag with left mouse button | Define a rectangular survey area while area selection is active |
| `P` | Toggle survey partition preview when an area is selected |
| `S` | Start a survey for the selected area |
| `M` | Toggle the demo waypoint mission |
| `R` | Restart the current mission/routes |
| `W` | Toggle wind |
| `L` | Cycle packet-loss setting |
| `Space` | Pause/resume simulation updates |
| `C` | Reset collision counter |
| `Backspace` | Reset the simulation |
| `Escape` | Exit |

During a mission, clicking a flying drone can trigger the simulated drone-failure behaviour. Controls are implemented in `swarm_sim.py`; consult that file if behaviour differs from this table.

## Codebase map

The current code is organised as a set of focused Python modules rather than the final target package layout.

| Module | Responsibility |
|---|---|
| `swarm_sim.py` | `Swarm` orchestration, application loop, input handling, and simulation update order |
| `flight.py` | Drone state, movement, control, navigation, waypoint handling, collision avoidance, and spatial-neighbour utilities |
| `mission.py` | Survey mission setup, strip planning, coverage, mission phases, and task coordination |
| `coordination.py` | Per-drone coordination state, heartbeats, task bidding, failure detection, and takeover logic |
| `radio.py` | Neighbour messaging, radio range, multi-hop relay, and packet loss |
| `gps.py` | GPS-like error process and position-estimate updates |
| `wind.py` | Wind and gust model |
| `render.py` | Pygame drawing and visualisation |
| `test_swarm.py` | Simulation and GPS-related tests |
| `test_coordination.py` | Coordination tests |

The directory and module names are the current implementation map. The target architecture is described in [Architecture direction](#architecture-direction).

## Simulation concepts

### Actual state and estimated state

SWARMD distinguishes the simulator's ground-truth state from the state available to a drone's navigation logic:

- **Actual position/velocity:** ground truth maintained by the simulator.
- **GPS fix:** a noisy position observation.
- **Estimated position:** the drone's best available position estimate, updated through dead reckoning and GPS correction.

This separation is important when evaluating autonomy under imperfect sensing. Check `gps.py` and `flight.py` for the exact estimator implementation and parameter values.

### GPS model

The GPS module models position error that evolves over time and periodically corrects the estimated position using simulated fixes. The model has configurable parameters for error magnitude, temporal drift, fix interval, and filter gain.

The current research direction is to make the error evolve more slowly and to improve the realism of dead reckoning. The existing estimator has an important limitation: dead reckoning based on true simulated velocity is more optimistic than a real sensor-based estimate. A future estimator should use noisy/inexact motion measurements and quantify uncertainty.

Do not assume that GPS error magnitude alone describes receiver quality. Report the error distribution, temporal correlation, filter lag, and mission-level effects when evaluating changes.

### Survey missions and coordination

Survey missions divide a selected rectangular region into strips and assign work to drones. Coverage is accumulated as drones survey the area. Coordination logic supports communication, task bidding, failure detection, and task takeover.

A communication outage is not the same as physical drone failure. Changes to failure detection or ownership must account for temporary network partitions, stale information, and reconnection.

### Wind and radio

Wind affects drone motion through the environment model. Radio communication is constrained by range and can model packet loss and relaying. Keep environmental randomness reproducible where practical, and isolate random-number generators so that changing one subsystem does not unexpectedly change another subsystem's results.

## Tests and validation

Run the tests from the project root:

```bash
python -m unittest discover -v
```

If the project uses a different test runner or discovery convention, follow the repository's current configuration and update this section accordingly.

For changes affecting simulation behaviour, validate more than import/compilation:

1. Run focused unit tests for the changed subsystem.
2. Run the full test suite.
3. Run representative simulations with fixed seeds.
4. Compare mission completion, coverage, collisions, and relevant error metrics.
5. Check at least one varied scenario (different survey dimensions, swarm size, wind, or packet loss as appropriate).
6. Record any tests that could not be run and why.

Useful GPS evaluation measures include mean, median, RMS, 95th-percentile and maximum position error; error autocorrelation; filter lag during turns/acceleration; survey coverage; mission completion; collision count; and actual-versus-estimated docking position.

A successful `py_compile` run verifies syntax only. It does not establish runtime correctness or mission reliability.

## Development principles

- Preserve the working 2D simulator and evolve it through incremental modularisation.
- Make small, reversible changes with a clear reason and measurable acceptance criteria.
- Keep simulation logic, mission logic, autonomy, communication, and rendering as separable responsibilities.
- Keep Pygame at the application/rendering boundary over time; the simulation engine should eventually support headless execution.
- Maintain deterministic/reproducible experiments through explicit configuration and random seeds.
- Keep conventional algorithmic missions usable without an LLM.
- Use LLMs for high-level mission interpretation and planning support, not real-time low-level flight control.
- Validate safety constraints independently of generated plans.
- Prefer measured improvements over tuning based on a single visual run.

## Architecture direction

The long-term design is a modular Python application with shared simulation foundations and two user-facing paths:

```text
User interfaces
  ├── Desktop application (planned: PySide6)
  ├── Python research API / SDK (planned)
  └── Future web interface (optional)

Application and experiments
  ├── Mission configuration
  ├── Experiment execution
  ├── Results and reporting
  └── Reproducibility metadata

Mission intelligence
  ├── Natural-language mission interpretation (planned)
  ├── Route/plan generation (planned)
  ├── Plan critique (planned)
  └── Deterministic safety validation (required)

Swarm autonomy
  ├── Navigation
  ├── Collision avoidance
  ├── Task allocation
  ├── Coordination
  └── Communication

Simulation engine
  ├── Drone state and dynamics
  ├── Environment and sensors
  ├── Simulation clock
  └── Events and telemetry

Simulation backends
  ├── Existing 2D Python/Pygame foundation
  └── Future PX4 + Gazebo 3D integration
```

This is a target architecture, not a claim that all these layers already exist. The immediate strategy is incremental modularisation: map current responsibilities and dependencies, protect behaviour with tests, then extract one responsibility at a time. Avoid a large upfront rewrite.

The simulation core should ultimately run without a graphical window. Rendering should consume simulation state rather than own simulation behaviour. Mission definitions and telemetry should be designed so they can be reused across backends where the underlying capabilities genuinely match.

## Roadmap

The roadmap is intentionally staged. Items below are direction, not claims of completion.

1. **Core 2D simulation:** drone movement, formations, and basic swarm behaviour.
2. **Navigation and survey missions:** waypoints, survey planning, coverage, failure handling, and task takeover.
3. **Distributed coordination:** drone-led task allocation and constrained communication.
4. **2D realism:** physical units, wind, sensor error, communication delay, and battery modelling.
5. **Obstacles:** static and moving obstacles with replanning.
6. **Mission instructions:** structured commands, then natural-language and voice interfaces.
7. **3D simulation:** integrate PX4 and Gazebo.
8. **Evaluation:** repeatable benchmarks and comparisons between algorithms.
9. **Architecture separation:** headless engine, stable interfaces, events, telemetry, and experiment configuration.
10. **Desktop application:** mission configuration and visual simulation workflows.
11. **Research workspace:** algorithm selection, experiment setup, and batch runs.
12. **Analytics and data:** metrics, reports, export, and local experiment storage.
13. **Integrated backends:** consistent workflows across supported 2D and 3D backends.
14. **Packaging and release:** installation, examples, documentation, and distribution.

## Research and AI direction

The intended autonomy architecture is hybrid:

- Conventional algorithms handle deterministic navigation, local control, collision avoidance, and safety-critical constraints.
- An LLM may interpret a user's high-level objective into a structured mission specification and propose plans.
- Optional ML/RL methods can be evaluated against conventional baselines.
- Autonomous drone agents execute validated tasks using local autonomy and coordination.

The LLM is not a real-time flight controller. Every generated mission or route must pass deterministic validation for feasibility and safety before execution.

## Contributing

Before changing behaviour:

1. Read `AGENTS.md`.
2. Inspect the current implementation and tests for the affected subsystem.
3. State the intended behaviour and acceptance criteria.
4. Make the smallest coherent change.
5. Add or update tests.
6. Run focused and full validation where possible.
7. Update documentation when user-visible behaviour, configuration, controls, or architecture changes.

Keep changes scoped. Avoid mixing refactors with behaviour changes unless the coupling is unavoidable and explicitly tested.

## Known limitations

- The current simulator is a simplified 2D model, not a high-fidelity physical simulator.
- GPS and other sensor models are abstractions; their assumptions must be documented.
- Some safety logic may use ground-truth simulator state. Treat this as an idealised simulation mode unless explicitly replaced with sensor-limited behaviour.
- Pygame dependencies remain in parts of the simulation code; full headless separation is future work.
- 3D flight dynamics, PX4 integration, and real hardware operation are future work.
- No claim of flight readiness, certification, or real-world safety is made.
