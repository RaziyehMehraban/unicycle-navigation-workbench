# Differential-Drive Robot Navigation Workbench

An interactive MATLAB application for autonomous navigation of differential-drive robots, combining motion planning, trajectory optimization, and closed-loop control.

## Application

![App environment](assets/App%20environment%20screenshot.png)

![Tracking results](assets/Unicycle%20navigation%20-%20tracking%20results.png)

## Features

- Interactive 2D environment editor with draggable start and goal poses.
- Obstacle creation, positioning, resizing, and deletion.
- C2 motion primitive generation (96 primitives).
- Collision-checked State Lattice construction.
- Multi-objective A* path planning.
- Time-parameterized trajectory generation.
- Controller-aware trajectory retiming.
- Two-layer closed-loop trajectory tracking.
- Configurable robot constraints and controller parameters.
- Simulation visualization and result export.

## Requirements

- MATLAB R2021a or newer.
- MATLAB desktop UI support.
- No additional MATLAB toolbox is intentionally required.

Simulink is not required.

## Getting Started

1. Clone or download this repository.
2. Open the repository folder in MATLAB.
3. Run:

```matlab
unicycle_navigation_app
```

## Using the Application

The workbench provides an interactive interface with four main configuration areas:

- **Scenario:** Configure the environment, start and goal poses, and obstacles.
- **Limits:** Set robot velocity, acceleration, and simulation constraints.
- **Controller:** Tune the outer- and inner-loop controller gains.
- **Planner:** Adjust the multi-objective path-planning cost weights.

The navigation pipeline consists of two main steps:

1. **Plan Path:** Generates motion primitives, constructs the State Lattice, and executes multi-objective A* search.
2. **Run Simulation:** Generates a time-parameterized trajectory and performs closed-loop robot simulation.

Tracking figures and simulation results can be viewed and exported from the application.

## Navigation and Control

The workbench implements:

- Differential-drive robot kinematics.
- State Lattice-based motion planning.
- Multi-objective A* search.
- Curvature-continuous motion primitives.
- Constrained trajectory time-parameterization.
- Controller-aware retiming.
- Two-layer nonlinear trajectory tracking.
- Fixed-step fourth-order Runge–Kutta (RK4) simulation.

## Repository Structure

```text
unicycle-navigation-workbench/
├── data/
├── output/
├── unicycle_navigation_app.m
├── run_unicycle_navigation_app.m
├── generate_c2_unicycle_motion_primitives.m
├── build_unicycle_lattice.m
├── lattice_astar_multiobjective.m
├── time_parameterize_unicycle_path.m
├── unicycle_app_simulate_tracking.m
├── unicycle_app_plot_results.m
├── test_mixed_motion_time_parameterization.m
├── Contents.m
├── README.md
├── LICENSE
└── .gitignore
```

## Modelling Assumptions

- Robot and obstacle footprints are modelled as circles.
- Collision checking is sample-based.
- Acceleration limits are configurable simulation parameters, not experimentally identified hardware limits.
- Physical motor dynamics, wheel slip, and torque saturation are not modelled.
- The simulation has not been validated on physical robot hardware.

## License

This project is released under the [MIT License](LICENSE).
