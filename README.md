# Differential-Drive Robot Navigation Workbench

An interactive MATLAB application for planning and simulating autonomous navigation of a differential-drive (unicycle-model) robot. The workbench combines motion-primitive generation, collision-checked State Lattice planning, multi-objective A* search, trajectory time-parameterization, and two-layer closed-loop tracking.

The complete workflow runs in MATLAB. **Simulink is not required.**

## Features

- Interactive 2D environment editor with draggable start and goal poses.
- Circular obstacles that can be added, moved, resized, edited in a table, and deleted.
- C2 curved motion primitives with zero geometric curvature at their endpoints.
- State Lattice construction using position and heading discretization.
- Multi-objective A* planning with path-length, obstacle-clearance, curvature, smoothness, rotation, and reverse-motion costs.
- Time-parameterization for forward motion, reverse motion, curved motion, and in-place rotations.
- Controller-aware retiming against configurable velocity and acceleration constraints.
- Explicit two-layer trajectory tracking and velocity/torque plant model, integrated with fixed-step RK4.
- LaTeX-formatted UI labels, map axes, and result figures.
- Export of scenario and simulation data to MATLAB `.mat` files.

## Requirements

- MATLAB R2021a or newer.
- MATLAB desktop UI support (`uifigure`, `uiaxes`, `uitabgroup`, `uislider`, `uitable`).
- No additional MATLAB toolbox is intentionally required.

The LaTeX interpreter is used for UI labels, axes, ticks, titles, and figure annotations. Button text uses LaTeX when the MATLAB release exposes the corresponding property.

## Quick start

1. Clone or download this repository.
2. In MATLAB, change the Current Folder to the repository root.
3. Launch the workbench:

```matlab
unicycle_navigation_app
```

Alternatively, run:

```matlab
run_unicycle_navigation_app
```

The application adds its own folder to the MATLAB path and creates the `output/` directory when needed. A starter motion-primitive configuration is included in `data/`.

## Using the workbench

### 1. Configure the environment

Use the **Scenario** tab to:

- Set the start and goal positions and headings.
- Drag the start and goal markers directly on the map.
- Add circular obstacles by enabling the add-obstacle tool and clicking the map.
- Select, move, resize, edit, or delete obstacles.
- Restore the default environment.

Start and goal positions are snapped to the lattice position grid. Headings are snapped to the lattice heading bins.

### 2. Configure constraints and controllers

Use the **Limits** tab to edit:

- Map bounds.
- Robot footprint radius and safety margin.
- Maximum linear and angular velocity.
- Tangential, angular, and lateral acceleration limits.
- Simulation sample time, settling interval, and retiming target utilization.

Use the **Controller** tab to tune the outer- and inner-loop gains:

- Outer-loop tracking gains: \(k_x\), \(k_y\), and \(k_\theta\).
- Inner-loop velocity gains: \(K_{p,v}\) and \(K_{p,\omega}\).

Use the **Planner** tab to tune the multi-objective A* cost weights.

### 3. Plan and simulate

Open the **Pipeline** tab. The main workflow uses two actions:

1. **Plan path** generates the C2 motion-primitive library in the background, builds the collision-checked State Lattice, and runs multi-objective A*. The primitive-library diagnostic plot is suppressed during this operation. The resulting path is displayed on the map.
2. **Run simulation** time-parameterizes the selected path, performs controller-aware retiming, and runs the closed-loop MATLAB simulation.

After a successful simulation:

- Select **Show tracking figures** to open detailed plots.
- Select **Export scenario and results** to save the run.

The simulation action is disabled until a path has been planned successfully. Changes to the environment, start/goal, limits, or planner weights invalidate the previous path. Controller-gain changes are applied to the next simulation.

## Navigation and control method

### Robot model

The simulated state is

\[
q = [x,\;y,\;\theta,\;v,\;\omega]^T.
\]

The differential-drive kinematic equations are

\[
\dot{x}=v\cos\theta,\qquad
\dot{y}=v\sin\theta,\qquad
\dot{\theta}=\omega.
\]

### Motion primitives and State Lattice

The motion library contains 96 primitives:

- 32 base primitives for forward motion, reverse motion, and in-place rotation.
- 64 curved primitives spanning eight heading bins, both travel directions, both turning directions, and two displacement variants.

Curved primitives are cubic Bézier paths designed to connect lattice configurations with aligned position and heading and zero geometric curvature at both endpoints. The lattice uses the grid spacing and heading resolution stored in the bundled starter configuration.

Each lattice edge represents a motion primitive. Collision checking accounts for the circular robot footprint, circular obstacle radii, and the configured safety margin.

### Multi-objective A* search

The search objective combines weighted terms for:

- Travelled path length.
- Obstacle clearance.
- Curvature magnitude.
- Curvature variation between consecutive primitives.
- In-place rotation and reverse-motion penalties.

The search state retains the incoming primitive so that transition-dependent curvature costs are evaluated consistently.

### Time-parameterization

The selected geometric path is converted into a time-indexed reference. The time-parameterizer supports forward and reverse translation, curved motion, and in-place rotation. It enforces configured speed and acceleration constraints using forward/backward speed propagation and phase-wise time scaling.

The controller-aware retiming procedure simulates the closed-loop response and increases the trajectory duration when configured acceleration targets are exceeded.

### Two-layer tracking controller

The outer controller uses the reference pose and velocity together with body-frame tracking errors to generate desired linear and angular velocities. The inner proportional velocity controller tracks those commands and produces the model's wheel torque signals.

The velocity-loop model is

\[
\dot{v}=K_v(v_d-v),\qquad
\dot{\omega}=K_\omega(\omega_d-\omega),
\]

with the nominal gains set in the controller configuration. The full simulation is integrated using fixed-step fourth-order Runge–Kutta (RK4).

## Default configuration

The following values define the initial editable scenario and nominal simulation setup. They can be changed through the UI.

| Parameter | Default |
|---|---:|
| Robot diameter | 0.50 m |
| Robot footprint radius | 0.25 m |
| Safety margin | 0.05 m |
| Maximum linear speed | 2.00 m/s |
| Maximum angular speed | 1.00 rad/s |
| Tangential acceleration limit | 0.50 m/s² |
| Angular acceleration limit | 1.00 rad/s² |
| Lateral acceleration limit | 0.50 m/s² |
| Simulation sample time | 0.01 s |
| Start pose | \([-4, -3, 0]\) |
| Goal pose | \([4, 3, \pi/2]\) |

The acceleration limits are configurable design values. They are not identified hardware limits. No physical wheel-torque saturation is applied because no motor torque rating is included in the model configuration.

The default map bounds are \(x\in[-5,5]\) m and \(y\in[-4,4]\) m. The default circular obstacles are specified as rows of `[x, y, radius]`:

```text
[-2.5, -1.0, 0.35]
[-1.0,  1.5, 0.45]
[ 0.5, -1.5, 0.40]
[ 1.5,  1.5, 0.50]
[ 3.0, -0.5, 0.35]
```

These positions and sizes are example simulation geometry and can be edited in the application.

## Repository structure

```text
unicycle-navigation-workbench/
├── data/
│   └── unicycle_motion_primitives.mat
├── output/
│   └── .gitkeep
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
└── .gitignore
```

## Tests

A regression script checks a mixed sequence containing forward translation, an in-place rotation, and another forward translation.

Run it from the repository root:

```matlab
run('test_mixed_motion_time_parameterization.m')
```

The test checks that translational velocity is zero during the rotation phase and that the rotation starts and finishes at zero angular velocity.

## Outputs

Generated motion libraries and exported application results are written to `output/`. The export function saves the scenario, parameters, planner weights, primitive library, lattice, planned path, selected primitives, time-parameterized trajectory, tracking data, and retiming report when available.

Generated outputs are excluded from version control by `.gitignore`; the `output/` folder is retained with `.gitkeep`.

## Limitations and modelling notes

- The robot and obstacle footprints are modelled as circles.
- Collision checking is sample-based. It is not a formal continuous-time swept-volume collision certificate.
- Acceleration constraints are configurable design parameters and should be validated against a physical platform before deployment.
- The model does not include identified motor dynamics, measured wheel inertia, friction, wheel slip, or physical torque saturation.
- The planner uses a fixed lattice position and heading resolution defined by the bundled starter configuration.
- The retiming procedure is an iterative engineering method, not a globally time-optimal trajectory solver.
- The current simulation is a numerical model; it does not replace hardware validation.

## License

This project is distributed under the **MIT License**. See the [`LICENSE`](LICENSE) file for the full license text.

Before publishing, replace `[Copyright Holder]` in `LICENSE` with the name of the person or organization that owns the copyright in this project.

The MIT License permits use, modification, distribution, sublicensing, and commercial use, provided the copyright and license notice are included with copies or substantial portions of the software. The software is provided without warranty.
