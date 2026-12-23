% Differential-Drive Robot Navigation Workbench
%
% Launch
%   unicycle_navigation_app                 - Open the interactive workbench
%   run_unicycle_navigation_app             - Launch script
%
% Planning
%   generate_c2_unicycle_motion_primitives   - Generate the C2 motion library
%   build_unicycle_lattice                   - Build the collision-checked state lattice
%   lattice_astar_multiobjective             - Search using multi-objective A*
%
% Trajectory generation and simulation
%   time_parameterize_unicycle_path          - Time-parameterize a mixed-motion path
%   unicycle_app_simulate_tracking           - Simulate two-layer closed-loop control
%   unicycle_app_plot_results                - Plot simulation results
%
% Validation
%   test_mixed_motion_time_parameterization  - Run the mixed-motion regression test
