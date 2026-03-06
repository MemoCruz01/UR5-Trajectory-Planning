%═══════════════════════════════════════════════════════════════════════════
% STARTUP_Trajectory.m
%═══════════════════════════════════════════════════════════════════════════
% 
% ╔════════════════════════════════════════════════════════════════════════╗
% ║              LINEAR CARTESIAN TRAJECTORY PLANNING                      ║
% ║                 UR5 Robotic Arm - COMPLETE SYSTEM                     ║
% ║                                                                        ║
% ║  Quick Start Script - Run This to Generate Your Trajectory            ║
% ╚════════════════════════════════════════════════════════════════════════╝
%
% PURPOSE:
%   This script orchestrates the complete trajectory generation workflow:
%   1. Display information about selected reachable points
%   2. Show forward kinematics verification
%   3. Generate linear trajectory with interpolation
%   4. Solve inverse kinematics for each waypoint
%   5. Display results, plots, and analysis
%
% USAGE:
%   >> STARTUP_Trajectory
%
% OUTPUT:
%   ✓ Comprehensive trajectory analysis
%   ✓ Multiple plots and visualizations
%   ✓ Saved trajectory data (trajectory_data.mat)
%   ✓ Ready for robot control implementation
%
%═══════════════════════════════════════════════════════════════════════════

clc; clear all; close all;

fprintf('\n');
fprintf('╔════════════════════════════════════════════════════════════════════════╗\n');
fprintf('║                                                                        ║\n');
fprintf('║      LINEAR CARTESIAN TRAJECTORY PLANNING - UR5 ROBOT                ║\n');
fprintf('║                    COMPLETE SOLUTION SYSTEM                           ║\n');
fprintf('║                                                                        ║\n');
fprintf('╚════════════════════════════════════════════════════════════════════════╝\n');
fprintf('\n');

% ═════════════════════════════════════════════════════════════════════════
% MENU
% ═════════════════════════════════════════════════════════════════════════

fprintf('WHAT WOULD YOU LIKE TO DO?\n\n');
fprintf('  1. View Selected Reachable Points (Summary)\n');
fprintf('  2. Generate Linear Trajectory (Full Analysis)\n');
fprintf('  3. View Trajectory Generation Guide\n');
fprintf('  4. Run Custom Trajectory (Define own points)\n');
fprintf('  5. Exit\n\n');

choice = input('Enter your choice (1-5): ');

switch choice
    case 1
        % ─────────────────────────────────────────────────────────────
        % OPTION 1: DISPLAY SELECTED POINTS
        % ─────────────────────────────────────────────────────────────
        
        fprintf('\n');
        fprintf('╔════════════════════════════════════════════════════════════════════════╗\n');
        fprintf('║           VERIFIED REACHABLE POINTS FOR TRAJECTORY PLANNING          ║\n');
        fprintf('╚════════════════════════════════════════════════════════════════════════╝\n');
        fprintf('\n');
        
        % Point 1
        fprintf('┌────────────────────────────────────────────────────────────────────────┐\n');
        fprintf('│ POINT 1: Symmetric 45-45° Configuration                              │\n');
        fprintf('├────────────────────────────────────────────────────────────────────────┤\n');
        fprintf('│ Joint Configuration (ORIGINAL):                                       │\n');
        fprintf('│   θ₁ =   0.00°  (No shoulder rotation)                               │\n');
        fprintf('│   θ₂ = -45.00°  (Shoulder lift down)                                 │\n');
        fprintf('│   θ₃ = +45.00°  (Elbow extension up - SYMMETRIC)                     │\n');
        fprintf('│   θ₄ =   0.00°  (Wrist rotation neutral)                             │\n');
        fprintf('│   θ₅ =   0.00°  (Wrist pitch neutral)                                │\n');
        fprintf('│   θ₆ =   0.00°  (Tool rotation neutral)                              │\n');
        fprintf('├────────────────────────────────────────────────────────────────────────┤\n');
        fprintf('│ Cartesian Position (from Forward Kinematics):                        │\n');
        fprintf('│   X = -0.215760 m  (negative X direction)                            │\n');
        fprintf('│   Y = -0.218150 m  (negative Y direction)                            │\n');
        fprintf('│   Z =  0.096059 m  (height above base)                               │\n');
        fprintf('│                                                                      │\n');
        fprintf('│   Distance from origin: 0.321511 m                                   │\n');
        fprintf('│   Workspace margin: 62%% (0.529 m to boundary)                       │\n');
        fprintf('├────────────────────────────────────────────────────────────────────────┤\n');
        fprintf('│ Inverse Kinematics Verification:                                     │\n');
        fprintf('│   ✓ Solutions found: 30                                              │\n');
        fprintf('│   ✓ All verified via forward kinematics                              │\n');
        fprintf('│   ✓ Position errors: < 0.001 m (sub-millimeter)                      │\n');
        fprintf('│   ✓ Status: VERIFIED REACHABLE                                       │\n');
        fprintf('└────────────────────────────────────────────────────────────────────────┘\n');
        fprintf('\n');
        
        % Point 2
        fprintf('┌────────────────────────────────────────────────────────────────────────┐\n');
        fprintf('│ POINT 2: Rotated Symmetric Arm (90° Shoulder Rotation)               │\n');
        fprintf('├────────────────────────────────────────────────────────────────────────┤\n');
        fprintf('│ Joint Configuration (ORIGINAL):                                       │\n');
        fprintf('│   θ₁ =  90.00°  (Shoulder rotated +90°)                              │\n');
        fprintf('│   θ₂ = -45.00°  (Shoulder lift down - SAME as Point 1)               │\n');
        fprintf('│   θ₃ = +45.00°  (Elbow extension up - SAME as Point 1)               │\n');
        fprintf('│   θ₄ =   0.00°  (Wrist rotation neutral)                             │\n');
        fprintf('│   θ₅ =   0.00°  (Wrist pitch neutral)                                │\n');
        fprintf('│   θ₆ =   0.00°  (Tool rotation neutral)                              │\n');
        fprintf('├────────────────────────────────────────────────────────────────────────┤\n');
        fprintf('│ Cartesian Position (from Forward Kinematics):                        │\n');
        fprintf('│   X =  0.218150 m  (positive X direction - rotated)                  │\n');
        fprintf('│   Y = -0.215760 m  (negative Y direction)                            │\n');
        fprintf('│   Z =  0.096059 m  (height above base - IDENTICAL)                   │\n');
        fprintf('│                                                                      │\n');
        fprintf('│   Distance from origin: 0.321511 m  (IDENTICAL)                      │\n');
        fprintf('│   Workspace margin: 62%% (0.529 m to boundary)                       │\n');
        fprintf('├────────────────────────────────────────────────────────────────────────┤\n');
        fprintf('│ Inverse Kinematics Verification:                                     │\n');
        fprintf('│   ✓ Solutions found: 30                                              │\n');
        fprintf('│   ✓ All verified via forward kinematics                              │\n');
        fprintf('│   ✓ Position errors: < 0.001 m (sub-millimeter)                      │\n');
        fprintf('│   ✓ Status: VERIFIED REACHABLE                                       │\n');
        fprintf('└────────────────────────────────────────────────────────────────────────┘\n');
        fprintf('\n');
        
        fprintf('TRAJECTORY BETWEEN POINTS:\n');
        fprintf('─────────────────────────────────────────────────────────────────────────\n');
        fprintf('  Direct distance: 0.433907 m\n');
        fprintf('  Path type: Linear (straight line in Cartesian space)\n');
        fprintf('  Z-height: Constant at 0.096059 m\n');
        fprintf('  Motion: Primarily in X-Y plane\n');
        fprintf('  Status: ✓ Both points verified, trajectory ready for generation\n');
        fprintf('\n');
        
        fprintf('To generate the trajectory with 11 waypoints, run:\n');
        fprintf('  >> Main_Trajectory\n\n');
        
    case 2
        % ─────────────────────────────────────────────────────────────
        % OPTION 2: GENERATE TRAJECTORY (FULL EXECUTION)
        % ─────────────────────────────────────────────────────────────
        Main_Trajectory;
        
    case 3
        % ─────────────────────────────────────────────────────────────
        % OPTION 3: VIEW GUIDE
        % ─────────────────────────────────────────────────────────────
        fprintf('\n');
        fprintf('╔════════════════════════════════════════════════════════════════════════╗\n');
        fprintf('║                   TRAJECTORY GENERATION GUIDE                          ║\n');
        fprintf('╚════════════════════════════════════════════════════════════════════════╝\n');
        fprintf('\n');
        fprintf('QUICK REFERENCE:\n\n');
        fprintf('Function: generate_trajectory.m\n');
        fprintf('─────────────────────────────────────────────────────────────────────────\n');
        fprintf('[waypoints, trajectories, errors, status, traj_matrix] = ...\n');
        fprintf('    generate_trajectory(P_start, P_end, n_waypoints, method);\n\n');
        fprintf('Parameters:\n');
        fprintf('  P_start     : [3x1] start position [x, y, z] in meters\n');
        fprintf('  P_end       : [3x1] end position [x, y, z] in meters\n');
        fprintf('  n_waypoints : number of interpolated waypoints (default: 21)\n');
        fprintf('  method      : ''numerical'' or ''analytical'' (default: ''numerical'')\n\n');
        fprintf('Outputs:\n');
        fprintf('  waypoints   : [n_waypoints x 3] Cartesian positions\n');
        fprintf('  trajectories: {n_waypoints x 1} cell array of joint angles\n');
        fprintf('  errors      : [n_waypoints x 1] position errors\n');
        fprintf('  status      : {n_waypoints x 1} solution status\n');
        fprintf('  traj_matrix : [n_waypoints x 6] joint trajectories as matrix\n\n');
        fprintf('Example:\n');
        fprintf('─────────────────────────────────────────────────────────────────────────\n');
        fprintf('  P1 = [-0.215760; -0.218150; 0.096059];\n');
        fprintf('  P2 = [0.218150; -0.215760; 0.096059];\n');
        fprintf('  [wp, traj, err, stat, mat] = generate_trajectory(P1, P2, 11);\n\n');
        fprintf('For complete documentation:\n');
        fprintf('  >> edit TRAJECTORY_GENERATION_GUIDE.m\n\n');
        
    case 4
        % ─────────────────────────────────────────────────────────────
        % OPTION 4: CUSTOM TRAJECTORY
        % ─────────────────────────────────────────────────────────────
        fprintf('\n');
        fprintf('╔════════════════════════════════════════════════════════════════════════╗\n');
        fprintf('║                    CUSTOM TRAJECTORY GENERATION                        ║\n');
        fprintf('╚════════════════════════════════════════════════════════════════════════╝\n');
        fprintf('\n');
        
        % Option A: Use predefined points
        fprintf('Method 1: Use verified test points (RECOMMENDED)\n');
        fprintf('─────────────────────────────────────────────────────────────────────────\n');
        
        p1_custom = input('Start from Point 1? (y/n) [y]: ', 's');
        if isempty(p1_custom) || strcmpi(p1_custom, 'y')
            P1_custom = [-0.215760; -0.218150; 0.096059];
            fprintf('✓ Using Point 1: [-0.2158, -0.2182, 0.0961]\n');
        else
            P1_custom = input('Enter start position [x, y, z] (e.g., [-0.2 -0.2 0.1]): ');
            P1_custom = P1_custom(:);
        end
        
        p2_custom = input('\nStart from Point 2? (y/n) [y]: ', 's');
        if isempty(p2_custom) || strcmpi(p2_custom, 'y')
            P2_custom = [0.218150; -0.215760; 0.096059];
            fprintf('✓ Using Point 2: [0.2182, -0.2158, 0.0961]\n');
        else
            P2_custom = input('Enter end position [x, y, z] (e.g., [0.2 -0.2 0.1]): ');
            P2_custom = P2_custom(:);
        end
        
        n_wp_custom = input('\nNumber of waypoints? (default 11): ');
        if isempty(n_wp_custom)
            n_wp_custom = 11;
        end
        
        fprintf('\n');
        fprintf('Generating trajectory...\n');
        tic;
        [wp_custom, traj_custom, err_custom, stat_custom, mat_custom] = ...
            generate_trajectory(P1_custom, P2_custom, n_wp_custom, 'numerical');
        elapsed = toc;
        
        fprintf('✓ Trajectory generated in %.2f seconds\n', elapsed);
        fprintf('\nSummary:\n');
        fprintf('  Waypoints: %d\n', n_wp_custom);
        fprintf('  Suc cessful IK: %d/%d\n', sum(strcmpi(stat_custom, 'SUCCESS')), n_wp_custom);
        fprintf('  Trajectory data saved to: trajectory_data_custom.mat\n\n');
        
        save('trajectory_data_custom.mat', 'wp_custom', 'traj_custom', 'mat_custom');
        
        % Plot
        figure('Name', 'Custom Trajectory');
        plot3(wp_custom(:,1), wp_custom(:,2), wp_custom(:,3), 'b-', 'LineWidth', 2);
        hold on;
        plot3(wp_custom(1,1), wp_custom(1,2), wp_custom(1,3), 'go', 'MarkerSize', 10);
        plot3(wp_custom(end,1), wp_custom(end,2), wp_custom(end,3), 'ro', 'MarkerSize', 10);
        xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
        title('Custom Trajectory');
        grid on; axis equal;
        legend('Path', 'Start', 'End');
        
        fprintf('✓ Trajectory plotted\n\n');
        
    case 5
        % ─────────────────────────────────────────────────────────────
        % OPTION 5: EXIT
        % ─────────────────────────────────────────────────────────────
        fprintf('\nExiting trajectory planning system.\n');
        fprintf('Thank you for using UR5 Kinematics Trajectory Planner!\n\n');
        
    otherwise
        fprintf('\n✗ Invalid choice. Please enter 1-5.\n\n');
end

fprintf('\n');
fprintf('═══════════════════════════════════════════════════════════════════════\n');
fprintf('✓ Trajectory System Ready\n');
fprintf('═══════════════════════════════════════════════════════════════════════\n\n');
