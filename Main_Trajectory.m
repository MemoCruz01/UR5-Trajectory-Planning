%═══════════════════════════════════════════════════════════════════════════
% Main_Trajectory.m
%═══════════════════════════════════════════════════════════════════════════
% LINEAR CARTESIAN TRAJECTORY PLANNING
%
% OBJECTIVE:
%   Generate a linear Cartesian trajectory between two verified reachable
%   positions and compute the corresponding joint configurations
%
% WORKFLOW:
%   1. Display DH parameters and robot specifications
%   2. Define start and end points (Test Points 1 and 2)
%   3. Generate linear trajectory with n waypoints
%   4. Solve IK for each waypoint
%   5. Verify trajectory via forward kinematics
%   6. Display results and analysis
%
% OUTPUT:
%   - Trajectory waypoints (Cartesian space)
%   - Joint configurations for each waypoint
%   - Position errors and IK status
%   - Plots and summaries
%═══════════════════════════════════════════════════════════════════════════

clear all; close all; clc;

fprintf('\n');
fprintf('╔════════════════════════════════════════════════════════╗\n');
fprintf('║  LINEAR CARTESIAN TRAJECTORY PLANNING - UR5 ROBOT    ║\n');
fprintf('║         Phase 2: Trajectory Generation                ║\n');
fprintf('╚════════════════════════════════════════════════════════╝\n');
fprintf('\n');

% ═════════════════════════════════════════════════════════════════════════
% SECTION 1: ROBOT SETUP AND VERIFICATION
% ═════════════════════════════════════════════════════════════════════════

fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 1: DENAVIT-HARTENBERG PARAMETERS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\n');

DH_parameters();

% ═════════════════════════════════════════════════════════════════════════
% SECTION 2: DEFINE START AND END POINTS (VERIFIED REACHABLE POSITIONS)
% ═════════════════════════════════════════════════════════════════════════

fprintf('\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 2: VERIFIED REACHABLE TEST POINTS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\n');

% Test Point 1: Generated from θ = [0°, -45°, 45°, 0°, 0°, 0°]
theta_point1 = [0, -45*pi/180, 45*pi/180, 0, 0, 0]';
T_point1 = forward_kinematics(theta_point1);
P_point1 = T_point1(1:3, 4);

fprintf('✓ TEST POINT 1 (45-45° Symmetric Arm)\n');
fprintf('  Original Configuration: θ = [0°, -45°, 45°, 0°, 0°, 0°]\n');
fprintf('  Forward Kinematics Result:\n');
fprintf('  Position (m):  X = %.6f,  Y = %.6f,  Z = %.6f\n', P_point1(1), P_point1(2), P_point1(3));
fprintf('  Distance from origin: %.6f m\n', norm(P_point1));
fprintf('\n');

% Test Point 2: Generated from θ = [90°, -45°, 45°, 0°, 0°, 0°]
theta_point2 = [90*pi/180, -45*pi/180, 45*pi/180, 0, 0, 0]';
T_point2 = forward_kinematics(theta_point2);
P_point2 = T_point2(1:3, 4);

fprintf('✓ TEST POINT 2 (Rotated Symmetric Arm)\n');
fprintf('  Original Configuration: θ = [90°, -45°, 45°, 0°, 0°, 0°]\n');
fprintf('  Forward Kinematics Result:\n');
fprintf('  Position (m):  X = %.6f,  Y = %.6f,  Z = %.6f\n', P_point2(1), P_point2(2), P_point2(3));
fprintf('  Distance from origin: %.6f m\n', norm(P_point2));
fprintf('\n');

% ═════════════════════════════════════════════════════════════════════════
% SECTION 3: GENERATE LINEAR TRAJECTORY
% ═════════════════════════════════════════════════════════════════════════

fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 3: TRAJECTORY GENERATION\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\n');

n_waypoints = 11;  % 11 points: start + 9 intermediate + end
fprintf('Linear Cartesian Trajectory Interpolation:\n');
fprintf('  Start Point: P1 = [%.6f, %.6f, %.6f] m\n', P_point1(1), P_point1(2), P_point1(3));
fprintf('  End Point:   P2 = [%.6f, %.6f, %.6f] m\n', P_point2(1), P_point2(2), P_point2(3));
fprintf('  Number of waypoints: %d\n', n_waypoints);
fprintf('  Interpolation method: Linear (P(t) = P1 + t*(P2-P1), t ∈ [0,1])\n');
fprintf('\n');

tic;
[waypoints, trajectories, errors, status, traj_matrix] = ...
    generate_trajectory(P_point1, P_point2, n_waypoints, 'numerical');
toc;

fprintf('  ✓ Trajectory generation complete!\n');
fprintf('    Total solutions computed: %d\n', n_waypoints);

% ═════════════════════════════════════════════════════════════════════════
% SECTION 4: TRAJECTORY VERIFICATION
% ═════════════════════════════════════════════════════════════════════════

fprintf('\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 4: TRAJECTORY VERIFICATION\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\n');

% Verify each waypoint by computing forward kinematics
verified_trajectory = [];
all_successful = true;

fprintf('Waypoint Verification via Forward Kinematics:\n');
fprintf('┌────┬────────────────────────────────────┬──────────────┬──────────┐\n');
fprintf('│ WP │  Cartesian Position [m]            │ Error [mm]   │ Status   │\n');
fprintf('├────┼────────────────────────────────────┼──────────────┼──────────┤\n');

for i = 1:n_waypoints
    if strcmpi(status{i}, 'SUCCESS') && ~any(isnan(trajectories{i}))
        % Forward kinematics verification
        T_verify = forward_kinematics(trajectories{i});
        P_verify = T_verify(1:3, 4);
        
        % Position error vs original waypoint
        pos_error = norm(P_verify - waypoints(i, :)');
        
        verified_trajectory = [verified_trajectory; trajectories{i}'];
        
        fprintf('│ %2d │ [%8.6f, %8.6f, %8.6f] │ %10.4f    │ ✓ OK     │\n', ...
            i, waypoints(i,1), waypoints(i,2), waypoints(i,3), pos_error*1000);
    else
        all_successful = false;
        fprintf('│ %2d │ [%8.6f, %8.6f, %8.6f] │        -       │ ✗ FAILED │\n', ...
            i, waypoints(i,1), waypoints(i,2), waypoints(i,3));
    end
end

fprintf('└────┴────────────────────────────────────┴──────────────┴──────────┘\n');
fprintf('\n');

% ═════════════════════════════════════════════════════════════════════════
% SECTION 5: DETAILED TRAJECTORY TABLE
% ═════════════════════════════════════════════════════════════════════════

fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 5: COMPLETE TRAJECTORY DATA\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\n');

fprintf('Joint Configurations (in Radians):\n');
fprintf('┌────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┐\n');
fprintf('│ WP │    θ₁    │    θ₂    │    θ₃    │    θ₄    │    θ₅    │    θ₆    │\n');
fprintf('├────┼──────────┼──────────┼──────────┼──────────┼──────────┼──────────┤\n');

for i = 1:n_waypoints
    if strcmpi(status{i}, 'SUCCESS') && ~any(isnan(trajectories{i}))
        theta = trajectories{i};
        fprintf('│ %2d │ %8.4f │ %8.4f │ %8.4f │ %8.4f │ %8.4f │ %8.4f │\n', ...
            i, theta(1), theta(2), theta(3), theta(4), theta(5), theta(6));
    end
end

fprintf('└────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┘\n');
fprintf('\n');

fprintf('Joint Configurations (in Degrees):\n');
fprintf('┌────┬──────────┬──────────┬──────────┬──────────┬──────────┬──────────┐\n');
fprintf('│ WP │    θ₁    │    θ₂    │    θ₃    │    θ₄    │    θ₅    │    θ₆    │\n');
fprintf('├────┼──────────┼──────────┼──────────┼──────────┼──────────┼──────────┤\n');

for i = 1:n_waypoints
    if strcmpi(status{i}, 'SUCCESS') && ~any(isnan(trajectories{i}))
        theta_deg = trajectories{i} * 180/pi;
        fprintf('│ %2d │ %8.2f │ %8.2f │ %8.2f │ %8.2f │ %8.2f │ %8.2f │\n', ...
            i, theta_deg(1), theta_deg(2), theta_deg(3), theta_deg(4), theta_deg(5), theta_deg(6));
    end
end

fprintf('└────┴──────────┴──────────┴──────────┴──────────┴──────────┴──────────┘\n');
fprintf('\n');

% ═════════════════════════════════════════════════════════════════════════
% SECTION 6: TRAJECTORY ANALYSIS
% ═════════════════════════════════════════════════════════════════════════

fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 6: TRAJECTORY ANALYSIS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\n');

% Cartesian distance analysis
fprintf('Cartesian Path Analysis:\n');
fprintf('  Total Cartesian distance: %.6f m\n', norm(P_point2 - P_point1));
fprintf('  Segments per waypoint: %.6f m\n', norm(P_point2 - P_point1)/(n_waypoints-1));

% Joint motion analysis
total_joint_motion = 0;
for i = 2:size(verified_trajectory, 1)
    joint_diff = verified_trajectory(i, :) - verified_trajectory(i-1, :);
    total_joint_motion = total_joint_motion + norm(joint_diff);
end
fprintf('  Total joint motion: %.4f rad (%.2f°)\n', total_joint_motion, total_joint_motion*180/pi);
fprintf('  Average joint motion per segment: %.4f rad\n', total_joint_motion/(size(verified_trajectory,1)-1));

fprintf('\n');
fprintf('Position Error Analysis:\n');
max_error = 0;
mean_error = 0;
valid_errors = errors(errors > 0);
if ~isempty(valid_errors)
    max_error = max(valid_errors);
    mean_error = mean(valid_errors);
end
fprintf('  Maximum position error: %.6f m (%.4f mm)\n', max_error, max_error*1000);
fprintf('  Mean position error: %.6f m (%.4f mm)\n', mean_error, mean_error*1000);

fprintf('\n');
fprintf('Success Rate:\n');
successful_waypoints = sum(strcmpi(status, 'SUCCESS'));
fprintf('  Waypoints solved: %d / %d (%.1f%%)\n', ...
    successful_waypoints, n_waypoints, 100*successful_waypoints/n_waypoints);

% ═════════════════════════════════════════════════════════════════════════
% SECTION 7: PLOTS
% ═════════════════════════════════════════════════════════════════════════

fprintf('\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 7: VISUALIZATION\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\n');

% Create figure with multiple subplots
figure('Position', [100, 100, 1200, 800]);

% Subplot 1: 3D Cartesian trajectory
subplot(2, 3, 1);
plot3(waypoints(:, 1), waypoints(:, 2), waypoints(:, 3), 'b-', 'LineWidth', 2);
hold on;
plot3(waypoints(1, 1), waypoints(1, 2), waypoints(1, 3), 'go', 'MarkerSize', 10, 'LineWidth', 2);
plot3(waypoints(end, 1), waypoints(end, 2), waypoints(end, 3), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
plot3(P_point1(1), P_point1(2), P_point1(3), 'g^', 'MarkerSize', 12, 'LineWidth', 2);
plot3(P_point2(1), P_point2(2), P_point2(3), 'r^', 'MarkerSize', 12, 'LineWidth', 2);
xlabel('X [m]'); ylabel('Y [m]'); zlabel('Z [m]');
title('3D Cartesian Trajectory');
grid on; legend('Path', 'Start', 'End', 'P1', 'P2');
axis equal;

% Subplot 2: XY plane projection
subplot(2, 3, 2);
plot(waypoints(:, 1), waypoints(:, 2), 'b-', 'LineWidth', 2);
hold on;
plot(waypoints(1, 1), waypoints(1, 2), 'go', 'MarkerSize', 10, 'LineWidth', 2);
plot(waypoints(end, 1), waypoints(end, 2), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
xlabel('X [m]'); ylabel('Y [m]');
title('XY Plane Projection');
grid on; axis equal; legend('Path', 'Start', 'End');

% Subplot 3: XZ plane projection
subplot(2, 3, 3);
plot(waypoints(:, 1), waypoints(:, 3), 'b-', 'LineWidth', 2);
hold on;
plot(waypoints(1, 1), waypoints(1, 3), 'go', 'MarkerSize', 10, 'LineWidth', 2);
plot(waypoints(end, 1), waypoints(end, 3), 'ro', 'MarkerSize', 10, 'LineWidth', 2);
xlabel('X [m]'); zlabel('Z [m]');
title('XZ Plane Projection');
grid on; axis equal; legend('Path', 'Start', 'End');

% Subplot 4: Joint angles vs waypoint
subplot(2, 3, 4);
plot(1:size(verified_trajectory, 1), verified_trajectory(:, 1)*180/pi, '-o', 'LineWidth', 2);
hold on;
plot(1:size(verified_trajectory, 1), verified_trajectory(:, 2)*180/pi, '-s', 'LineWidth', 2);
plot(1:size(verified_trajectory, 1), verified_trajectory(:, 3)*180/pi, '-^', 'LineWidth', 2);
xlabel('Waypoint #'); ylabel('Angle [°]');
title('Joint Angles (θ₁, θ₂, θ₃)');
grid on; legend('θ₁', 'θ₂', 'θ₃');

% Subplot 5: Wrist joint angles vs waypoint
subplot(2, 3, 5);
plot(1:size(verified_trajectory, 1), verified_trajectory(:, 4)*180/pi, '-o', 'LineWidth', 2);
hold on;
plot(1:size(verified_trajectory, 1), verified_trajectory(:, 5)*180/pi, '-s', 'LineWidth', 2);
plot(1:size(verified_trajectory, 1), verified_trajectory(:, 6)*180/pi, '-^', 'LineWidth', 2);
xlabel('Waypoint #'); ylabel('Angle [°]');
title('Wrist Joint Angles (θ₄, θ₅, θ₆)');
grid on; legend('θ₄', 'θ₅', 'θ₆');

% Subplot 6: Cartesian position components
subplot(2, 3, 6);
plot(1:n_waypoints, waypoints(:, 1), '-o', 'LineWidth', 2);
hold on;
plot(1:n_waypoints, waypoints(:, 2), '-s', 'LineWidth', 2);
plot(1:n_waypoints, waypoints(:, 3), '-^', 'LineWidth', 2);
xlabel('Waypoint #'); ylabel('Position [m]');
title('Cartesian Position Components');
grid on; legend('X', 'Y', 'Z');

fprintf('  ✓ Plots generated and displayed\n');
fprintf('\n');

% ═════════════════════════════════════════════════════════════════════════
% SECTION 8: SUMMARY AND STATUS
% ═════════════════════════════════════════════════════════════════════════

fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 8: FINAL SUMMARY\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\n');

fprintf('╔════════════════════════════════════════════════════════╗\n');
if all_successful && successful_waypoints == n_waypoints
    fprintf('║  ✓✓✓ SUCCESS: COMPLETE TRAJECTORY VERIFIED           ║\n');
else
    fprintf('║  ⚠ PARTIAL SUCCESS: %d/%d waypoints solved          ║\n', ...
        successful_waypoints, n_waypoints);
end
fprintf('╚════════════════════════════════════════════════════════╝\n');

fprintf('\n');
fprintf('Trajectory Summary:\n');
fprintf('  ✓ Start Point:     [%.6f, %.6f, %.6f] m\n', P_point1(1), P_point1(2), P_point1(3));
fprintf('  ✓ End Point:       [%.6f, %.6f, %.6f] m\n', P_point2(1), P_point2(2), P_point2(3));
fprintf('  ✓ Total Distance:  %.6f m\n', norm(P_point2 - P_point1));
fprintf('  ✓ Waypoints:       %d\n', n_waypoints);
fprintf('  ✓ Successful IK:   %d/%d (%.1f%%)\n', ...
    successful_waypoints, n_waypoints, 100*successful_waypoints/n_waypoints);
fprintf('  ✓ Max Position Error: %.4f mm\n', max_error*1000);
fprintf('  ✓ Total Joint Motion: %.2f°\n', total_joint_motion*180/pi);

fprintf('\n');
fprintf('═══════════════════════════════════════════════════════════════\n');
fprintf('✓ LINEAR CARTESIAN TRAJECTORY PLANNING COMPLETE\n');
fprintf('═══════════════════════════════════════════════════════════════\n');
fprintf('\n');

% Save trajectory data for further use
save('trajectory_data.mat', 'waypoints', 'verified_trajectory', 'P_point1', 'P_point2', 'n_waypoints');
fprintf('Trajectory data saved to: trajectory_data.mat\n');
fprintf('\n');
