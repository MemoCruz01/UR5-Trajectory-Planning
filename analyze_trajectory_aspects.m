%═══════════════════════════════════════════════════════════════════════════
% analyze_trajectory_aspects.m
%═══════════════════════════════════════════════════════════════════════════
% Comprehensive trajectory analysis across multiple aspects
%
% Analyzes:
% 1. Joint-space dynamics (angles, velocities, accelerations)
% 2. Cartesian-space dynamics (position, velocity, acceleration)
% 3. Trajectory smoothness and continuity
% 4. Manipulability and dexterity
% 5. Motion efficiency metrics

clear all; close all; clc;

fprintf('\n╔═══════════════════════════════════════════════════════════════╗\n');
fprintf('║         TRAJECTORY MOTION BEHAVIOR ANALYSIS                   ║\n');
fprintf('║         Multi-Aspect Evaluation for UR5 Arm                   ║\n');
fprintf('╚═══════════════════════════════════════════════════════════════╝\n\n');

% ─────────────────────────────────────────────────────────────────────
% LOAD TRAJECTORY DATA
% ─────────────────────────────────────────────────────────────────────

if ~isfile('trajectory_data.mat')
    fprintf('Error: trajectory_data.mat not found!\n');
    fprintf('Please run Main_Trajectory first.\n');
    return;
end

fprintf('Loading trajectory data...\n');
load('trajectory_data.mat');  % trajectory_matrix, waypoints
n_waypoints = size(trajectory_matrix, 1);
fprintf('✓ Loaded %d waypoints\n\n', n_waypoints);

% Create time vector (assuming 1 second per waypoint for analysis)
time = linspace(0, 1, n_waypoints)';
dt = time(2) - time(1);

% ═════════════════════════════════════════════════════════════════════════
% 1. JOINT-SPACE ANALYSIS
% ═════════════════════════════════════════════════════════════════════════

fprintf('Computing joint-space dynamics...\n');

joint_angles = trajectory_matrix;
joint_labels = {'θ₁ (Joint 1)', 'θ₂ (Joint 2)', 'θ₃ (Joint 3)', ...
                'θ₄ (Joint 4)', 'θ₅ (Joint 5)', 'θ₆ (Joint 6)'};

% Compute joint velocities (numerical differentiation)
joint_velocities = gradient(joint_angles, dt);

% Compute joint accelerations
joint_accelerations = gradient(joint_velocities, dt);

% Compute joint jerks
joint_jerks = gradient(joint_accelerations, dt);

% Summary statistics for each joint
fprintf('\n┌─ JOINT-SPACE METRICS ─────────────────────────────────┐\n');
for i = 1:6
    max_angle = max(abs(joint_angles(:, i)));
    max_vel = max(abs(joint_velocities(:, i)));
    max_acc = max(abs(joint_accelerations(:, i)));
    max_jerk = max(abs(joint_jerks(:, i)));
    
    fprintf('│ Joint %d:\n', i);
    fprintf('│   Max Angle:        %8.4f rad  (%7.2f°)\n', max_angle, rad2deg(max_angle));
    fprintf('│   Max Velocity:     %8.4f rad/s\n', max_vel);
    fprintf('│   Max Acceleration: %8.4f rad/s²\n', max_acc);
    fprintf('│   Max Jerk:         %8.4f rad/s³\n', max_jerk);
end
fprintf('└───────────────────────────────────────────────────────┘\n');

% ═════════════════════════════════════════════════════════════════════════
% 2. CARTESIAN-SPACE ANALYSIS
% ═════════════════════════════════════════════════════════════════════════

fprintf('\nComputing Cartesian-space dynamics...\n');

% Compute end-effector positions for all waypoints
ee_positions = zeros(n_waypoints, 3);
ee_velocities = zeros(n_waypoints, 3);
ee_accelerations = zeros(n_waypoints, 3);

for i = 1:n_waypoints
    T = forward_kinematics(joint_angles(i, :)');
    ee_positions(i, :) = T(1:3, 4)';
end

% Compute end-effector velocities
ee_velocities = gradient(ee_positions, dt);

% Compute end-effector accelerations
ee_accelerations = gradient(ee_velocities, dt);

% Compute end-effector speeds and accelerations
ee_speeds = sqrt(sum(ee_velocities.^2, 2));
ee_acc_magnitudes = sqrt(sum(ee_accelerations.^2, 2));
ee_path_length = sum(sqrt(sum(diff(ee_positions).^2, 2)));

fprintf('\n┌─ CARTESIAN-SPACE METRICS ─────────────────────────────┐\n');
fprintf('│ End-Effector Path Length:    %8.4f m\n', ee_path_length);
fprintf('│ Max Linear Speed:            %8.4f m/s\n', max(ee_speeds));
fprintf('│ Average Linear Speed:        %8.4f m/s\n', mean(ee_speeds));
fprintf('│ Max Linear Acceleration:     %8.4f m/s²\n', max(ee_acc_magnitudes));
fprintf('│ Average Linear Acceleration: %8.4f m/s²\n', mean(ee_acc_magnitudes));
fprintf('│\n');
fprintf('│ End-Effector Position:\n');
fprintf('│   Start: [%8.4f, %8.4f, %8.4f] m\n', ee_positions(1, :));
fprintf('│   End:   [%8.4f, %8.4f, %8.4f] m\n', ee_positions(end, :));
fprintf('└───────────────────────────────────────────────────────┘\n');

% ═════════════════════════════════════════════════════════════════════════
% 3. SMOOTHNESS AND CONTINUITY ANALYSIS
% ═════════════════════════════════════════════════════════════════════════

fprintf('\nAnalyzing smoothness and continuity...\n');

% Compute smoothness metrics
velocity_changes = gradient(ee_speeds, dt);
max_jerk_magnitude = max(sqrt(sum(joint_jerks.^2, 2)));

% Acceleration smoothness: measure of how smooth velocity changes are
accel_variance = var(ee_acc_magnitudes);

fprintf('\n┌─ SMOOTHNESS METRICS ──────────────────────────────────┐\n');
fprintf('│ Max Velocity Change Rate:    %8.4f m/s²\n', max(abs(velocity_changes)));
fprintf('│ Acceleration Variance:       %8.4e\n', accel_variance);
fprintf('│ Max Joint Jerk Magnitude:    %8.4f rad/s³\n', max_jerk_magnitude);
fprintf('│ Path Deviation (ideal line):%8.6f m\n', compute_path_deviation(ee_positions));
fprintf('└───────────────────────────────────────────────────────┘\n');

% ═════════════════════════════════════════════════════════════════════════
% 4. MANIPULABILITY ANALYSIS
% ═════════════════════════════════════════════════════════════════════════

fprintf('\nComputing manipulability and dexterity...\n');

jacobian_condition = zeros(n_waypoints, 1);
manipulability = zeros(n_waypoints, 1);

for i = 1:n_waypoints
    theta = joint_angles(i, :)';
    
    % Compute Jacobian numerically
    J = compute_jacobian_numerical(theta);
    
    % Condition number
    jacobian_condition(i) = cond(J);
    
    % Manipulability (sqrt of determinant)
    manipulability(i) = sqrt(abs(det(J' * J)));
end

fprintf('\n┌─ MANIPULABILITY METRICS ──────────────────────────────┐\n');
fprintf('│ Jacobian Condition Number:\n');
fprintf('│   Min:    %8.4f  (better dexterity)\n', min(jacobian_condition));
fprintf('│   Max:    %8.4f  (worse dexterity)\n', max(jacobian_condition));
fprintf('│   Mean:   %8.4f\n', mean(jacobian_condition));
fprintf('│\n');
fprintf('│ Manipulability Index:\n');
fprintf('│   Min:    %8.6f\n', min(manipulability));
fprintf('│   Max:    %8.6f\n', max(manipulability));
fprintf('│   Mean:   %8.6f\n', mean(manipulability));
fprintf('│\n');

% Count singularities or near-singularities
near_singular = sum(jacobian_condition > 100);
fprintf('│ Near-Singular Configurations: %d/%d\n', near_singular, n_waypoints);
fprintf('└───────────────────────────────────────────────────────┘\n');

% ═════════════════════════════════════════════════════════════════════════
% 5. MOTION EFFICIENCY ANALYSIS
% ═════════════════════════════════════════════════════════════════════════

fprintf('\nComputing motion efficiency metrics...\n');

% Total joint rotations
total_joint_motion = sum(abs(joint_angles(end, :) - joint_angles(1, :)));

% Trajectory action (integral of kinetic energy proxy)
joint_motion_cost = sum(sum(abs(joint_velocities))) * dt;
cartesian_motion_cost = sum(ee_speeds) * dt;

fprintf('\n┌─ MOTION EFFICIENCY METRICS ───────────────────────────┐\n');
fprintf('│ Total Joint Motion:     %8.4f rad  (%7.2f°)\n', ...
        total_joint_motion, rad2deg(total_joint_motion));
fprintf('│ Average Joint Speed:    %8.4f rad/s\n', mean(mean(abs(joint_velocities))));
fprintf('│ Total Cartesian Travel: %8.4f m\n', ee_path_length);
fprintf('│ Task Efficiency:        %8.4f m/rad  (cart motion / joint motion)\n', ...
        ee_path_length / total_joint_motion);
fprintf('└───────────────────────────────────────────────────────┘\n');

% ═════════════════════════════════════════════════════════════════════════
% VISUALIZATIONS
% ═════════════════════════════════════════════════════════════════════════

fprintf('\nGenerating visualizations...\n');

% Figure 1: Joint-Space Profiles
fig1 = figure('Name', 'Joint-Space Analysis', 'NumberTitle', 'off', ...
              'Position', [100, 100, 1400, 800]);

% Joint angles
for i = 1:3
    subplot(3, 3, i);
    plot(time, rad2deg(joint_angles(:, i)), 'b-', 'LineWidth', 2);
    xlabel('Normalized Time'); ylabel('Angle (°)');
    title(sprintf('%s - Position', joint_labels{i}));
    grid on;
end

% Joint velocities
for i = 1:3
    subplot(3, 3, i+3);
    plot(time, joint_velocities(:, i), 'r-', 'LineWidth', 2);
    xlabel('Normalized Time'); ylabel('Velocity (rad/s)');
    title(sprintf('%s - Velocity', joint_labels{i}));
    grid on;
end

% Joint accelerations
for i = 1:3
    subplot(3, 3, i+6);
    plot(time, joint_accelerations(:, i), 'g-', 'LineWidth', 2);
    xlabel('Normalized Time'); ylabel('Acceleration (rad/s²)');
    title(sprintf('%s - Acceleration', joint_labels{i}));
    grid on;
end

sgtitle('Joint 1-3 Dynamics Profile');

% Figure 2: Cartesian-Space Analysis
fig2 = figure('Name', 'Cartesian-Space Analysis', 'NumberTitle', 'off', ...
              'Position', [100, 100, 1400, 800]);

% EE position
subplot(2, 3, 1);
plot3(ee_positions(:, 1), ee_positions(:, 2), ee_positions(:, 3), ...
      'b-', 'LineWidth', 2);
hold on;
scatter3(ee_positions(1, 1), ee_positions(1, 2), ee_positions(1, 3), ...
         100, 'g', 'filled', 'DisplayName', 'Start');
scatter3(ee_positions(end, 1), ee_positions(end, 2), ee_positions(end, 3), ...
         100, 'r', 'filled', 'DisplayName', 'End');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('End-Effector Trajectory');
legend; grid on; axis equal;

% EE X, Y, Z positions over time
subplot(2, 3, 2);
plot(time, ee_positions(:, 1), 'r-', 'LineWidth', 2); hold on;
plot(time, ee_positions(:, 2), 'g-', 'LineWidth', 2);
plot(time, ee_positions(:, 3), 'b-', 'LineWidth', 2);
xlabel('Normalized Time'); ylabel('Position (m)');
title('EE Position Components');
legend('X', 'Y', 'Z'); grid on;

% EE velocity magnitude
subplot(2, 3, 3);
plot(time, ee_speeds, 'r-', 'LineWidth', 2);
xlabel('Normalized Time'); ylabel('Speed (m/s)');
title('End-Effector Speed Profile');
grid on;

% EE acceleration magnitude
subplot(2, 3, 4);
plot(time, ee_acc_magnitudes, 'g-', 'LineWidth', 2);
xlabel('Normalized Time'); ylabel('Acceleration (m/s²)');
title('End-Effector Acceleration Profile');
grid on;

% Velocity components
subplot(2, 3, 5);
plot(time, ee_velocities(:, 1), 'r-', 'LineWidth', 1.5); hold on;
plot(time, ee_velocities(:, 2), 'g-', 'LineWidth', 1.5);
plot(time, ee_velocities(:, 3), 'b-', 'LineWidth', 1.5);
xlabel('Normalized Time'); ylabel('Velocity (m/s)');
title('EE Velocity Components');
legend('V_x', 'V_y', 'V_z'); grid on;

% Acceleration components
subplot(2, 3, 6);
plot(time, ee_accelerations(:, 1), 'r-', 'LineWidth', 1.5); hold on;
plot(time, ee_accelerations(:, 2), 'g-', 'LineWidth', 1.5);
plot(time, ee_accelerations(:, 3), 'b-', 'LineWidth', 1.5);
xlabel('Normalized Time'); ylabel('Acceleration (m/s²)');
title('EE Acceleration Components');
legend('A_x', 'A_y', 'A_z'); grid on;

sgtitle('Cartesian-Space Dynamics Analysis');

% Figure 3: Manipulability and Quality Metrics
fig3 = figure('Name', 'Manipulability Analysis', 'NumberTitle', 'off', ...
              'Position', [100, 100, 1400, 600]);

% Jacobian condition number
subplot(1, 3, 1);
plot(time, jacobian_condition, 'b-', 'LineWidth', 2);
hold on; yline(100, 'r--', 'LineWidth', 2, 'DisplayName', 'Warning threshold');
xlabel('Normalized Time'); ylabel('Condition Number');
title('Jacobian Condition Number (lower = better)');
legend; grid on;

% Manipulability index
subplot(1, 3, 2);
plot(time, manipulability, 'g-', 'LineWidth', 2);
xlabel('Normalized Time'); ylabel('Manipulability');
title('Manipulability Index (higher = better)');
grid on;

% Joint motion distribution
subplot(1, 3, 3);
joint_ranges = max(abs(joint_angles)) - min(abs(joint_angles));
bar(1:6, joint_ranges);
xlabel('Joint Number'); ylabel('Angular Range (rad)');
title('Joint Motion Distribution');
grid on;

sgtitle('Manipulability and Quality Metrics');

% Figure 4: Motion Efficiency and Smoothness
fig4 = figure('Name', 'Motion Efficiency Analysis', 'NumberTitle', 'off', ...
              'Position', [100, 100, 1400, 600]);

% Velocity profile comparison
subplot(1, 3, 1);
plot(time, ee_speeds, 'g-', 'LineWidth', 2);
hold on;
plot(time, mean(ee_speeds) * ones(size(time)), 'r--', 'LineWidth', 2);
xlabel('Normalized Time'); ylabel('Speed (m/s)');
title('Speed Profile (green) vs Average (red)');
grid on;

% Acceleration profile
subplot(1, 3, 2);
plot(time, ee_acc_magnitudes, 'b-', 'LineWidth', 2);
hold on;
plot(time, mean(ee_acc_magnitudes) * ones(size(time)), 'r--', 'LineWidth', 2);
xlabel('Normalized Time'); ylabel('Acceleration (m/s²)');
title('Acceleration Profile vs Average');
grid on;

% Joint velocity distribution
subplot(1, 3, 3);
max_joint_vels = max(abs(joint_velocities));
bar(1:6, max_joint_vels);
xlabel('Joint Number'); ylabel('Max Velocity (rad/s)');
title('Max Velocity per Joint');
grid on;

sgtitle('Motion Efficiency and Velocity Profiles');

fprintf('✓ Visualizations complete\n\n');

% ═════════════════════════════════════════════════════════════════════════
% OVERALL SUMMARY
% ═════════════════════════════════════════════════════════════════════════

fprintf('╔═══════════════════════════════════════════════════════════════╗\n');
fprintf('║                   OVERALL MOTION EVALUATION                   ║\n');
fprintf('╚═══════════════════════════════════════════════════════════════╝\n\n');

fprintf('TRAJECTORY QUALITY GRADES:\n');
fprintf('─────────────────────────────────────────────────────────────\n');

% Grade smoothness
if max_jerk_magnitude < 10
    smoothness_grade = 'A (Excellent)';
elseif max_jerk_magnitude < 50
    smoothness_grade = 'B (Good)';
elseif max_jerk_magnitude < 100
    smoothness_grade = 'C (Fair)';
else
    smoothness_grade = 'D (Poor)';
end
fprintf('  Smoothness:              %s\n', smoothness_grade);

% Grade dexterity
avg_condition = mean(jacobian_condition);
if avg_condition < 50
    dexterity_grade = 'A (Very Dexterous)';
elseif avg_condition < 200
    dexterity_grade = 'B (Dexterous)';
elseif avg_condition < 500
    dexterity_grade = 'C (Acceptable)';
else
    dexterity_grade = 'D (Poor Dexterity)';
end
fprintf('  Dexterity:               %s (condition: %.1f)\n', dexterity_grade, avg_condition);

% Grade singularity avoidance
if near_singular == 0
    singularity_grade = 'A (No singularities)';
elseif near_singular <= 2
    singularity_grade = 'B (Minimal risk)';
else
    singularity_grade = 'C (Some risk)';
end
fprintf('  Singularity Avoidance:   %s\n', singularity_grade);

% Grade efficiency
if end_effector_efficiency(ee_path_length, total_joint_motion) > 0.3
    efficiency_grade = 'A (Efficient)';
elseif end_effector_efficiency(ee_path_length, total_joint_motion) > 0.2
    efficiency_grade = 'B (Reasonably efficient)';
else
    efficiency_grade = 'C (Less efficient)';
end
fprintf('  Efficiency:              %s\n', efficiency_grade);

fprintf('\nKEY RECOMMENDATIONS:\n');
fprintf('─────────────────────────────────────────────────────────────\n');

if max_jerk_magnitude > 50
    fprintf('  • Consider increasing interpolation points for smoother motion\n');
end

if avg_condition > 200
    fprintf('  • Trajectory passes near singularities; consider retiming\n');
end

if max(ee_speeds) > 1.0
    fprintf('  • End-effector peak speed is high (%.3f m/s)\n', max(ee_speeds));
end

fprintf('\n✓ Analysis complete!\n');
fprintf('  Generated figures: 4 comprehensive analysis plots\n\n');

% ═════════════════════════════════════════════════════════════════════════
% HELPER FUNCTIONS
% ═════════════════════════════════════════════════════════════════════════

function J = compute_jacobian_numerical(theta)
    % Numerical Jacobian computation
    delta = 1e-6;
    J = zeros(6, 6);
    
    T_nominal = forward_kinematics(theta);
    p_nominal = T_nominal(1:3, 4);
    
    for i = 1:6
        theta_pert = theta;
        theta_pert(i) = theta_pert(i) + delta;
        T_pert = forward_kinematics(theta_pert);
        p_pert = T_pert(1:3, 4);
        
        J(1:3, i) = (p_pert - p_nominal) / delta;
        J(4:6, i) = 0;  % Simplified: only translational part
    end
end

function deviation = compute_path_deviation(ee_positions)
    % Compute deviation from ideal straight line
    p_start = ee_positions(1, :);
    p_end = ee_positions(end, :);
    
    path_vector = p_end - p_start;
    path_length = norm(path_vector);
    path_direction = path_vector / path_length;
    
    max_deviation = 0;
    for i = 1:size(ee_positions, 1)
        point = ee_positions(i, :);
        point_vector = point - p_start;
        projection = dot(point_vector, path_direction);
        perpendicular = point_vector - projection * path_direction;
        deviation = norm(perpendicular);
        max_deviation = max(max_deviation, deviation);
    end
end

function efficiency = end_effector_efficiency(cart_distance, joint_motion)
    % Efficiency metric: Cartesian distance per radian of joint motion
    efficiency = cart_distance / joint_motion;
end
