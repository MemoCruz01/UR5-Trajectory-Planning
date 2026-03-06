%═══════════════════════════════════════════════════════════════════════════
% visualize_trajectory_static.m
%═══════════════════════════════════════════════════════════════════════════
% Quick static visualization showing robot at key waypoints
% Displays 4 snapshots: Start, 1/3, 2/3, End

clear all; close all; clc;

fprintf('\n╔═══════════════════════════════════════════════════════╗\n');
fprintf('║    STATIC TRAJECTORY VISUALIZATION                      ║\n');
fprintf('╚═══════════════════════════════════════════════════════╝\n\n');

% Load trajectory data
if ~isfile('trajectory_data.mat')
    fprintf('Error: trajectory_data.mat not found!\n');
    fprintf('Please run Main_Trajectory first.\n');
    return;
end

fprintf('Loading trajectory data...\n');
load('trajectory_data.mat');

n_waypoints = size(trajectory_matrix, 1);

% Select key waypoints for display
key_indices = [1, ...
               round(n_waypoints/3), ...
               round(2*n_waypoints/3), ...
               n_waypoints];

% Create figure with 4 subplots
fig = figure('Name', 'UR5 Trajectory - Static Views', 'NumberTitle', 'off', ...
             'Position', [100, 100, 1400, 1000]);

% Compute end-effector trajectory for reference
ee_trace = zeros(n_waypoints, 3);
for i = 1:n_waypoints
    T = forward_kinematics(trajectory_matrix(i, :)');
    ee_trace(i, :) = T(1:3, 4)';
end

fprintf('✓ Data loaded\n\n');
fprintf('Creating 4 snapshot views...\n');

% Plot each key position
for idx = 1:4
    ax = subplot(2, 2, idx);
    
    waypoint_idx = key_indices(idx);
    theta = trajectory_matrix(waypoint_idx, :)';
    joint_pos = compute_joint_positions(theta);
    
    % Find which waypoints to show in trace (up to current waypoint)
    trace_indices = 1:waypoint_idx;
    ee_trace_partial = ee_trace(trace_indices, :);
    
    visualize_robot_3d(ax, joint_pos, ee_trace_partial, waypoint_idx);
    
    % Add text with joint configuration
    joint_deg = rad2deg(theta);
    text_str = sprintf('Waypoint %d\n', waypoint_idx);
    text_str = [text_str, sprintf('θ₁:%.1f° θ₂:%.1f°\n', joint_deg(1), joint_deg(2))];
    text_str = [text_str, sprintf('θ₃:%.1f° θ₄:%.1f°\n', joint_deg(3), joint_deg(4))];
    text_str = [text_str, sprintf('θ₅:%.1f° θ₆:%.1f°', joint_deg(5), joint_deg(6))];
    
    text(ax, 0.02, 0.98, text_str, 'Units', 'normalized', 'VerticalAlignment', 'top', ...
         'BackgroundColor', 'white', 'EdgeColor', 'black', 'Margin', 5, 'FontSize', 9);
end

sgtitle('UR5 Trajectory Visualization - Key Waypoints', 'FontSize', 14, 'FontWeight', 'bold');

fprintf('✓ Visualization complete\n\n');

% ─────────────────────────────────────────────────────────────────────
% SUMMARY
% ─────────────────────────────────────────────────────────────────────

fprintf('═════════════════════════════════════════════════════════\n');
fprintf('STATIC VISUALIZATION SUMMARY\n');
fprintf('═════════════════════════════════════════════════════════\n');
fprintf('Waypoints shown: %d\n', length(key_indices));
fprintf('  Snapshot 1 (Top-left):    Waypoint %d (Start)\n', key_indices(1));
fprintf('  Snapshot 2 (Top-right):   Waypoint %d (1/3)\n', key_indices(2));
fprintf('  Snapshot 3 (Bottom-left): Waypoint %d (2/3)\n', key_indices(3));
fprintf('  Snapshot 4 (Bottom-right): Waypoint %d (End)\n', key_indices(4));

fprintf('\nRobot Description:\n');
fprintf('  Color coding:\n');
fprintf('    - Red tones: Links 1-3 (shoulder, arm)\n');
fprintf('    - Green tones: Links 4-5 (wrist base)\n');
fprintf('    - Blue: Link 6 (tool)\n');
fprintf('    - Black dots: Joint positions\n');
fprintf('    - Blue sphere: End-effector\n');
fprintf('    - Blue dashed: End-effector trajectory\n');

fprintf('═════════════════════════════════════════════════════════\n\n');

fprintf('✓ Figure displayed and ready for saving\n');
fprintf('  Use File > Save As to save as image\n\n');
