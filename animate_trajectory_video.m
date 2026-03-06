%═══════════════════════════════════════════════════════════════════════════
% animate_trajectory_video.m
%═══════════════════════════════════════════════════════════════════════════
% Create smooth animated video of robot trajectory
%
% Creates interpolated trajectory for smooth motion and saves as MP4 video
% Displays robot links, joints, and end-effector trajectory trace

clear all; close all; clc;

fprintf('\n╔═══════════════════════════════════════════════════════╗\n');
fprintf('║    3D ROBOT TRAJECTORY VISUALIZATION AND VIDEO        ║\n');
fprintf('╚═══════════════════════════════════════════════════════╝\n\n');

% ─────────────────────────────────────────────────────────────────────
% LOAD TRAJECTORY DATA
% ─────────────────────────────────────────────────────────────────────

if ~isfile('trajectory_data.mat')
    fprintf('Error: trajectory_data.mat not found!\n');
    fprintf('Please run Main_Trajectory first.\n');
    return;
end

fprintf('Loading trajectory data...\n');
load('trajectory_data.mat');  % Loads: waypoints, trajectory_matrix, errors, status

n_waypoints = size(trajectory_matrix, 1);
fprintf('✓ Loaded %d waypoints\n\n', n_waypoints);

% ─────────────────────────────────────────────────────────────────────
% INTERPOLATE FOR SMOOTH ANIMATION (CARTESIAN SPACE)
% ─────────────────────────────────────────────────────────────────────

fprintf('Interpolating trajectory for smooth Cartesian motion...\n');

% Create interpolation with more points for smoothness
n_interpolate = 10;  % Interpolate 10 points between each waypoint (smoother)
n_frames = (n_waypoints - 1) * n_interpolate + 1;

fprintf('  Original waypoints: %d\n', n_waypoints);
fprintf('  Interpolation factor: %d\n', n_interpolate);
fprintf('  Total animation frames: %d\n', n_frames);

% Step 1: Extract Cartesian positions of original waypoints
fprintf('  Extracting Cartesian positions...\n');
cartesian_points = zeros(n_waypoints, 3);
for i = 1:n_waypoints
    T = forward_kinematics(trajectory_matrix(i, :)');
    cartesian_points(i, :) = T(1:3, 4)';
end

% Step 2: Interpolate in Cartesian space
fprintf('  Performing Cartesian interpolation...\n');
cartesian_smooth = zeros(n_frames, 3);
frame_idx = 1;

for i = 1:(n_waypoints - 1)
    p_current = cartesian_points(i, :);
    p_next = cartesian_points(i+1, :);
    
    for t = 0:(n_interpolate-1)
        alpha = t / n_interpolate;
        cartesian_smooth(frame_idx, :) = (1-alpha) * p_current + alpha * p_next;
        frame_idx = frame_idx + 1;
    end
end

cartesian_smooth(end, :) = cartesian_points(end, :);

% Step 3: Solve IK for each Cartesian point
fprintf('  Solving IK for interpolated waypoints...\n');
trajectory_smooth = zeros(n_frames, 6);

% Use the first waypoint's solution as starting point for continuity
theta_previous = trajectory_matrix(1, :);

for frame = 1:n_frames
    target_pos = cartesian_smooth(frame, :);
    
    % For better continuity, use previous solution as initial guess
    theta_options = optimset('Display', 'off', 'MaxIter', 1000, 'TolFun', 1e-6);
    
    % Solve IK with previous solution as initial guess for continuity
    objective = @(theta) compute_ik_error(theta, target_pos);
    [theta_sol, ~] = fminunc(objective, theta_previous, theta_options);
    
    trajectory_smooth(frame, :) = theta_sol;
    theta_previous = theta_sol;  % Use this solution for next frame
    
    % Show progress
    if mod(frame, max(1, n_frames/10)) == 0
        fprintf('    Frame %d/%d: position [%.4f, %.4f, %.4f]\n', ...
                frame, n_frames, target_pos(1), target_pos(2), target_pos(3));
    end
end

fprintf('✓ Smooth Cartesian interpolation complete\n\n');

% ─────────────────────────────────────────────────────────────────────
% CREATE FIGURE FOR VISUALIZATION
% ─────────────────────────────────────────────────────────────────────

fprintf('Creating visualization...\n');

fig = figure('Name', 'UR5 Trajectory Animation', 'NumberTitle', 'off', ...
             'Position', [100, 100, 1200, 600]);

ax1 = subplot(1, 2, 1);
ax2 = subplot(1, 2, 2);

% ─────────────────────────────────────────────────────────────────────
% CREATE VIDEO WRITER
% ─────────────────────────────────────────────────────────────────────

fprintf('Setting up video writer...\n');

video_filename = 'robot_trajectory.mp4';
v = VideoWriter(video_filename, 'MPEG-4');
v.FrameRate = 30;  % 30 frames per second
open(v);

fprintf('Video will be saved as: %s\n\n', video_filename);

% ─────────────────────────────────────────────────────────────────────
% ANIMATE ROBOT MOTION
% ─────────────────────────────────────────────────────────────────────

fprintf('Animating robot motion and recording frames...\n');
fprintf('Progress: ');

ee_trace = [];  % Track end-effector path

for frame = 1:n_frames
    % Get joint angles for this frame
    theta = trajectory_smooth(frame, :)';
    
    % Compute all joint positions
    joint_pos = compute_joint_positions(theta);
    
    % Get end-effector position
    T_ee = forward_kinematics(theta);
    ee_pos = T_ee(1:3, 4)';
    ee_trace = [ee_trace; ee_pos];
    
    % Determine which original waypoint we're closest to
    frame_progress = (frame - 1) / (n_frames - 1);
    waypoint_num = round(frame_progress * (n_waypoints - 1)) + 1;
    
    % Plot robot configuration on ax1
    visualize_robot_3d(ax1, joint_pos, ee_trace, waypoint_num);
    
    % Plot end-effector trajectory on ax2
    cla(ax2);
    if size(ee_trace, 1) > 1
        plot3(ax2, ee_trace(:, 1), ee_trace(:, 2), ee_trace(:, 3), ...
              'b-', 'LineWidth', 2);
        hold(ax2, 'on');
        scatter3(ax2, ee_trace(1, 1), ee_trace(1, 2), ee_trace(1, 3), ...
                 100, 'g', 'filled', 'DisplayName', 'Start');
        scatter3(ax2, ee_pos(1), ee_pos(2), ee_pos(3), ...
                 150, 'r', 'filled', 'DisplayName', 'Current');
        scatter3(ax2, ee_trace(end, 1), ee_trace(end, 2), ee_trace(end, 3), ...
                 100, 'k', 'filled', 'DisplayName', 'End');
        hold(ax2, 'off');
        legend(ax2, 'Location', 'best');
    end
    
    axis(ax2, 'equal');
    grid(ax2, 'on');
    xlabel(ax2, 'X (m)');
    ylabel(ax2, 'Y (m)');
    zlabel(ax2, 'Z (m)');
    title(ax2, sprintf('End-Effector Trajectory (Frame %d/%d)', frame, n_frames));
    view(ax2, [45, 30]);
    axis(ax2, [-0.35, 0.35, -0.35, 0.35, -0.05, 0.35]);
    
    % Capture frame
    frame_image = getframe(fig);
    writeVideo(v, frame_image);
    
    % Progress indicator
    if mod(frame, max(1, n_frames/20)) == 0
        fprintf('%d%%...', round(100*frame/n_frames));
    end
end

close(v);
fprintf('\n✓ Animation complete\n\n');

% ─────────────────────────────────────────────────────────────────────
% SUMMARY
% ─────────────────────────────────────────────────────────────────────

fprintf('═════════════════════════════════════════════════════════\n');
fprintf('VISUALIZATION SUMMARY\n');
fprintf('═════════════════════════════════════════════════════════\n');
fprintf('Video file created: %s\n', video_filename);
fprintf('Video duration: %.2f seconds\n', n_frames / v.FrameRate);
fprintf('Frame rate: %d fps\n', v.FrameRate);
fprintf('Total frames: %d\n', n_frames);
fprintf('Original waypoints: %d\n', n_waypoints);
fprintf('Interpolation factor: %d×\n', n_interpolate);
fprintf('Total joint motion: %.2f radians (%.2f°)\n', ...
        norm(trajectory_matrix(end, :) - trajectory_matrix(1, :)), ...
        rad2deg(norm(trajectory_matrix(end, :) - trajectory_matrix(1, :))));
fprintf('\nEnd-effector trajectory:\n');
fprintf('  Start: [%.4f, %.4f, %.4f] m\n', waypoints(1, 1), waypoints(1, 2), waypoints(1, 3));
fprintf('  End:   [%.4f, %.4f, %.4f] m\n', waypoints(end, 1), waypoints(end, 2), waypoints(end, 3));
fprintf('  Distance: %.4f m\n', norm(waypoints(end, :) - waypoints(1, :)));
fprintf('═════════════════════════════════════════════════════════\n\n');

fprintf('✓ Video ready to view!\n');
fprintf('  Play: robot_trajectory.mp4\n\n');

% ═════════════════════════════════════════════════════════════════════════
% HELPER FUNCTION: Compute IK Error
% ═════════════════════════════════════════════════════════════════════════

function error = compute_ik_error(theta, target_position)
    % Compute position error for IK solver
    % Returns the Euclidean distance between achieved and target position
    
    T = forward_kinematics(theta);
    achieved_position = T(1:3, 4)';
    error = norm(achieved_position - target_position);
end

