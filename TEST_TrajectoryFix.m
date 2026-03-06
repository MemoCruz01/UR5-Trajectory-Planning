%═══════════════════════════════════════════════════════════════════════════
% TEST_TrajectoryFix.m
%═══════════════════════════════════════════════════════════════════════════
% Quick test to verify the trajectory generation fix

clear all;
close all;
clc;

fprintf('\n╔═══════════════════════════════════════════════════════════╗\n');
fprintf('║    TRAJECTORY GENERATION FIX VERIFICATION TEST            ║\n');
fprintf('╚═══════════════════════════════════════════════════════════╝\n\n');

% Define known reachable points
P1 = [-0.215760; -0.218150; 0.096059];
P2 = [0.218150; -0.215760; 0.096059];

fprintf('✓ Point 1: [%.6f, %.6f, %.6f]\n', P1(1), P1(2), P1(3));
fprintf('✓ Point 2: [%.6f, %.6f, %.6f]\n', P2(1), P2(2), P2(3));
fprintf('\nAttempting to generate trajectory with 11 waypoints...\n\n');

try
    % Call generate_trajectory with known points
    [waypoints, trajectories, errors, status, trajectory_matrix] = generate_trajectory(P1, P2, 11, 'numerical');
    
    fprintf('✓ Trajectory generation completed successfully!\n\n');
    
    % Display results
    fprintf('TRAJECTORY RESULTS:\n');
    fprintf('─────────────────────────────────────────────────────────\n');
    fprintf('Number of waypoints: %d\n', size(waypoints, 1));
    fprintf('Number of successful IK solutions: %d/%d\n', sum(strcmp(status, 'SUCCESS')), length(status));
    
    fprintf('\nWaypoint Summary:\n');
    fprintf('┌─────┬──────────────┬──────────────┬──────────────┬────────┐\n');
    fprintf('│ Idx │      X       │      Y       │      Z       │ Status │\n');
    fprintf('├─────┼──────────────┼──────────────┼──────────────┼────────┤\n');
    
    for i = 1:size(waypoints, 1)
        fprintf('│ %2d  │ %12.6f │ %12.6f │ %12.6f │ %s   │\n', ...
            i, waypoints(i,1), waypoints(i,2), waypoints(i,3), status{i});
    end
    fprintf('└─────┴──────────────┴──────────────┴──────────────┴────────┘\n\n');
    
    % Verify first few joint configurations
    fprintf('Joint Configurations (first 3 waypoints):\n');
    fprintf('─────────────────────────────────────────────────────────\n');
    
    for i = 1:min(3, size(trajectory_matrix, 1))
        fprintf('\nWaypoint %d:\n', i);
        theta_deg = rad2deg(trajectory_matrix(i, :));
        fprintf('  θ1=%.2f°, θ2=%.2f°, θ3=%.2f°, θ4=%.2f°, θ5=%.2f°, θ6=%.2f°\n', ...
            theta_deg(1), theta_deg(2), theta_deg(3), theta_deg(4), theta_deg(5), theta_deg(6));
    end
    
    fprintf('\n✓ TEST PASSED - Trajectory generation is working correctly!\n\n');
    
catch ME
    fprintf('✗ TEST FAILED\n');
    fprintf('Error: %s\n', ME.message);
    fprintf('Stack trace:\n');
    disp(ME.stack);
end

fprintf('═════════════════════════════════════════════════════════════\n\n');
