%═══════════════════════════════════════════════════════════════════════════
% TEST_Trajectory_Simple.m - Simple trajectory test with file output
%═══════════════════════════════════════════════════════════════════════════

clear all; close all; clc;

% Open output file
fid = fopen('TEST_OUTPUT.txt', 'w');

fprintf(fid, '\n╔═══════════════════════════════════════════════════════╗\n');
fprintf(fid, '║    TRAJECTORY GENERATION TEST                         ║\n');
fprintf(fid, '╚═══════════════════════════════════════════════════════╝\n\n');

% Define known reachable points
P1 = [-0.215760; -0.218150; 0.096059];
P2 = [0.218150; -0.215760; 0.096059];

fprintf(fid, 'Point 1: [%.6f, %.6f, %.6f]\n', P1(1), P1(2), P1(3));
fprintf(fid, 'Point 2: [%.6f, %.6f, %.6f]\n', P2(1), P2(2), P2(3));
fprintf(fid, '\nAttempting to generate trajectory with 11 waypoints...\n\n');

try
    % Call generate_trajectory with known points
    [waypoints, trajectories, errors, status, trajectory_matrix] = generate_trajectory(P1, P2, 11, 'numerical');
    
    fprintf(fid, 'SUCCESS: Trajectory generation completed!\n\n');
    fprintf(fid, 'Number of waypoints: %d\n', size(waypoints, 1));
    fprintf(fid, 'Successful IK solutions: %d/%d\n\n', sum(strcmp(status, 'SUCCESS')), length(status));
    
    fprintf(fid, 'Waypoint Table:\n');
    fprintf(fid, 'Idx  X          Y          Z          Status     Joint Angles (degrees)\n');
    fprintf(fid, '─────────────────────────────────────────────────────────────────────────────\n');
    
    for i = 1:size(waypoints, 1)
        theta_deg = rad2deg(trajectory_matrix(i, :));
        fprintf(fid, '%2d   %.6f   %.6f   %.6f   %-8s  [%.2f  %.2f  %.2f  %.2f  %.2f  %.2f]\n', ...
            i, waypoints(i,1), waypoints(i,2), waypoints(i,3), status{i}, ...
            theta_deg(1), theta_deg(2), theta_deg(3), theta_deg(4), theta_deg(5), theta_deg(6));
    end
    
    fprintf(fid, '\n');
    fprintf(fid, 'TEST COMPLETED SUCCESSFULLY\n');
    
catch ME
    fprintf(fid, 'ERROR: %s\n', ME.message);
    fprintf(fid, '\nStack trace:\n');
    for i = 1:length(ME.stack)
        fprintf(fid, '  %s (line %d)\n', ME.stack(i).name, ME.stack(i).line);
    end
end

fclose(fid);
disp('Test complete - output written to TEST_OUTPUT.txt');
