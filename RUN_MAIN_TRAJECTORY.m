%═══════════════════════════════════════════════════════════════════════════
% RUN_MAIN_TRAJECTORY.m - Execute Main_Trajectory with output capture
%═══════════════════════════════════════════════════════════════════════════

clear all; close all; clc;

fprintf('\n╔═══════════════════════════════════════════════════════╗\n');
fprintf('║    EXECUTING MAIN TRAJECTORY PLANNING SCRIPT           ║\n');
fprintf('║    (Capturing first 100 lines of output)              ║\n');
fprintf('╚═══════════════════════════════════════════════════════╝\n\n');

% Open file for output capture
fid = fopen('MAIN_TRAJECTORY_RUN.txt', 'w');
fprintf(fid, 'Main_Trajectory Execution Log\n');
fprintf(fid, '═══════════════════════════════════════════════════════\n\n');

try
    % Redirect output to file
    diary('MAIN_TRAJECTORY_RUN.txt');
    diary on;
    
    % Run Main_Trajectory
    Main_Trajectory;
    
    diary off;
    
    fprintf('\n✓ Main_Trajectory executed successfully!\n');
    
catch ME
    diary off;
    fprintf('\n✗ Error in Main_Trajectory\n');
    fprintf('Error: %s\n', ME.message);
end

fprintf('─────────────────────────────────────────────────────────\n');
fprintf('Output saved to: MAIN_TRAJECTORY_RUN.txt\n');
fprintf('═══════════════════════════════════════════════════════════\n\n');
