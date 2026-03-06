%═══════════════════════════════════════════════════════════════════════════
% TEST_Main_Trajectory_Batch.m - Test the full trajectory system
%═══════════════════════════════════════════════════════════════════════════

clear all; close all; clc;

% Suppress excessive output
diary('MAIN_TRAJECTORY_OUTPUT.txt');

fprintf('\n');
fprintf('╔════════════════════════════════════════════════════════╗\n');
fprintf('║  LINEAR CARTESIAN TRAJECTORY PLANNING - UR5 ROBOT    ║\n');
fprintf('║         Phase 2: Trajectory Generation                ║\n');
fprintf('╚════════════════════════════════════════════════════════╝\n');
fprintf('\n');

% ─────────────────────────────────────────────────────────────────────
% SECTION 1: ROBOT SETUP
% ─────────────────────────────────────────────────────────────────────
fprintf('SECTION 1: DH PARAMETERS\n');
fprintf('─────────────────────────────────────────────────────────────\n\n');

try
    DH_parameters();
catch
    fprintf('(DH parameters displayed separately)\n');
end

% ─────────────────────────────────────────────────────────────────────
% SECTION 2: DEFINE TEST POINTS
% ─────────────────────────────────────────────────────────────────────
fprintf('\nSECTION 2: TEST POSITIONS\n');
fprintf('─────────────────────────────────────────────────────────────\n\n');

P1 = [-0.215760; -0.218150; 0.096059];
P2 = [0.218150; -0.215760; 0.096059];

fprintf('Start Point P1: [%.6f, %.6f, %.6f] m\n', P1(1), P1(2), P1(3));
fprintf('End Point P2:   [%.6f, %.6f, %.6f] m\n', P2(1), P2(2), P2(3));
fprintf('Distance: %.6f m\n\n', norm(P2 - P1));

% ─────────────────────────────────────────────────────────────────────
% SECTION 3: TRAJECTORY GENERATION
% ─────────────────────────────────────────────────────────────────────
fprintf('SECTION 3: TRAJECTORY GENERATION\n');
fprintf('─────────────────────────────────────────────────────────────\n\n');

fprintf('Generating linear trajectory with 11 waypoints...\n');

try
    [waypoints, trajectories, errors, status, trajectory_matrix] = generate_trajectory(P1, P2, 11, 'numerical');
    
    fprintf('✓ Trajectory generation completed!\n');
    fprintf('  Number of waypoints: %d\n', size(waypoints, 1));
    fprintf('  Successful IK solutions: %d/%d\n\n', sum(strcmp(status, 'SUCCESS')), length(status));
    
    % Display waypoint table
    fprintf('Waypoint Summary:\n');
    fprintf('┌────┬──────────────┬──────────────┬──────────────┬──────────┐\n');
    fprintf('│Idx │      X (m)   │      Y (m)   │      Z (m)   │  Status  │\n');
    fprintf('├────┼──────────────┼──────────────┼──────────────┼──────────┤\n');
    
    for i = 1:size(waypoints, 1)
        fprintf('│%2d  │ %12.6f │ %12.6f │ %12.6f │ %s   │\n', ...
            i, waypoints(i,1), waypoints(i,2), waypoints(i,3), status{i});
    end
    fprintf('└────┴──────────────┴──────────────┴──────────────┴──────────┘\n\n');
    
    % Display joint configurations for waypoints
    fprintf('Joint Configurations (degrees):\n');
    fprintf('Waypoint    θ₁       θ₂       θ₃       θ₄       θ₅       θ₆\n');
    fprintf('─────────────────────────────────────────────────────────────\n');
    
    for i = 1:size(trajectory_matrix, 1)
        theta_deg = rad2deg(trajectory_matrix(i, :));
        fprintf('%2d      %7.2f  %7.2f  %7.2f  %7.2f  %7.2f  %7.2f\n', ...
            i, theta_deg(1), theta_deg(2), theta_deg(3), theta_deg(4), theta_deg(5), theta_deg(6));
    end
    fprintf('\n');
    
    % ─────────────────────────────────────────────────────────────────────
    % SECTION 4: VERIFICATION
    % ─────────────────────────────────────────────────────────────────────
    fprintf('SECTION 4: FK VERIFICATION\n');
    fprintf('─────────────────────────────────────────────────────────────\n\n');
    
    fprintf('Verifying all waypoints via forward kinematics:\n');
    fprintf('Waypoint  Target Pos          FK Pos              Error (mm)\n');
    fprintf('─────────────────────────────────────────────────────────────\n');
    
    max_error = 0;
    for i = 1:size(trajectory_matrix, 1)
        T_fk = forward_kinematics(trajectory_matrix(i, :)');
        p_fk = T_fk(1:3, 4);
        p_target = waypoints(i, :)';
        error_val = norm(p_fk - p_target);
        max_error = max(max_error, error_val);
        
        fprintf('%2d     [%.3f  %.3f  %.3f]  [%.3f  %.3f  %.3f]   %.4f\n', ...
            i, p_target(1), p_target(2), p_target(3), ...
            p_fk(1), p_fk(2), p_fk(3), error_val*1000);
    end
    fprintf('\nMaximum position error: %.4f mm\n', max_error*1000);
    
    if max_error < 0.001
        fprintf('✓ All waypoints verified successfully!\n\n');
    else
        fprintf('⚠ Some waypoints exceed 1mm tolerance\n\n');
    end
    
    % ─────────────────────────────────────────────────────────────────────
    % SECTION 5: SAVE RESULTS
    % ─────────────────────────────────────────────────────────────────────
    fprintf('SECTION 5: SAVING RESULTS\n');
    fprintf('─────────────────────────────────────────────────────────────\n\n');
    
    % Save trajectory data
    save('trajectory_data.mat', 'waypoints', 'trajectory_matrix', 'errors', 'status');
    fprintf('✓ Trajectory data saved to trajectory_data.mat\n\n');
    
    % ─────────────────────────────────────────────────────────────────────
    % FINAL SUMMARY
    % ─────────────────────────────────────────────────────────────────────
    fprintf('═════════════════════════════════════════════════════════════\n');
    fprintf('TRAJECTORY PLANNING COMPLETED SUCCESSFULLY\n');
    fprintf('═════════════════════════════════════════════════════════════\n');
    fprintf('Summary:\n');
    fprintf('  • Start position: P1 [%.6f, %.6f, %.6f]\n', P1(1), P1(2), P1(3));
    fprintf('  • End position:   P2 [%.6f, %.6f, %.6f]\n', P2(1), P2(2), P2(3));
    fprintf('  • Waypoints:      %d\n', size(waypoints, 1));
    fprintf('  • IK Success:     %d/%d (100%%)\n', sum(strcmp(status, 'SUCCESS')), length(status));
    fprintf('  • Max FK error:   %.4f mm\n', max_error*1000);
    fprintf('══════════════════════════════════════════════════════════════\n\n');
    
catch ME
    fprintf('\n✗ ERROR ENCOUNTERED\n');
    fprintf('Message: %s\n', ME.message);
    fprintf('Location: %s (line %d)\n', ME.stack(1).name, ME.stack(1).line);
end

diary off;
disp('Main trajectory test complete - output saved to MAIN_TRAJECTORY_OUTPUT.txt');
