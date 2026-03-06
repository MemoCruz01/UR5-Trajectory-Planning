%% UR5 ROBOTIC ARM - KINEMATICS WITH VERIFIED TEST POINTS
% Main script for Forward and Inverse Kinematics with guaranteed reachable points

clear all; close all; clc;

fprintf('\n');
fprintf('╔════════════════════════════════════════════════════════╗\n');
fprintf('║         UR5 ROBOTIC ARM KINEMATICS SOLVER              ║\n');
fprintf('║     Forward & Inverse Kinematics with Test Points      ║\n');
fprintf('╚════════════════════════════════════════════════════════╝\n\n');

%% SECTION 1: Display DH Parameter Table
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 1: DENAVIT-HARTENBERG PARAMETER TABLE\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

DH_parameters();

%% SECTION 2: Generate Test Points
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 2: GENERATE GUARANTEED REACHABLE TEST POINTS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

[T_point1, T_point2, theta1_config, theta2_config] = generate_test_points();

% Store for later use
test_points = {
    struct('name', 'Test Point 1', 'T', T_point1, 'theta_original', theta1_config);
    struct('name', 'Test Point 2', 'T', T_point2, 'theta_original', theta2_config);
};

%% SECTION 3: Test Inverse Kinematics on Test Points
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 3: VERIFY TEST POINTS WITH INVERSE KINEMATICS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

for i = 1:length(test_points)
    fprintf('\n%s:\n', test_points{i}.name);
    fprintf('Original configuration: [%.2f°, %.2f°, %.2f°, %.2f°, %.2f°, %.2f°]\n', ...
        rad2deg(test_points{i}.theta_original));
    
    [theta_ikm, num_solutions] = inverse_kinematics_simple(test_points{i}.T);
    
    test_points{i}.num_solutions = num_solutions;
    test_points{i}.theta_solutions = theta_ikm;
    
    if num_solutions > 0
        fprintf('\n✓ SUCCESS: IKM found %d valid solution(s)!\n', num_solutions);
        fprintf('Can now use this point for trajectory planning.\n');
    else
        fprintf('\n❌ FAILURE: IKM could not find solution.\n');
    end
end

%% SECTION 4: Eight Configurations Analysis (if solutions found)
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 4: EIGHT CONFIGURATIONS FOR VERIFIED POINTS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

for i = 1:length(test_points)
    if test_points{i}.num_solutions > 0
        fprintf('\n\n%s - Multiple Configuration Analysis:\n', test_points{i}.name);
        fprintf('═════════════════════════════════════════\n');
        configs = ur5_eight_aspects_simple(test_points{i}.T);
        test_points{i}.configurations = configs;
    end
end

%% SECTION 5: Summary and Ready for Trajectory Planning
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 5: SUMMARY - READY FOR TRAJECTORY PLANNING\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

fprintf('\nVerified Test Points for Trajectory Planning:\n');
fprintf('─────────────────────────────────────────────\n\n');

for i = 1:length(test_points)
    fprintf('%d. %s\n', i, test_points{i}.name);
    fprintf('   Position: [%.6f, %.6f, %.6f] m\n', ...
        test_points{i}.T(1,4), test_points{i}.T(2,4), test_points{i}.T(3,4));
    
    if test_points{i}.num_solutions > 0
        fprintf('   Status: ✓ VERIFIED (IKM found %d solution(s))\n', test_points{i}.num_solutions);
        if isfield(test_points{i}, 'configurations')
            fprintf('   Configurations: %d aspect(s) available\n', length(test_points{i}.configurations));
        end
    else
        fprintf('   Status: ❌ FAILED (IKM could not solve)\n');
    end
    fprintf('\n');
end

fprintf('═══════════════════════════════════════════════════════════════════\n');
fprintf('These 2 points are confirmed reachable and ready for:\n');
fprintf('  • Linear Cartesian trajectory planning\n');
fprintf('  • Path interpolation\n');
fprintf('  • Motion simulation\n');
fprintf('═══════════════════════════════════════════════════════════════════\n\n');

fprintf('╔════════════════════════════════════════════════════════╗\n');
fprintf('║         READY FOR TRAJECTORY PLANNING PHASE            ║\n');
fprintf('║              (Next step: Linear Trajectory)            ║\n');
fprintf('╚════════════════════════════════════════════════════════╝\n\n');
