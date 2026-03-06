%% UR5 KINEMATICS - DEBUG AND VERIFY APPROACH
% Tests the solver step-by-step with simple configurations

clear all; close all; clc;

fprintf('\n');
fprintf('╔════════════════════════════════════════════════════════╗\n');
fprintf('║      UR5 KINEMATICS - DEBUG & VERIFICATION            ║\n');
fprintf('║        Simple Configurations for IK Testing           ║\n');
fprintf('╚════════════════════════════════════════════════════════╝\n\n');

%% SECTION 1: Display DH Table
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 1: DH PARAMETER TABLE\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

DH_parameters();

%% SECTION 2: Generate SIMPLE Test Points
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 2: GENERATE SIMPLE TEST POINTS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

[T_point1, T_point2, theta1_config, theta2_config] = generate_test_points_simple();

%% SECTION 3: TEST INVERSE KINEMATICS WITH DEBUG
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 3: VERIFY WITH INVERSE KINEMATICS (DEBUG MODE)\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

fprintf('\n═══════════════════════════════════════════════════════════\n');
fprintf('TEST POINT 1 - Inverse Kinematics (Verbose)\n');
fprintf('═══════════════════════════════════════════════════════════\n');

[theta_ikm1, num_sol1] = inverse_kinematics_debug(T_point1, true);

fprintf('\n═══════════════════════════════════════════════════════════\n');
fprintf('TEST POINT 2 - Inverse Kinematics (Verbose)\n');
fprintf('═══════════════════════════════════════════════════════════\n');

[theta_ikm2, num_sol2] = inverse_kinematics_debug(T_point2, true);

%% SECTION 4: Summary of Results
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 4: SUMMARY OF RESULTS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

fprintf('\nTest Points Summary:\n');
fprintf('─────────────────────────────────────────────────────────\n\n');

fprintf('Test Point 1:\n');
fprintf('  Original θ: [%.2f°, %.2f°, %.2f°, %.2f°, %.2f°, %.2f°]\n', ...
    rad2deg(theta1_config));
fprintf('  Position: [%.6f, %.6f, %.6f] m\n', T_point1(1,4), T_point1(2,4), T_point1(3,4));
fprintf('  Distance: %.6f m\n', norm(T_point1(1:3,4)));

if num_sol1 > 0
    fprintf('  IKM Status: ✓ SUCCESS - Found %d solution(s)\n\n', num_sol1);
else
    fprintf('  IKM Status: ❌ FAILED - No solution found\n\n');
end

fprintf('Test Point 2:\n');
fprintf('  Original θ: [%.2f°, %.2f°, %.2f°, %.2f°, %.2f°, %.2f°]\n', ...
    rad2deg(theta2_config));
fprintf('  Position: [%.6f, %.6f, %.6f] m\n', T_point2(1,4), T_point2(2,4), T_point2(3,4));
fprintf('  Distance: %.6f m\n', norm(T_point2(1:3,4)));

if num_sol2 > 0
    fprintf('  IKM Status: ✓ SUCCESS - Found %d solution(s)\n\n', num_sol2);
else
    fprintf('  IKM Status: ❌ FAILED - No solution found\n\n');
end

%% SECTION 5: Recommendations
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 5: ANALYSIS & RECOMMENDATIONS\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

total_success = num_sol1 + num_sol2;

if total_success >= 2
    fprintf('\n✓✓✓ EXCELLENT! Both test points verified successfully!\n');
    fprintf('Ready for trajectory planning.\n\n');
    
    fprintf('Proceed with: LINEAR TRAJECTORY PLANNING\n');
    fprintf('─────────────────────────────────────────────\n');
    fprintf('Create path from Point 1 → Point 2\n');
    fprintf('Interpolate n waypoints along the line\n');
    fprintf('Solve IKM for each waypoint\n');
    fprintf('Execute trajectory\n\n');
    
elseif total_success == 1
    fprintf('\n⚠ PARTIAL SUCCESS: Only one point verified\n');
    fprintf('This is still usable but limited for trajectory planning.\n\n');
    
else
    fprintf('\n❌ COMPLETE FAILURE: No test points verified\n\n');
    
    fprintf('DIAGNOSTIC INFORMATION:\n');
    fprintf('─────────────────────────────────────────────\n');
    fprintf('Possible Issues:\n');
    fprintf('1. Forward kinematics may have numerical issues\n');
    fprintf('2. Arm plane projection may be incorrect\n');
    fprintf('3. Singularities at specific configurations\n');
    fprintf('4. Configuration combinations that cause issues\n\n');
    
    fprintf('NEXT STEPS:\n');
    fprintf('─────────────────────────────────────────────\n');
    fprintf('Review the debug output above to identify:\n');
    fprintf('  • Which theta1 values work best\n');
    fprintf('  • Which elbow configurations (UP/DOWN) succeed\n');
    fprintf('  • What arm plane distances are problematic\n');
    fprintf('  • Position errors at each stage\n\n');
    
    fprintf('Then manually select configurations that work.\n');
end

fprintf('╔════════════════════════════════════════════════════════╗\n');
fprintf('║              DEBUG SESSION COMPLETE                    ║\n');
fprintf('╚════════════════════════════════════════════════════════╝\n\n');
