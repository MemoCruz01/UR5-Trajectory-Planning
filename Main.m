%% UR5 ROBOTIC ARM - KINEMATICS SOLVER
% Main script for Forward and Inverse Kinematics
% Denavit-Hartenberg modified convention

clear all; close all; clc;

fprintf('\n');
fprintf('╔════════════════════════════════════════════════════════╗\n');
fprintf('║         UR5 ROBOTIC ARM KINEMATICS SOLVER              ║\n');
fprintf('║     Forward & Inverse Kinematics Implementation        ║\n');
fprintf('╚════════════════════════════════════════════════════════╝\n\n');

%% SECTION 1: Display DH Parameter Table
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 1: DENAVIT-HARTENBERG PARAMETER TABLE\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

DH_parameters();

%% SECTION 2: Forward Kinematics Example
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 2: FORWARD KINEMATICS EXAMPLE\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

% Example 1: Home configuration (all joints at 0)
theta_home = [0, -pi/2, pi/2, 0, 0, 0];
fprintf('\nExample 1: HOME CONFIGURATION (all joints = 0°)\n');
[T_home, T_all_home] = forward_kinematics(theta_home);

% Example 2: Arbitrary configuration
theta_arbitrary = [pi/4, -pi/3, pi/4, 0, 0, 0];
fprintf('\nExample 2: ARBITRARY CONFIGURATION\n');
[T_arbitrary, T_all_arbitrary] = forward_kinematics(theta_arbitrary);

% Example 3: Target configuration for IKM verification
theta_target = [pi/6, -pi/2.5, pi/3, pi/4, pi/3, 0];
fprintf('\nExample 3: CONFIGURATION FOR IKM VERIFICATION\n');
[T_target, T_all_target] = forward_kinematics(theta_target);

%% SECTION 3: Inverse Kinematics Example
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 3: INVERSE KINEMATICS EXAMPLES\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

% Use the target pose from FKM as input to IKM
fprintf('\nAttempt 1: Solving IKM for pose generated from FKM\n');
fprintf('(Using T_target from Example 3 above)\n');
[theta_ikm, num_solutions] = inverse_kinematics(T_target);

if num_solutions > 0
    fprintf('\nVerification - Computing FK for each IKM solution:\n');
    for i = 1:num_solutions
        fprintf('\n--- Solution %d ---\n', i);
        T_verify = forward_kinematics_silent(theta_ikm(i, :));
        fprintf('Verification Position: [%.6f, %.6f, %.6f]\n', ...
            T_verify(1,4), T_verify(2,4), T_verify(3,4));
        fprintf('Target Position:       [%.6f, %.6f, %.6f]\n', ...
            T_target(1,4), T_target(2,4), T_target(3,4));
    end
end

%% SECTION 4: Analysis of 8 Configurations
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SECTION 4: UR5 MULTIPLE CONFIGURATIONS (ASPECTS)\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');

fprintf('\nThe UR5 robot has up to 8 possible configurations to reach the same target\n');
fprintf('due to the kinematic structure allowing multiple solution aspects.\n\n');

fprintf('Configuration properties:\n');
fprintf('  • Shoulder rotation: LEFT or RIGHT (2 options for theta1)\n');
fprintf('  • Elbow position:    UP or DOWN (2 options from theta2-theta3)\n');
fprintf('  • Wrist orientation: FLIP or NORMAL (2 options per elbow)\n');
fprintf('  Maximum: 2 × 2 × 2 = 8 possible configurations\n\n');

% Compute all 8 aspects
fprintf('Computing all 8 possible configurations...\n');
configs = ur5_eight_aspects(T_target);

%% Summary
fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('SUMMARY\n');
fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
fprintf('\nAvailable Functions:\n');
fprintf('  1. DH_parameters()          - Display DH parameter table\n');
fprintf('  2. forward_kinematics()     - Compute end-effector pose from joint angles\n');
fprintf('  3. inverse_kinematics()     - Compute all joint angle solutions from EE pose\n\n');

fprintf('Usage Examples:\n');
fprintf('  theta = [0, -pi/2, pi/2, 0, 0, 0];\n');
fprintf('  [T06, T_all] = forward_kinematics(theta);\n');
fprintf('  [theta_all, n] = inverse_kinematics(T06);\n\n');

fprintf('╔════════════════════════════════════════════════════════╗\n');
fprintf('║              SCRIPT EXECUTION COMPLETE                 ║\n');
fprintf('╚════════════════════════════════════════════════════════╝\n\n');

%% Silent FK function for internal use
function [T06] = forward_kinematics_silent(theta)
    DH = DH_parameters_clean();
    T06 = eye(4);
    
    for i = 1:6
        a = DH(i, 1);
        d = DH(i, 2);
        alpha = DH(i, 3);
        theta_i = theta(i);
        
        T_i = [
            cos(theta_i),  -sin(theta_i)*cos(alpha),  sin(theta_i)*sin(alpha),  a*cos(theta_i);
            sin(theta_i),   cos(theta_i)*cos(alpha), -cos(theta_i)*sin(alpha),  a*sin(theta_i);
            0,              sin(alpha),                cos(alpha),                d;
            0,              0,                         0,                         1
        ];
        
        T06 = T06 * T_i;
    end
end

function [DH] = DH_parameters_clean()
    DH = [
        0,        0.089159,  pi/2,    0;
        -0.13585, 0,         0,       0;
        -0.1197,  0,         0,       0;
        0,        0.13585,   pi/2,    0;
        0,        0.08916,   -pi/2,   0;
        0,        0.0823,    0,       0
    ];
end
