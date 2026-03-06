%% UR5 DH Parameters Definition
% Denavit-Hartenberg Parameters for UR5 Robot
% Based on modified DH convention
%
% VARIABLE DEFINITIONS:
% =====================
% a_i-1   : Link length - Distance from joint axis i-1 to joint axis i measured along X_i-1
%           UNITS: Meters (m)
%           Physical meaning: The length of rigid link i-1
%
% d_i     : Link offset - Perpendicular distance between X_i-1 and X_i axes measured along Z_i-1
%           UNITS: Meters (m)
%           Physical meaning: The vertical or longitudinal displacement of the joint
%
% α_i-1   : Link twist - Angle between Z_i-1 and Z_i axes measured around X_i-1 axis
%           UNITS: Radians (rad) where π rad = 180°
%           Physical meaning: The rotation of the coordinate frame at joint i relative to frame i-1
%           Example: π/2 rad = 90° rotation, -π/2 rad = -90° rotation
%
% θ_i     : Joint angle - Angle between X_i-1 and X_i axes measured around Z_i-1 axis
%           UNITS: Radians (rad) where π rad = 180°
%           Physical meaning: The rotational position of joint i (actuator variable)
%           NOTE: In this table, θ_i = 0 represents the reference/home configuration

function [DH_table] = DH_parameters()
    % DH Table structure: [a_{i-1}, d_i, α_{i-1}, θ_i]
    % Each row represents one joint/link pair
    
    % UR5 Parameters (Standard configuration)
    % All link lengths and offsets are in METERS
    % All angles are in RADIANS
    DH_table = [
        0,        0.089159,  pi/2,    0;      % Joint 1: Shoulder vertical offset d1 = 89.159 mm
        -0.13585, 0,         0,       0;      % Joint 2: Main arm link length a2 = 135.85 mm
        -0.1197,  0,         0,       0;      % Joint 3: Forearm link length a3 = 119.7 mm
        0,        0.13585,   pi/2,    0;      % Joint 4: Wrist base offset d4 = 135.85 mm
        0,        0.08916,   -pi/2,   0;      % Joint 5: Wrist pitch offset d5 = 89.16 mm
        0,        0.0823,    0,       0       % Joint 6: Tool flange offset d6 = 82.3 mm
    ];
    
    % Display DH Table with detailed formatting
    disp(' ');
    disp('╔════════════════════════════════════════════════════════════════════╗');
    disp('║              UR5 DENAVIT-HARTENBERG PARAMETER TABLE                ║');
    disp('║                    (Modified DH Convention)                         ║');
    disp('╚════════════════════════════════════════════════════════════════════╝');
    disp(' ');
    disp('PARAMETER MEANINGS:');
    disp('  a_{i-1} : Link length (Meters)');
    disp('  d_i     : Link offset (Meters)');
    disp('  α_{i-1} : Link twist angle (Radians)');
    disp('  θ_i     : Joint angle (Radians) - Variable for each joint');
    disp(' ');
    disp('───────────────────────────────────────────────────────────────────');
    disp('Joint │ a_{i-1}(m) │  d_i(m)   │ α_{i-1}(rad) │ θ_i(rad) │ α_{i-1}(°)');
    disp('───────┼────────────┼───────────┼──────────────┼──────────┼────────────');
    
    for i = 1:6
        alpha_deg = rad2deg(DH_table(i,3));
        fprintf('   %d   │ %10.6f │ %9.6f │  %10.6f  │  %6.3f  │  %7.2f\n', ...
            i, DH_table(i,1), DH_table(i,2), DH_table(i,3), DH_table(i,4), alpha_deg);
    end
    
    disp('───────────────────────────────────────────────────────────────────');
    disp(' ');
    disp('ROBOT DIMENSIONS SUMMARY (in millimeters):');
    disp('  d1 (Shoulder height):     89.16 mm');
    disp('  a2 (Upper arm length):   135.85 mm');
    disp('  a3 (Forearm length):     119.70 mm');
    disp('  d4 (Wrist base):         135.85 mm');
    disp('  d5 (Wrist pitch):         89.16 mm');
    disp('  d6 (Tool flange):         82.30 mm');
    disp('  ────────────────────────────────');
    disp('  Total reach (approx):     850.0 mm (0.85 m)');
    disp(' ');
    disp('KINEMATIC CHAIN DESCRIPTION:');
    disp('  Joint 1: Shoulder rotation  (vertical axis, continuous)');
    disp('  Joint 2: Shoulder lift      (horizontal plane)');
    disp('  Joint 3: Elbow rotation     (arm extension/retraction)');
    disp('  Joint 4: Wrist rotation     (perpendicular to arm axis)');
    disp('  Joint 5: Wrist pitch        (tilt motion)');
    disp('  Joint 6: Tool rotation      (end-effector orientation)');
    disp(' ');
    disp('╚════════════════════════════════════════════════════════════════════╝');
    
end
