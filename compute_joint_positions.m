%═══════════════════════════════════════════════════════════════════════════
% compute_joint_positions.m
%═══════════════════════════════════════════════════════════════════════════
% Compute all joint positions along the kinematic chain from DH parameters
% 
% INPUT:
%   theta - Joint angles [6x1] (radians)
%
% OUTPUT:
%   joint_positions - [7x3] matrix of joint positions (base + 6 joints)
%                     Row 1: Base position [0, 0, d1]
%                     Rows 2-7: Joint 1-6 positions

function joint_positions = compute_joint_positions(theta)
    
    % Get DH parameters
    DH = [
        0,        0.089159,  pi/2,    0;
        -0.13585, 0,         0,       0;
        -0.1197,  0,         0,       0;
        0,        0.13585,   pi/2,    0;
        0,        0.08916,   -pi/2,   0;
        0,        0.0823,    0,       0
    ];
    
    % Initialize the transformation matrix
    T = eye(4);
    
    % Store base position (d1 is first z-offset)
    joint_positions = zeros(7, 3);
    joint_positions(1, :) = [0, 0, DH(1, 2)];  % Base at height d1
    
    % Compute each joint position by accumulating transformations
    for i = 1:6
        a = DH(i, 1);           % Link length
        d = DH(i, 2);           % Link offset
        alpha = DH(i, 3);       % Link twist
        theta_i = theta(i);     % Joint angle
        
        % DH transformation matrix
        T_i = [
            cos(theta_i),  -sin(theta_i)*cos(alpha),  sin(theta_i)*sin(alpha),  a*cos(theta_i);
            sin(theta_i),   cos(theta_i)*cos(alpha), -cos(theta_i)*sin(alpha),  a*sin(theta_i);
            0,              sin(alpha),                cos(alpha),                d;
            0,              0,                         0,                         1
        ];
        
        % Accumulate transformation
        T = T * T_i;
        
        % Store joint position (x, y, z from transformation matrix)
        joint_positions(i+1, :) = T(1:3, 4)';
    end
end
