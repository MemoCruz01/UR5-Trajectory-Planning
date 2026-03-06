%% Forward Kinematics Function for UR5
% Computes the end-effector position and orientation given joint angles
% using the modified Denavit-Hartenberg convention

function [T06, T_all] = forward_kinematics(theta)
    % Input: theta - 1x6 vector of joint angles (in radians)
    % Output: T06 - 4x4 Homogeneous transformation matrix (base to EE)
    %         T_all - cell array of all intermediate transformations
    
    % Validate input
    if length(theta) ~= 6
        error('Input must be a 6-element vector of joint angles');
    end
    
    % Get DH parameters
    DH = DH_parameters_clean();
    
    % Initialize transformation matrix
    T06 = eye(4);
    T_all = cell(6, 1);
    
    % Calculate transformation matrices for each joint
    for i = 1:6
        % Extract DH parameters for joint i
        a = DH(i, 1);
        d = DH(i, 2);
        alpha = DH(i, 3);
        theta_i = theta(i);
        
        % Build individual transformation matrix using DH formula
        % T_i = Rz(theta) * Tz(d) * Tx(a) * Rx(alpha)
        T_i = [
            cos(theta_i),  -sin(theta_i)*cos(alpha),  sin(theta_i)*sin(alpha),  a*cos(theta_i);
            sin(theta_i),   cos(theta_i)*cos(alpha), -cos(theta_i)*sin(alpha),  a*sin(theta_i);
            0,              sin(alpha),                cos(alpha),                d;
            0,              0,                         0,                         1
        ];
        
        % Store individual transformation
        T_all{i} = T_i;
        
        % Accumulate to get T06
        T06 = T06 * T_i;
    end
    
    % Extract position and orientation info
    position = T06(1:3, 4);
    rotation = T06(1:3, 1:3);
    
    % Display results
    fprintf('\n========== FORWARD KINEMATICS RESULT ==========\n');
    fprintf('Joint Angles (degrees): ');
    fprintf('%7.2f ', rad2deg(theta));
    fprintf('\n\n');
    
    fprintf('End-Effector Position (m):\n');
    fprintf('  X = %10.6f\n', position(1));
    fprintf('  Y = %10.6f\n', position(2));
    fprintf('  Z = %10.6f\n\n', position(3));
    
    fprintf('Rotation Matrix:\n');
    disp(rotation);
    
    fprintf('\nHomogeneous Transformation Matrix T06:\n');
    disp(T06);
    fprintf('==============================================\n\n');
end

function [DH] = DH_parameters_clean()
    % Returns only DH parameters without display
    DH = [
        0,        0.089159,  pi/2,    0;
        -0.13585, 0,         0,       0;
        -0.1197,  0,         0,       0;
        0,        0.13585,   pi/2,    0;
        0,        0.08916,   -pi/2,   0;
        0,        0.0823,    0,       0
    ];
end
