%% Inverse Kinematics Function for UR5
% Computes joint angles given end-effector position and orientation
% Simplified approach focusing on numerical accuracy

function [theta_solutions, num_solutions] = inverse_kinematics(T_target)
    % Input: T_target - 4x4 Homogeneous transformation matrix (target pose)
    % Output: theta_solutions - Nx6 matrix of all valid joint angle solutions
    %         num_solutions - number of valid solutions found
    
    if ~isequal(size(T_target), [4, 4])
        error('Input must be a 4x4 homogeneous transformation matrix');
    end
    
    DH = DH_parameters_clean();
    p_target = T_target(1:3, 4);
    R_target = T_target(1:3, 1:3);
    
    % Link parameters
    a2 = DH(2, 1);   % -0.13585
    a3 = DH(3, 1);   % -0.1197
    d1 = DH(1, 2);   % 0.089159
    L1 = abs(a2);    % 0.13585
    L2 = abs(a3);    % 0.1197
    
    theta_solutions = [];
    
    % ========== STEP 1: Solve for theta1 ==========
    % Two base rotation solutions
    theta1_candidates = [
        atan2(p_target(2), p_target(1));
        atan2(p_target(2), p_target(1)) + pi
    ];
    
    solution_count = 0;
    
    % ========== Main loop: Try each theta1 ==========
    for t1_idx = 1:2
        theta1 = theta1_candidates(t1_idx);
        c1 = cos(theta1);
        s1 = sin(theta1);
        
        % ========== STEP 2: Solve for theta2, theta3 ==========
        % Transform target to arm plane
        p_shoulder = [0; 0; d1];
        p_arm = p_target - p_shoulder;
        
        % Local coordinates in arm plane
        x_local = c1 * p_arm(1) + s1 * p_arm(2);
        z_local = p_arm(3);  % z coordinate
        
        % Distance in arm plane
        D = sqrt(x_local^2 + z_local^2);
        
        % Check reachability
        if D > (L1 + L2) + 1e-5 || D < abs(L1 - L2) - 1e-5
            continue;
        end
        
        % Law of cosines for theta3
        cos_theta3 = (D^2 - L1^2 - L2^2) / (2 * L1 * L2);
        cos_theta3 = max(-1, min(1, cos_theta3));
        
        % Two elbow configurations
        for sign3 = 1:-2:-1
            theta3 = sign3 * acos(cos_theta3);
            
            % Compute theta2
            angle_to_target = atan2(z_local, x_local);
            angle_from_l1 = atan2(L2 * sin(theta3), L1 + L2 * cos(theta3));
            theta2 = angle_to_target - angle_from_l1;
            
            % ========== STEP 3: Solve for theta4, theta5, theta6 ==========
            % Compute R03 analytically
            c2 = cos(theta2);
            s2 = sin(theta2);
            c3 = cos(theta3);
            s3 = sin(theta3);
            c23 = cos(theta2 + theta3);
            s23 = sin(theta2 + theta3);
            
            R03 = [
                c1*c23,  -c1*s23,  s1;
                s1*c23,  -s1*s23, -c1;
                s23,      c23,     0
            ];
            
            % R36 from wrist
            R36 = R03' * R_target;
            
            % ZYZ Euler angle extraction
            sin_theta5 = sqrt(R36(1,3)^2 + R36(2,3)^2);
            theta5 = atan2(sin_theta5, R36(3,3));
            
            if sin_theta5 < 1e-6
                theta4 = 0;
                theta6 = atan2(R36(2,1), R36(1,1));
            else
                theta4 = atan2(R36(1,3), -R36(2,3));
                theta6 = atan2(R36(3,1), R36(3,2));
            end
            
            % ========== Verification ==========
            theta_sol = [theta1, theta2, theta3, theta4, theta5, theta6];
            T_fk = forward_kinematics_silent(theta_sol);
            
            pos_err = norm(T_fk(1:3, 4) - p_target);
            rot_err = norm(T_fk(1:3, 1:3) - R_target, 'fro');
            
            % Accept if errors are small
            if pos_err < 1e-5 && rot_err < 0.1
                solution_count = solution_count + 1;
                theta_solutions = [theta_solutions; theta_sol];
            end
        end
    end
    
    num_solutions = solution_count;
    
    % ========== Display Results ==========
    fprintf('\n╔════════════════════════════════════════════════════════════════╗\n');
    fprintf('║              INVERSE KINEMATICS RESULT                         ║\n');
    fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
    fprintf('Target Position (m): [%.6f, %.6f, %.6f]\n', p_target(1), p_target(2), p_target(3));
    fprintf('Distance from origin: %.6f m\n\n', norm(p_target));
    
    if num_solutions == 0
        fprintf('WARNING: No valid solution found!\n');
        fprintf('This may indicate numerical issues or an unreachable target.\n');
    else
        fprintf('✓ Found %d valid solution(s)!\n\n', num_solutions);
        fprintf('┌──────┬──────────────┬──────────────┬──────────────┬──────────────┬──────────────┬──────────────┐\n');
        fprintf('│ Sol# │  θ₁ (deg)    │  θ₂ (deg)    │  θ₃ (deg)    │  θ₄ (deg)    │  θ₅ (deg)    │  θ₆ (deg)    │\n');
        fprintf('├──────┼──────────────┼──────────────┼──────────────┼──────────────┼──────────────┼──────────────┤\n');
        
        for i = 1:num_solutions
            theta_deg = rad2deg(theta_solutions(i, :));
            fprintf('│  %d   │ %12.2f │ %12.2f │ %12.2f │ %12.2f │ %12.2f │ %12.2f │\n', ...
                i, theta_deg(1), theta_deg(2), theta_deg(3), theta_deg(4), theta_deg(5), theta_deg(6));
        end
        
        fprintf('└──────┴──────────────┴──────────────┴──────────────┴──────────────┴──────────────┴──────────────┘\n');
    end
    fprintf('\n╚════════════════════════════════════════════════════════════════╝\n\n');
end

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
