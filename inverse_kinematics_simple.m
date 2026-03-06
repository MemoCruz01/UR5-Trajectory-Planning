%% Simplified Inverse Kinematics (Position-Focused)
% More robust approach: solve position first, then wrist angles
% Focuses on reaching the target position accurately

function [theta_solutions, num_solutions] = inverse_kinematics_simple(T_target)
    
    if ~isequal(size(T_target), [4, 4])
        error('Input must be a 4x4 homogeneous transformation matrix');
    end
    
    DH = DH_parameters_clean();
    p_target = T_target(1:3, 4);  % Only care about position
    R_target = T_target(1:3, 1:3);
    
    % Link parameters
    a2 = DH(2, 1);
    a3 = DH(3, 1);
    d1 = DH(1, 2);
    L1 = abs(a2);
    L2 = abs(a3);
    
    theta_solutions = [];
    
    % ========== STEP 1: theta1 (two solutions) ==========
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
        
        % ========== STEP 2: Solve 2-link arm for position ==========
        % Project target into arm plane
        p_shoulder = [0; 0; d1];
        p_rel = p_target - p_shoulder;
        
        % Distance in arm plane (from shoulder to target)
        x_arm = c1 * p_rel(1) + s1 * p_rel(2);  % Horizontal component
        z_arm = p_rel(3);                        % Vertical component
        
        D = sqrt(x_arm^2 + z_arm^2);
        
        % Check reachability WITHOUT strict tolerances
        if D > (L1 + L2) + 1e-5 || D < abs(L1 - L2) - 1e-5
            continue;
        end
        
        % Clamp for numerical stability
        cos_theta3 = (D^2 - L1^2 - L2^2) / (2 * L1 * L2);
        cos_theta3 = max(-1, min(1, cos_theta3));
        
        % Two elbow configurations
        for sign3 = [1, -1]
            theta3 = sign3 * acos(cos_theta3);
            
            % Compute theta2
            alpha = atan2(z_arm, x_arm);  % Angle to target from shoulder
            beta = atan2(L2 * sin(theta3), L1 + L2 * cos(theta3));
            theta2 = alpha - beta;
            
            % ========== STEP 3: Solve wrist (theta4, theta5, theta6) ==========
            % Use simple heuristic: keep wrist straight (small angles) if possible
            c2 = cos(theta2);
            s2 = sin(theta2);
            c3 = cos(theta3);
            s3 = sin(theta3);
            c23 = cos(theta2 + theta3);
            s23 = sin(theta2 + theta3);
            
            % R03 from first 3 joints
            R03 = [
                c1*c23,  -c1*s23,  s1;
                s1*c23,  -s1*s23, -c1;
                s23,      c23,     0
            ];
            
            % R36 = R03^T * R_target
            R36 = R03' * R_target;
            
            % Extract wrist angles with better numerical handling
            % Check if singularity
            cos_theta5 = R36(3,3);
            cos_theta5 = max(-1, min(1, cos_theta5));
            sin_theta5 = sqrt(max(0, 1 - cos_theta5^2));
            theta5 = atan2(sin_theta5, cos_theta5);
            
            if sin_theta5 < 1e-4  % Singularity
                theta4 = 0;
                theta6 = atan2(-R36(1,2), R36(1,1));
            else
                theta4 = atan2(R36(1,3) / sin_theta5, -R36(2,3) / sin_theta5);
                theta6 = atan2(R36(3,1) / sin_theta5, R36(3,2) / sin_theta5);
            end
            
            % ========== Verification (position-focused) ==========
            theta_sol = [theta1, theta2, theta3, theta4, theta5, theta6];
            T_fk = forward_kinematics_silent(theta_sol);
            
            pos_error = norm(T_fk(1:3, 4) - p_target);
            rot_error = norm(T_fk(1:3, 1:3) - R_target, 'fro');
            
            % Accept if position is accurate (1cm tolerance)
            % Rotation can be less perfect since we're position-focused
            if pos_error < 0.01  % 1 cm
                solution_count = solution_count + 1;
                theta_solutions = [theta_solutions; theta_sol];
            end
        end
    end
    
    num_solutions = solution_count;
    
    % ========== Display Results ==========
    fprintf('\n╔════════════════════════════════════════════════════════════════╗\n');
    fprintf('║        INVERSE KINEMATICS RESULT (Position-Focused)           ║\n');
    fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
    fprintf('Target Position (m): [%.6f, %.6f, %.6f]\n', p_target(1), p_target(2), p_target(3));
    fprintf('Distance from origin: %.6f m\n\n', norm(p_target));
    
    if num_solutions == 0
        fprintf('❌ WARNING: No valid solution found!\n');
        fprintf('Possible causes:\n');
        fprintf('  • Target is outside the workspace\n');
        fprintf('  • Numerical precision issues\n');
        fprintf('  • Complex rotation requirements\n');
        fprintf('\nUR5 maximum reach: ~0.85 m\n');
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
        
        fprintf('└──────┴──────────────┴──────────────┴──────────────┴──────────────┴──────────────┴──────────────┘\n\n');
        
        % Verification
        fprintf('VERIFICATION - Forward Kinematics Check:\n');
        fprintf('─────────────────────────────────────\n');
        for i = 1:num_solutions
            T_check = forward_kinematics_silent(theta_solutions(i, :));
            pos_err = norm(T_check(1:3, 4) - p_target);
            fprintf('Solution %d: Position error = %.6f m (%.2f mm)\n', i, pos_err, pos_err*1000);
        end
        fprintf('\n');
    end
    fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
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
