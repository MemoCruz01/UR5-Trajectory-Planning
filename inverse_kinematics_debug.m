%% Inverse Kinematics with DEBUG OUTPUT
% Shows detailed information about what's happening at each step

function [theta_solutions, num_solutions] = inverse_kinematics_debug(T_target, verbose)
    
    if nargin < 2
        verbose = true;  % Default: show debug output
    end
    
    if ~isequal(size(T_target), [4, 4])
        error('Input must be a 4x4 homogeneous transformation matrix');
    end
    
    DH = DH_parameters_clean();
    p_target = T_target(1:3, 4);
    R_target = T_target(1:3, 1:3);
    
    % Link parameters
    a2 = DH(2, 1);
    a3 = DH(3, 1);
    d1 = DH(1, 2);
    L1 = abs(a2);
    L2 = abs(a3);
    
    if verbose
        fprintf('\n🔍 DEBUG: Inverse Kinematics Solver\n');
        fprintf('═══════════════════════════════════════════\n');
        fprintf('Target Position: [%.6f, %.6f, %.6f]\n', p_target(1), p_target(2), p_target(3));
        fprintf('Distance from origin: %.6f m\n', norm(p_target));
        fprintf('Link lengths: L1 = %.6f, L2 = %.6f\n', L1, L2);
        fprintf('Shoulder height d1: %.6f\n\n', d1);
    end
    
    theta_solutions = [];
    
    % ========== STEP 1: theta1 solutions ==========
    theta1_candidates = [
        atan2(p_target(2), p_target(1));
        atan2(p_target(2), p_target(1)) + pi
    ];
    
    solution_count = 0;
    
    for t1_idx = 1:2
        theta1 = theta1_candidates(t1_idx);
        c1 = cos(theta1);
        s1 = sin(theta1);
        
        if verbose
            fprintf('─ Trying theta1 = %.4f rad (%.2f°)\n', theta1, rad2deg(theta1));
        end
        
        % ========== STEP 2: Project into arm plane ==========
        p_shoulder = [0; 0; d1];
        p_arm = p_target - p_shoulder;
        
        % Local arm plane coordinates
        x_local = c1 * p_arm(1) + s1 * p_arm(2);
        z_local = p_arm(3);
        
        D = sqrt(x_local^2 + z_local^2);
        
        if verbose
            fprintf('  Shoulder position: [0, 0, %.6f]\n', d1);
            fprintf('  Relative position: [%.6f, %.6f, %.6f]\n', p_arm(1), p_arm(2), p_arm(3));
            fprintf('  Arm plane coords: x=%.6f, z=%.6f\n', x_local, z_local);
            fprintf('  Distance to target in arm plane: D = %.6f m\n', D);
            fprintf('  Reachability range: [%.6f, %.6f]\n', abs(L1-L2), L1+L2);
        end
        
        % Check reachability WITHOUT strict tolerances
        if D > (L1 + L2) + 1e-6 || D < abs(L1 - L2) - 1e-6
            if verbose
                fprintf('  ❌ NOT REACHABLE (outside workspace)\n\n');
            end
            continue;
        end
        
        % Clamp for numerical stability
        cos_theta3 = (D^2 - L1^2 - L2^2) / (2 * L1 * L2);
        
        if verbose
            fprintf('  cos(θ₃) = %.6f\n', cos_theta3);
        end
        
        if abs(cos_theta3) > 1.0 + 1e-10
            if verbose
                fprintf('  ❌ SINGULARITY: cos(θ₃) out of range\n\n');
            end
            continue;
        end
        
        cos_theta3 = max(-1, min(1, cos_theta3));
        
        % ========== STEP 3: Two elbow solutions ==========
        for sign3 = [1, -1]
            theta3 = sign3 * acos(cos_theta3);
            
            elbow_type = ' ELBOW UP';
            if sign3 < 0
                elbow_type = ' ELBOW DOWN';
            end
            
            if verbose
                fprintf('  %s: θ₃ = %.4f rad (%.2f°)\n', elbow_type, theta3, rad2deg(theta3));
            end
            
            % Compute theta2
            alpha = atan2(z_local, x_local);
            beta = atan2(L2 * sin(theta3), L1 + L2 * cos(theta3));
            theta2 = alpha - beta;
            
            if verbose
                fprintf('    θ₂ = %.4f rad (%.2f°)\n', theta2, rad2deg(theta2));
            end
            
            % ========== STEP 4: Wrist angles ==========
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
            
            R36 = R03' * R_target;
            
            % Extract wrist angles
            cos_theta5 = R36(3,3);
            cos_theta5 = max(-1, min(1, cos_theta5));
            sin_theta5 = sqrt(max(0, 1 - cos_theta5^2));
            theta5 = atan2(sin_theta5, cos_theta5);
            
            if sin_theta5 < 1e-4
                theta4 = 0;
                theta6 = atan2(-R36(1,2), R36(1,1));
            else
                theta4 = atan2(R36(1,3) / sin_theta5, -R36(2,3) / sin_theta5);
                theta6 = atan2(R36(3,1) / sin_theta5, R36(3,2) / sin_theta5);
            end
            
            % ========== Verification ==========
            theta_sol = [theta1, theta2, theta3, theta4, theta5, theta6];
            T_fk = forward_kinematics_silent(theta_sol);
            
            pos_error = norm(T_fk(1:3, 4) - p_target);
            
            if verbose
                fprintf('    Position error: %.6f m (%.2f mm)\n', pos_error, pos_error*1000);
            end
            
            % Accept if position matches (generous tolerance)
            if pos_error < 0.02  % 2 cm tolerance
                solution_count = solution_count + 1;
                theta_solutions = [theta_solutions; theta_sol];
                
                if verbose
                    fprintf('    ✓ SOLUTION ACCEPTED!\n\n');
                end
            else
                if verbose
                    fprintf('    ❌ Position error too large\n\n');
                end
            end
        end
    end
    
    num_solutions = solution_count;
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
