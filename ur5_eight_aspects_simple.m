%% UR5 Eight Configurations (Simplified)
% More robust version that focuses on position accuracy

function [configs] = ur5_eight_aspects_simple(T_target)
    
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
    
    configs = [];
    config_count = 0;
    
    % ========== theta1 solutions ==========
    theta1_solutions = [
        atan2(p_target(2), p_target(1));
        atan2(p_target(2), p_target(1)) + pi
    ];
    
    theta1_names = {'RIGHT shoulder', 'LEFT shoulder'};
    
    % ========== Main loop: Try each theta1 ==========
    for t1_idx = 1:2
        theta1 = theta1_solutions(t1_idx);
        shoulder_type = theta1_names{t1_idx};
        c1 = cos(theta1);
        s1 = sin(theta1);
        
        % ========== Solve 2-link arm ==========
        p_shoulder = [0; 0; d1];
        p_rel = p_target - p_shoulder;
        
        x_arm = c1*p_rel(1) + s1*p_rel(2);
        z_arm = p_rel(3);
        
        D = sqrt(x_arm^2 + z_arm^2);
        
        % Check reachability
        if D > (L1 + L2) * 1.001 || D < abs(L1 - L2) * 0.999
            continue;
        end
        
        % Law of cosines
        cos_theta3 = (D^2 - L1^2 - L2^2) / (2 * L1 * L2);
        cos_theta3 = max(-1, min(1, cos_theta3));
        
        % Two elbow solutions
        elbow_solutions = {
            struct('theta3', acos(cos_theta3), 'type', 'ELBOW UP'),
            struct('theta3', -acos(cos_theta3), 'type', 'ELBOW DOWN')
        };
        
        % ========== For each elbow configuration ==========
        for elbow_idx = 1:2
            theta3 = elbow_solutions{elbow_idx}.theta3;
            elbow_type = elbow_solutions{elbow_idx}.type;
            
            % Compute theta2
            alpha = atan2(z_arm, x_arm);
            beta = atan2(L2*sin(theta3), L1 + L2*cos(theta3));
            theta2 = alpha - beta;
            
            % ========== Solve wrist ==========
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
            
            % ZYZ Euler angles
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
            
            % ========== Verify solution ==========
            theta_solution = [theta1, theta2, theta3, theta4, theta5, theta6];
            T_check = forward_kinematics_silent(theta_solution);
            
            pos_err = norm(T_check(1:3, 4) - p_target);
            
            % Accept if position is accurate
            if pos_err < 0.01  % 1 cm tolerance
                config_count = config_count + 1;
                
                % Determine wrist type
                wrist_type = 'WRIST NORMAL';
                if theta6 < -pi/2 || theta6 > pi/2
                    wrist_type = 'WRIST FLIP';
                end
                
                config_name = sprintf('%s + %s + %s', shoulder_type, elbow_type, wrist_type);
                
                configs(config_count).name = config_name;
                configs(config_count).theta = theta_solution;
                configs(config_count).theta_deg = rad2deg(theta_solution);
                configs(config_count).position = T_check(1:3, 4);
                configs(config_count).error = pos_err;
            end
        end
    end
    
    % ========== Display Results ==========
    fprintf('\n╔════════════════════════════════════════════════════════════════╗\n');
    fprintf('║            UR5 MULTIPLE CONFIGURATIONS ANALYSIS               ║\n');
    fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
    
    if config_count == 0
        fprintf('⚠  No configurations found.\n');
    else
        fprintf('✓ Found %d configuration(s):\n\n', config_count);
        
        % Table header
        fprintf('┌──────┬──────────────────────────────┬──────────────────────────────┬──────────────┐\n');
        fprintf('│ #    │ Configuration                │ Joint Angles (degrees)       │ Error (mm)   │\n');
        fprintf('│      │                              │ θ₁   θ₂   θ₃   θ₄   θ₅   θ₆ │              │\n');
        fprintf('├──────┼──────────────────────────────┼──────────────────────────────┼──────────────┤\n');
        
        for i = 1:config_count
            config_name = configs(i).name;
            theta_deg = configs(i).theta_deg;
            error_mm = configs(i).error * 1000;
            
            % Pad config name
            name_padded = [config_name, repmat(' ', 1, max(0, 28 - length(config_name)))];
            
            fprintf('│ %2d   │ %s │ %5.0f %5.0f %5.0f %5.0f %5.0f %5.0f │ %12.2f │\n', ...
                i, name_padded, theta_deg(1), theta_deg(2), theta_deg(3), ...
                theta_deg(4), theta_deg(5), theta_deg(6), error_mm);
        end
        
        fprintf('└──────┴──────────────────────────────┴──────────────────────────────┴──────────────┘\n\n');
    end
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
