%% UR5 Eight Configurations Analysis
% Displays all 8 possible configurations (aspects) of the UR5 to reach a target pose

function [configs] = ur5_eight_aspects(T_target)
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
    
    % ========== STEP 1: theta1 solutions ==========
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
        
        % ========== STEP 2: theta2, theta3 solutions ==========
        p_shoulder = [0; 0; d1];
        p_arm = p_target - p_shoulder;
        
        % Arm local coordinates
        x_local = c1*p_arm(1) + s1*p_arm(2);
        z_local = p_arm(3);
        
        % Distance to reach
        D = sqrt(x_local^2 + z_local^2);
        
        % Check reachability
        if D > (L1 + L2) + 1e-5 || D < abs(L1 - L2) - 1e-5
            continue;
        end
        
        % Law of cosines for theta3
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
            angle_to_target = atan2(z_local, x_local);
            angle_from_l1 = atan2(L2*sin(theta3), L1 + L2*cos(theta3));
            theta2 = angle_to_target - angle_from_l1;
            
            % ========== STEP 3: Solve wrist (theta4, theta5, theta6) ==========
            % Compute R03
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
            
            % ZYZ Euler angles
            sin_theta5 = sqrt(R36(1,3)^2 + R36(2,3)^2);
            theta5 = atan2(sin_theta5, R36(3,3));
            
            if sin_theta5 < 1e-6
                theta4 = 0;
                theta6 = atan2(R36(2,1), R36(1,1));
            else
                theta4 = atan2(R36(1,3), -R36(2,3));
                theta6 = atan2(R36(3,1), R36(3,2));
            end
            
            % Compile and verify solution
            theta_solution = [theta1, theta2, theta3, theta4, theta5, theta6];
            T_check = forward_kinematics_silent(theta_solution);
            
            pos_err = norm(T_check(1:3, 4) - p_target);
            rot_err = norm(T_check(1:3, 1:3) - R_target, 'fro');
            
            % Accept valid solutions
            if pos_err < 1e-5 && rot_err < 0.1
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
    fprintf('\n');
    fprintf('╔════════════════════════════════════════════════════════════════╗\n');
    fprintf('║            UR5 EIGHT POSSIBLE CONFIGURATIONS (ASPECTS)         ║\n');
    fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
    
    fprintf('Target Position (m): [%.6f, %.6f, %.6f]\n\n', p_target(1), p_target(2), p_target(3));
    
    if config_count == 0
        fprintf('WARNING: No valid configuration found!\n');
        fprintf('Target may be unreachable.\n');
    else
        fprintf('Found %d valid configuration(s):\n\n', config_count);
        
        % Table header
        fprintf('┌──────┬─────────────────────────────────────────────┬────────────────────────────────────────────────────────────┐\n');
        fprintf('│ #    │ Configuration Name                          │ Joint Angles (degrees)                                     │\n');
        fprintf('│      │                                             │ θ₁      θ₂      θ₃      θ₄      θ₅      θ₆             │\n');
        fprintf('├──────┼─────────────────────────────────────────────┼────────────────────────────────────────────────────────────┤\n');
        
        for i = 1:config_count
            config_name = configs(i).name;
            theta_deg = configs(i).theta_deg;
            
            % Pad config name to 41 characters
            name_padded = [config_name, repmat(' ', 1, max(0, 41 - length(config_name)))];
            
            fprintf('│ %2d   │ %s │ %7.2f %7.2f %7.2f %7.2f %7.2f %7.2f │\n', ...
                i, name_padded, theta_deg(1), theta_deg(2), theta_deg(3), ...
                theta_deg(4), theta_deg(5), theta_deg(6));
        end
        
        fprintf('├──────┼─────────────────────────────────────────────┼────────────────────────────────────────────────────────────┤\n');
        fprintf('│ #    │ Configuration                              │ Position Error (m)                                         │\n');
        fprintf('├──────┼─────────────────────────────────────────────┼────────────────────────────────────────────────────────────┤\n');
        
        for i = 1:config_count
            error_str = sprintf('%.2e', configs(i).error);
            config_name = configs(i).name;
            name_padded = [config_name, repmat(' ', 1, max(0, 41 - length(config_name)))];
            fprintf('│ %2d   │ %s │ %57s │\n', i, name_padded, error_str);
        end
        
        fprintf('└──────┴─────────────────────────────────────────────┴────────────────────────────────────────────────────────────┘\n\n');
        
        % Detailed breakdown
        fprintf('DETAILED CONFIGURATION BREAKDOWN:\n');
        fprintf('═════════════════════════════════\n\n');
        
        for i = 1:config_count
            fprintf('%d. %s\n', i, configs(i).name);
            fprintf('   Radians: [', '');
            fprintf('%8.5f ', configs(i).theta);
            fprintf(']\n');
            fprintf('   Degrees: [', '');
            fprintf('%8.2f ', configs(i).theta_deg);
            fprintf(']\n');
            fprintf('   Position: X=%.6f, Y=%.6f, Z=%.6f (m)\n', ...
                configs(i).position(1), configs(i).position(2), configs(i).position(3));
            fprintf('   Error: %.2e m\n\n', configs(i).error);
        end
        
        fprintf('╔════════════════════════════════════════════════════════════════╗\n');
        fprintf('║         All %d possible configuration(s) verified!             ║\n', config_count);
        fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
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
