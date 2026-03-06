%% Numerical Inverse Kinematics Solver
% Uses optimization to find joint angles
% More robust than analytical approach for difficult targets

function [theta_solutions, num_solutions] = inverse_kinematics_numerical(T_target, max_attempts, silent_mode)
    
    if nargin < 2
        max_attempts = 20;  % Number of random initial guesses
    end
    if nargin < 3
        silent_mode = false;  % Default: show output
    end
    
    if ~isequal(size(T_target), [4, 4])
        error('Input must be a 4x4 homogeneous transformation matrix');
    end
    
    p_target = T_target(1:3, 4);
    
    theta_solutions = [];
    unique_solutions = [];
    
    % Try multiple random initial guesses
    for attempt = 1:max_attempts
        % Random initial guess
        theta_init = rand(1, 6) * 2 * pi - pi;  % Random angles between -π and π
        
        % Minimize position error using fminunc
        options = optimoptions('fminunc', ...
            'Display', 'off', ...
            'MaxIterations', 1000, ...
            'TolFun', 1e-10);
        
        [theta_sol, error_final, exitflag] = fminunc(...
            @(theta) position_error(theta, p_target), ...
            theta_init, options);
        
        % If optimization succeeded with small error
        if error_final < 0.01  % 1 cm tolerance
            % Check if this is a new solution (not duplicate)
            is_new = true;
            for i = 1:size(unique_solutions, 1)
                if norm(theta_sol - unique_solutions(i, :)) < 0.1  % Within 0.1 rad
                    is_new = false;
                    break;
                end
            end
            
            if is_new
                unique_solutions = [unique_solutions; theta_sol];
            end
        end
    end
    
    theta_solutions = unique_solutions;
    num_solutions = size(unique_solutions, 1);
    
    % ========== Display Results (only if not silent) ==========
    if ~silent_mode
        fprintf('\n╔════════════════════════════════════════════════════════════════╗\n');
        fprintf('║     INVERSE KINEMATICS (Numerical Optimization Method)        ║\n');
        fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
        fprintf('Target Position (m): [%.6f, %.6f, %.6f]\n', p_target(1), p_target(2), p_target(3));
        fprintf('Distance from origin: %.6f m\n\n', norm(p_target));
        
        if num_solutions == 0
            fprintf('❌ No valid solutions found\n');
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
            fprintf('VERIFICATION:\n');
            fprintf('─────────────\n');
            for i = 1:num_solutions
                T_check = forward_kinematics_silent(theta_solutions(i, :));
                pos_err = norm(T_check(1:3, 4) - p_target);
                fprintf('Solution %d: Position error = %.6f m (%.2f mm)\n', i, pos_err, pos_err*1000);
            end
            fprintf('\n');
        end
        fprintf('╚════════════════════════════════════════════════════════════════╝\n\n');
    end
end

function [error] = position_error(theta, p_target)
    % Objective function: position error only
    T = forward_kinematics_silent(theta);
    p_reached = T(1:3, 4);
    error = norm(p_reached - p_target);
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
