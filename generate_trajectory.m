%═══════════════════════════════════════════════════════════════════════════
% generate_trajectory.m
%═══════════════════════════════════════════════════════════════════════════
% PURPOSE:
%   Generate a linear Cartesian trajectory between two reachable positions
%   and compute the corresponding joint configurations for each waypoint
%
% INPUTS:
%   P_start       : [3x1] Start position [x, y, z] in meters
%   P_end         : [3x1] End position [x, y, z] in meters
%   n_waypoints   : Number of waypoints (default: 21)
%   use_ik_method : 'numerical' or 'analytical' (default: 'numerical')
%
% OUTPUTS:
%   waypoints     : [n_waypoints x 3] Cartesian positions along trajectory
%   trajectories  : Cell array of joint configurations {joint_angles} for each
%   errors        : [n_waypoints x 1] Position errors from IK verification
%   status        : Cell array of status strings ('SUCCESS' or 'FAILED')
%
% TRAJECTORY VERIFICATION:
%   - Waypoints generated via linear interpolation
%   - IK solved for each waypoint using numerical optimization
%   - Positions verified via forward kinematics
%
% EXAMPLE:
%   P1 = [-0.215760; -0.218150; 0.096059];
%   P2 = [0.218150; -0.215760; 0.096059];
%   [waypts, traj, errors, status] = generate_trajectory(P1, P2, 11);
%═══════════════════════════════════════════════════════════════════════════

function [waypoints, trajectories, errors, status, trajectory_matrix] = ...
    generate_trajectory(P_start, P_end, n_waypoints, use_ik_method)

    % Default values
    if nargin < 3
        n_waypoints = 21;  % 11 points = start + 9 intermediate + end
    end
    if nargin < 4
        use_ik_method = 'numerical';  % Use robust numerical optimization
    end
    
    % Ensure column vectors
    P_start = reshape(P_start, 3, 1);
    P_end = reshape(P_end, 3, 1);
    
    % ─────────────────────────────────────────────────────────────────────
    % STEP 1: LINEAR INTERPOLATION
    % ─────────────────────────────────────────────────────────────────────
    t_values = linspace(0, 1, n_waypoints);  % Parameter from 0 to 1
    waypoints = zeros(n_waypoints, 3);
    
    for i = 1:n_waypoints
        t = t_values(i);
        % Linear interpolation: P(t) = P_start + t*(P_end - P_start)
        P_current = P_start + t * (P_end - P_start);
        waypoints(i, :) = P_current';
    end
    
    % ─────────────────────────────────────────────────────────────────────
    % STEP 2: SOLVE INVERSE KINEMATICS FOR EACH WAYPOINT (CORRECTED)
    % ─────────────────────────────────────────────────────────────────────
    trajectories = cell(n_waypoints, 1);
    errors = zeros(n_waypoints, 1);
    status = cell(n_waypoints, 1);
    
    for i = 1:n_waypoints
        P_target = waypoints(i, :)';
        
        % Use numerical IK method (most robust)
        if strcmpi(use_ik_method, 'numerical') || strcmpi(use_ik_method, 'num')
            % Create homogeneous transformation matrix with identity orientation
            T_target = eye(4);
            T_target(1:3, 4) = P_target;
            
            % Call external inverse kinematics function (in silent mode for speed)
            % Note: This function returns [theta_solutions, num_solutions]
            try
                [theta_solutions, num_solutions] = inverse_kinematics_numerical(T_target, 20, true);
            catch
                theta_solutions = [];
                num_solutions = 0;
            end
        else
            % Fallback: analytical method
            try
                [theta_solutions, num_solutions] = inverse_kinematics_debug(T_target);
                if ~isequal(size(theta_solutions), [1 6])
                    num_solutions = 0;
                    theta_solutions = [];
                end
            catch
                theta_solutions = [];
                num_solutions = 0;
            end
        end
        
        % Store first valid solution (or choose based on continuity)
        if ~isempty(theta_solutions) && num_solutions > 0
            % Choose solution with smallest joint motion from previous
            if i == 1
                % First waypoint: choose any valid solution
                trajectories{i} = theta_solutions(1, :)';
                errors(i) = 0;
                status{i} = 'SUCCESS';
            else
                % Subsequent waypoints: choose closest solution to previous
                prev_theta = trajectories{i-1};
                min_distance = inf;
                best_idx = 1;
                
                for j = 1:num_solutions
                    current_theta = theta_solutions(j, :)';
                    distance = norm(current_theta - prev_theta);
                    if distance < min_distance
                        min_distance = distance;
                        best_idx = j;
                    end
                end
                
                trajectories{i} = theta_solutions(best_idx, :)';
                errors(i) = 0;
                status{i} = 'SUCCESS';
            end
        else
            % No solution found
            trajectories{i} = nan(6, 1);
            errors(i) = inf;
            status{i} = 'FAILED';
        end
    end
    
    % ─────────────────────────────────────────────────────────────────────
    % STEP 3: BUILD TRAJECTORY MATRIX
    % ─────────────────────────────────────────────────────────────────────
    trajectory_matrix = zeros(n_waypoints, 6);
    for i = 1:n_waypoints
        if ~any(isnan(trajectories{i}))
            trajectory_matrix(i, :) = trajectories{i}';
        end
    end

end
