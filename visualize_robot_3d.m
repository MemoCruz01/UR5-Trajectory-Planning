%═══════════════════════════════════════════════════════════════════════════
% visualize_robot_3d.m
%═══════════════════════════════════════════════════════════════════════════
% 3D visualization of UR5 robot configuration
%
% INPUT:
%   ax - Axes handle to plot on
%   joint_positions - [7x3] joint positions from compute_joint_positions
%   ee_trace - [nx3] end-effector trajectory trace (optional)
%   waypoint_num - Current waypoint number (for title)

function visualize_robot_3d(ax, joint_positions, ee_trace, waypoint_num)
    
    if nargin < 3
        ee_trace = [];
    end
    if nargin < 4
        waypoint_num = 1;
    end
    
    cla(ax);  % Clear axis
    hold(ax, 'on');
    
    % Plot robot links as lines connecting joints
    colors = [1, 0, 0; 0.8, 0, 0; 0.6, 0, 0; 0, 0.7, 0; 0, 0.5, 0; 0, 0, 1];
    
    for i = 1:6
        % Draw link from joint i to joint i+1
        start_pos = joint_positions(i, :);
        end_pos = joint_positions(i+1, :);
        
        plot3(ax, [start_pos(1), end_pos(1)], ...
                  [start_pos(2), end_pos(2)], ...
                  [start_pos(3), end_pos(3)], ...
                  'Color', colors(i, :), 'LineWidth', 3);
    end
    
    % Plot joint positions as black spheres
    for i = 1:7
        scatter3(ax, joint_positions(i, 1), joint_positions(i, 2), joint_positions(i, 3), ...
                 100, 'k', 'filled');
    end
    
    % Plot end-effector position (joint 7) as larger blue sphere
    scatter3(ax, joint_positions(7, 1), joint_positions(7, 2), joint_positions(7, 3), ...
             200, 'b', 'filled', 'DisplayName', 'End-Effector');
    
    % Plot end-effector trajectory trace
    if ~isempty(ee_trace) && size(ee_trace, 1) > 0
        plot3(ax, ee_trace(:, 1), ee_trace(:, 2), ee_trace(:, 3), ...
              'b--', 'LineWidth', 1.5, 'DisplayName', 'EE Trajectory');
    end
    
    % Formatting
    axis(ax, 'equal');
    grid(ax, 'on');
    xlabel(ax, 'X (m)');
    ylabel(ax, 'Y (m)');
    zlabel(ax, 'Z (m)');
    title(ax, sprintf('UR5 Trajectory - Waypoint %d', waypoint_num));
    
    % Set axis limits - zoomed in for better view
    axis(ax, [-0.35, 0.35, -0.35, 0.35, -0.05, 0.35]);
    
    % Viewing angle
    view(ax, [30, 30]);
    
    hold(ax, 'off');
    drawnow;
end
