%% Generate SIMPLE, GUARANTEED Reachable Test Points
% Uses extremely simple configurations to avoid singularities

function [T_point1, T_point2, theta1_config, theta2_config] = generate_test_points_simple()
    
    % ========== TEST POINT 1: Simple symmetric configuration ==========
    % A simple 45-45-90 triangle: should reach a midrange point
    theta1_config = [0, -pi/4, pi/4, 0, 0, 0];
    
    fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('TEST POINT 1: SYMMETRIC ARM CONFIGURATION (45-45°)\n');
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('Configuration: θ = [%.2f°, %.2f°, %.2f°, %.2f°, %.2f°, %.2f°]\n\n', ...
        rad2deg(theta1_config));
    
    [T_point1, ~] = forward_kinematics(theta1_config);
    
    fprintf('Generated Position for IKM Test:\n');
    fprintf('  X = %.6f m\n', T_point1(1,4));
    fprintf('  Y = %.6f m\n', T_point1(2,4));
    fprintf('  Z = %.6f m\n', T_point1(3,4));
    fprintf('  Distance from origin: %.6f m\n\n', norm(T_point1(1:3,4)));
    
    % ========== TEST POINT 2: Side position ==========
    % Rotated 90 degrees from point 1 (shoulder rotation)
    theta2_config = [pi/2, -pi/4, pi/4, 0, 0, 0];
    
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('TEST POINT 2: ROTATED ARM CONFIGURATION (Shoulder 90°)\n');
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('Configuration: θ = [%.2f°, %.2f°, %.2f°, %.2f°, %.2f°, %.2f°]\n\n', ...
        rad2deg(theta2_config));
    
    [T_point2, ~] = forward_kinematics(theta2_config);
    
    fprintf('Generated Position for IKM Test:\n');
    fprintf('  X = %.6f m\n', T_point2(1,4));
    fprintf('  Y = %.6f m\n', T_point2(2,4));
    fprintf('  Z = %.6f m\n', T_point2(3,4));
    fprintf('  Distance from origin: %.6f m\n\n', norm(T_point2(1:3,4)));
    
end
