%% Generate Reachable Test Points
% Creates 2 simple, guaranteed reachable configurations for IKM verification

function [T_point1, T_point2, theta1_config, theta2_config] = generate_test_points()
    
    % ========== TEST POINT 1: Simple configuration ==========
    % All zeros except theta2 and theta3 for reaching forward
    theta1_config = [0, -pi/2, pi/2, 0, 0, 0];
    
    fprintf('\n━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('TEST POINT 1: SIMPLE FORWARD REACH\n');
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('Configuration: θ = [%.2f°, %.2f°, %.2f°, %.2f°, %.2f°, %.2f°]\n\n', ...
        rad2deg(theta1_config));
    
    % Compute forward kinematics
    [T_point1, ~] = forward_kinematics(theta1_config);
    
    fprintf('Generated Position for IKM Test:\n');
    fprintf('  X = %.6f m\n', T_point1(1,4));
    fprintf('  Y = %.6f m\n', T_point1(2,4));
    fprintf('  Z = %.6f m\n\n', T_point1(3,4));
    
    % ========== TEST POINT 2: Different configuration ==========
    % Variation with different shoulder and elbow positioning
    theta2_config = [pi/4, -pi/3, pi/4, 0, 0, 0];
    
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('TEST POINT 2: ANGLED REACH\n');
    fprintf('━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━\n');
    fprintf('Configuration: θ = [%.2f°, %.2f°, %.2f°, %.2f°, %.2f°, %.2f°]\n\n', ...
        rad2deg(theta2_config));
    
    % Compute forward kinematics
    [T_point2, ~] = forward_kinematics(theta2_config);
    
    fprintf('Generated Position for IKM Test:\n');
    fprintf('  X = %.6f m\n', T_point2(1,4));
    fprintf('  Y = %.6f m\n', T_point2(2,4));
    fprintf('  Z = %.6f m\n\n', T_point2(3,4));
    
end
