%═══════════════════════════════════════════════════════════════════════════
% DEBUG_IK_Function.m - Test the inverse_kinematics_numerical function directly
%═══════════════════════════════════════════════════════════════════════════

clear all; close all; clc;

fprintf('\n╔═══════════════════════════════════════════════════════╗\n');
fprintf('║    DEBUGGING IK FUNCTION                              ║\n');
fprintf('╚═══════════════════════════════════════════════════════╝\n\n');

% Test with known reachable point
P_test = [-0.215760; -0.218150; 0.096059];

fprintf('Testing with P = [%.6f, %.6f, %.6f]\n\n', P_test(1), P_test(2), P_test(3));

% Create transformation matrix
T_test = eye(4);
T_test(1:3, 4) = P_test;

fprintf('T_test =\n');
disp(T_test);

try
    fprintf('\nCalling inverse_kinematics_numerical...\n');
    fprintf('─────────────────────────────────────────────\n\n');
    
    [theta_solutions, num_solutions] = inverse_kinematics_numerical(T_test, 5);
    
    fprintf('\n─────────────────────────────────────────────\n');
    fprintf('Return values:\n');
    fprintf('  num_solutions = %d\n', num_solutions);
    fprintf('  theta_solutions size = [%d x %d]\n', size(theta_solutions, 1), size(theta_solutions, 2));
    
    if ~isempty(theta_solutions)
        fprintf('\nFirst solution (radians):\n');
        disp(theta_solutions(1, :));
        fprintf('\nFirst solution (degrees):\n');
        disp(rad2deg(theta_solutions(1, :)));
    end
    
    fprintf('\n✓ Function executed successfully\n');
    
catch ME
    fprintf('\n✗ ERROR occurred\n');
    fprintf('Message: %s\n', ME.message);
    fprintf('\nStack trace:\n');
    for i = 1:length(ME.stack)
        fprintf('  %s (line %d)\n', ME.stack(i).name, ME.stack(i).line);
    end
end

fprintf('\n═════════════════════════════════════════════════════════\n\n');
