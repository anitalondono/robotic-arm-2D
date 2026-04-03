function draw_circles(L1,L2)

% draw_circles: This function plots the reachable workspace of a 2-DoF 2D robotic arm
% using two circumferences:
%
% - Outer circle: Maximum reach (L1 + L2)
% - Inner circle: Minimum reach (|L1 - L2|)
%
% These boundaries define the valid workspace where the end-effector can move.
%
% Inputs:
%   L1 - Length of link 1
%   L2 - Length of link 2

% Generate angle values for full circle
theta_circ = linspace(0, 2*pi, 300);

% Compute workspace limits
R_max = L1 + L2; % 35
R_min = abs(L1 - L2); % 5

plot(R_max * cos(theta_circ), R_max * sin(theta_circ), 'w', 'LineWidth', 2); % Exterior
plot(R_min * cos(theta_circ), R_min * sin(theta_circ), 'w', 'LineWidth', 1.5); % Interior
end