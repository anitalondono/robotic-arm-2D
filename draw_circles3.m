function draw_circles3(L1, L2, L3)

%draw_circles3: This function plots the reachable workspace of a 3DoF 2D robotic arm.
%
% The workspace is defined by:
% - Maximum reach: L1 + L2 + L3
% - Minimum reach: max(0, Lmax - sum(other links))
%
% Unlike the 2DoF case, the minimum radius must consider all possible
% link configurations.
%
% Inputs:
%   L1, L2, L3 - Lengths of the robotic arm links

theta = linspace(0,2*pi,300);

R_max = L1 + L2 + L3;
R_min = abs(L1 - L2 - L3);

plot(R_max*cos(theta), R_max*sin(theta),'w','LineWidth',2);
plot(R_min*cos(theta), R_min*sin(theta),'w','LineWidth',1.5);

end