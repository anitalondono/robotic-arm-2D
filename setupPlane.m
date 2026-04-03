function setupPlane (L_total)

%setupPlane configures the visualization environment
%Inputs: L_total - Total length of the robotic arm 
%This function:
% - Sets dark background
% - Centers axes at origin
% - Defines workspace limits
% - Configures grid and axis appearance

% Set figure background color
set(gcf,'Color', [0.1, 0.1, 0.1]);
hold on; grid on;

% Define workspace limits
limit = L_total + 10;
axis([-limit limit -limit limit])
axis equal;

% Customize axes appearance
ax = gca;
ax.Color = [0.1, 0.1, 0.1];
ax.XAxisLocation = 'origin';
ax.YAxisLocation = 'origin';
ax.XColor = 'w';
ax.YColor = 'w';
ax.GridColor = [0.4, 0.4, 0.4];

end
