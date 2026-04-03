%2D Robotic Arm Simulation (2DoF & 3DoF)
%
%Description: Here is a simulation of a 2D robotic arm with 2 and 3 degrees
%of freedom (2DoF & 3DoF). It draws predefined letter trajectories using
%inverse kinematics.
%
%Configuration:
%-2DoF: Elbow Up / Elbow Down
%-3DoF: Elbow Up / Elbow Down
%
%
%Author:Ana Sofía Londoño 
%Course: Mobile Robotics
%Year: 2026
%
%Note: Original implementation bases on course guidelines

clear all;close all; clc

%Link lenghts
L1= 20; %arm 1
L2= 15; %arm 2
L3= 5; % End effector

% 2DoF - Elbow Up 
figure('Name','2DoF - Elbow Up','NumberTitle','off')
setupPlane(L1+L2);
draw_circles(L1,L2);
name = draw_letters();
mov2ar(L1,L2,name,1);


% 2DoF - Elbow Down
figure('Name','2DoF - Elbow Down','NumberTitle','off')
setupPlane(L1+L2);
draw_circles(L1, L2);
name = draw_letters();
mov2ar(L1, L2, name, -1);

% 3DoF - Elbow Up 
figure('Name','3DoF - Elbow Up','NumberTitle','off')
setupPlane(L1+L2+L3);
draw_circles3(L1, L2, L3);
name = draw_letters();
mov3ar(L1, L2, L3, name, 1);

% 3DoF - Elbow Down
figure('Name','3DoF - Elbow Down','NumberTitle','off')
setupPlane(L1+L2+L3);
draw_circles3(L1, L2, L3);
name = draw_letters();
mov3ar(L1, L2, L3, name, -1);