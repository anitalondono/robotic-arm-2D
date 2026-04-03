function mov3ar(L1,L2,L3,name,config)
%mov3ar:This function animates a 3DoF 2D robotic arm to draw letters using
% inverse kinematics.
%
% Strategy:
% The 3DoF problem is reduced to a 2DoF problem by computing the wrist
% position (end-effector minus L3 contribution).
%
% Inputs:
%   L1, L2, L3 - Link lengths
%   name       - Cell array with letter coordinates
%   config     - Elbow configuration:
%                 1  = elbow down
%                -1  = elbow up

% Base
x0=0;
y0=0;

% Initial angles
theta1_ini=45;
theta2_ini=35;
theta3_ini=10;

% Initial forward kinematics
x1_ini = L1 * cosd(theta1_ini);
y1_ini = L1 * sind(theta1_ini); 
x2_ini = x1_ini + L2 * cosd(theta1_ini + theta2_ini);
y2_ini = y1_ini + L2 * sind(theta1_ini + theta2_ini); 
x3_ini = x2_ini + L3 * cosd(theta1_ini + theta2_ini + theta3_ini);
y3_ini = y2_ini + L3 * sind(theta1_ini + theta2_ini + theta3_ini); 

% Current position
PosActualX = x3_ini;
PosActualY = y3_ini;

% Plot joints
A_j1 = plot(x0, y0, 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'y')
A_j2 = plot(x1_ini, y1_ini,'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
A_j3 = plot(x2_ini, y2_ini,'go', 'MarkerSize', 10, 'MarkerFaceColor', 'b'); % Wrist
A_j4 = plot(x3_ini, y3_ini, 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'y');% End Effector

% Plot links
brazo1 = line([0 x1_ini], [0 y1_ini], 'Color', 'r', 'LineWidth', 3);
brazo2 = line([x1_ini x2_ini], [y1_ini y2_ini], 'Color', 'b', 'LineWidth', 3);
brazo3 = line([x2_ini x3_ini], [y2_ini y3_ini], 'Color', 'y', 'LineWidth', 3);



for L = 1:length(name)

    letraActual = name{L};  
    P_objetivo = letraActual(1, :); 

    pasos_vuelo = 15;
    caminoX = linspace(PosActualX, P_objetivo(1), pasos_vuelo);
    caminoY = linspace(PosActualY, P_objetivo(2), pasos_vuelo);

    %Loop through letters
    for v = 1:pasos_vuelo
        Vx = caminoX(v);
        Vy = caminoY(v);
        proyeccion = 0;

        if Vx >= 0
            configuration = -1 * config;  
        else
            configuration = 1 * config; 
        end

        % Compute wrist position
        x3_v = Vx - L3 * cosd(proyeccion);
        y3_v = Vy - L3 * sind(proyeccion);
        
         % Inverse kinematics
        arg_v = (x3_v^2 + y3_v^2 - L1^2 - L2^2) / (2 * L1 * L2);
        th2_v = configuration * acosd(max(min(arg_v, 1), -1)); %codo arriba 
        th1_v = atan2d(y3_v, x3_v) - atan2d(L2*sind(th2_v), L1 + L2*cosd(th2_v));
        
        % Forward kinematics
        x1_v = L1 * cosd(th1_v);
        y1_v = L1 * sind(th1_v);
        x2_v = x1_v + L2 * cosd(th1_v + th2_v);
        y2_v = y1_v + L2 * sind(th1_v + th2_v);
        
        % Update robot
        set(brazo1, 'XData', [0 x1_v], 'YData', [0 y1_v]);
        set(brazo2, 'XData', [x1_v x2_v], 'YData', [y1_v y2_v]);
        set(brazo3, 'XData', [x2_v Vx], 'YData', [y2_v Vy]);
        set(A_j2, 'XData', x1_v, 'YData', y1_v);
        set(A_j3, 'XData', x2_v, 'YData', y2_v);
        set(A_j4, 'XData', Vx, 'YData', Vy);
        drawnow;
        pause(0.03); 
    end

    % Draw
    linea_union= plot(nan, nan, 'm', 'LineWidth', 2);
    x_punto = []; y_punto= [];

    
    for i = 1:size(letraActual, 1)
        Px = letraActual(i, 1);
        Py = letraActual(i, 2);

        if Px >= 0
            configuration = -1 * config;  
        else
            configuration = 1 * config; 
        end

        mov_muneca=20*sin(i) 
        x3 = Px - L3 * cosd(mov_muneca);
        y3 = Py - L3 * sind(mov_muneca);
        
        cos_theta2 = (x3^2 + y3^2 - L1^2 - L2^2) / (2 * L1 * L2);
        theta2 = configuration * acosd(max(min(cos_theta2, 1), -1));

       
        theta1 = atan2d(y3, x3) - atan2d(L2*sind(theta2), L1 + L2*cosd(theta2));
        
        
        x1_act = L1 * cosd(theta1);
        y1_act = L1 * sind(theta1);
        x2_act = x1_act + L2 * cosd(theta1 + theta2);
        y2_act = y1_act + L2 * sind(theta1 + theta2);

        
        set(brazo1, 'XData', [0 x1_act], 'YData', [0 y1_act]);
        set(brazo2, 'XData', [x1_act x2_act], 'YData', [y1_act y2_act]);
        set(brazo3, 'XData', [x2_act Px], 'YData', [y2_act Py]);
        set(A_j2, 'XData', x1_act, 'YData', y1_act);
        set(A_j3, 'XData', x2_act, 'YData', y2_act);
        set(A_j4, 'XData', Px, 'YData', Py);

        
        x_punto = [x_punto, Px];
        y_punto = [y_punto, Py];
        set(linea_union,'XData', x_punto, 'YData', y_punto);

        
        drawnow;
        pause(0.1);
    end
    
    PosActualX = Px; 
    PosActualY = Py;
    pause(0.5);
end
end