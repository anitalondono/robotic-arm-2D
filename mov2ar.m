function mov2ar(L1, L2, name, config)
% mov2ar: This function animates a 2DoF 2D robotic arm to draw a sequence of
% letters using inverse kinematics.

% The robot moves in two phases:
%   1. "Flight" motion: moves from current position to the start of a letter
%   2. Drawing motion: follows the points of the letter
%
% Inputs:
%   L1, L2  - Link lengths
%   name  - Cell array containing letter point matrices {S, O, F, I}
%   config  - Elbow configuration:
%              1  = elbow down
%             -1  = elbow up

% Base position
x0=0;
y0=0;

% Initial joint angles (degrees)
theta1_ini=45;
theta2_ini=35;

% Initial forward kinematics
x1_ini = L1 * cosd(theta1_ini);
y1_ini = L1 * sind(theta1_ini);
x2_ini = x1_ini + L2 * cosd(theta1_ini + theta2_ini);
y2_ini = y1_ini + L2 * sind(theta1_ini + theta2_ini);

% Current end-effector position
PosActualX = x2_ini;
PosActualY = y2_ini;

% Plot joints
A_j1 = plot(x0, y0, 'go', 'MarkerSize', 10, 'MarkerFaceColor', 'y')
A_j2 = plot(x1_ini, y1_ini,'go', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
A_j3 = plot(x2_ini, y2_ini,'go', 'MarkerSize', 10, 'MarkerFaceColor', 'b'); %ESTE ES EL EFECTOR 


brazo1 = line([0 x1_ini], [0 y1_ini], 'Color', 'r', 'LineWidth', 3);
brazo2 = line([x1_ini x2_ini], [y1_ini y2_ini], 'Color', 'b', 'LineWidth', 3);



%Loop through letters
for L = 1:length(name)

    letraActual = name{L}; 
    P_objetivo = letraActual(1, :); 

    pasos_vuelo = 15;
    caminoX = linspace(PosActualX, P_objetivo(1), pasos_vuelo);
    caminoY = linspace(PosActualY, P_objetivo(2), pasos_vuelo);

    for v = 1:pasos_vuelo
        Vx = caminoX(v);
        Vy = caminoY(v);
        
        % Select elbow configuration depending on quadrant
        if Vx >= 0
            configuration = -1 * config;  
        else
            configuration = 1 * config; 
        end

        % Inverse kinematics
        arg_v = (Vx^2 + Vy^2 - L1^2 - L2^2) / (2 * L1 * L2);
        th2_v = configuration * acosd(max(min(arg_v, 1), -1)); 
        
        num1_v = (Vy*(L1 + L2*cosd(th2_v))) - (Vx*L2*sind(th2_v));
        den1_v = (Vx*(L1 + L2*cosd(th2_v))) + (Vy*L2*sind(th2_v));
        th1_v = atan2d(num1_v, den1_v);
        
        % Forward kinematics
        x1_v = L1*cosd(th1_v);
        y1_v = L1*sind(th1_v);
        
        % Update plot
        set(brazo1, 'XData', [0 x1_v], 'YData', [0 y1_v]);
        set(brazo2, 'XData', [x1_v Vx], 'YData', [y1_v Vy]);
        set(A_j2, 'XData', x1_v, 'YData', y1_v);
        set(A_j3, 'XData', Vx, 'YData', Vy);
        
        drawnow;
        pause(0.03); 
    end

    % Draw Letter
    linea_union= plot(nan, nan, 'm', 'LineWidth', 2);
    x_punto = []; y_punto= [];

    
    for i = 1:size(letraActual, 1)
        Px = letraActual(i, 1);
        Py = letraActual(i, 2);
        
        % Elbow configuration
        if Px >= 0
            configuration = -1 * config ;  
        else
            configuration = 1 * config; 
        end

        % Inverse kinematics
        cos_theta2 = (Px^2 + Py^2 - L1^2 - L2^2) / (2 * L1 * L2);
        cos_theta2 = max(min(cos_theta2, 1), -1); 
        theta2 = configuration * acosd(cos_theta2); 

        
        theta1 = atan2d(Py, Px) - atan2d(L2*sind(theta2), L1 + L2*cosd(theta2));
        
        % Forward kinematics
        x1_act = L1*cosd(theta1);
        y1_act = L1*sind(theta1);

        % Update robot
        set(brazo1, 'XData', [0 x1_act], 'YData', [0 y1_act]);
        set(brazo2, 'XData', [x1_act Px], 'YData', [y1_act Py]);
        set(A_j2, 'XData', x1_act, 'YData', y1_act);
        set(A_j3, 'XData', Px, 'YData', Py);

        % Draw trajectory
        x_punto = [x_punto, Px];
        y_punto = [y_punto, Py];
        set(linea_union,'XData', x_punto, 'YData', y_punto);

        drawnow;
        pause(0.1);
    end
    % Update current position
    PosActualX = Px; 
    PosActualY = Py;
    pause(0.5);
end

end