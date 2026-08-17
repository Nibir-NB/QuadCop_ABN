%% ================================================================
%          LQI QUADROTOR - WIND DISTURBANCE REJECTION
% ================================================================
%
% Objective:
%
% 1. Drone starts at (0,0,0)
% 2. No wind before t = 2 seconds
% 3. Wind disturbance is applied at t = 2 seconds
% 4. Drone moves away from origin
% 5. LQI controller rejects the disturbance
% 6. Drone returns to the original position (0,0,0)
%
% Controller:
%
%       u = -K*x - Ki*z
%
% where:
%
%       z_dot = position_error
%
% ================================================================


clc;
clear;
close all;


%% ================================================================
% 1. QUADROTOR PARAMETERS
% ================================================================

m = 1.0;
g = 9.81;

Ix = 0.01;
Iy = 0.01;
Iz = 0.02;


%% ================================================================
% 2. STATE DEFINITIONS
% ================================================================

% x =
%
% [phi theta psi p q r u v w X Y Z]'

n = 12;


%% ================================================================
% 3. A MATRIX
% ================================================================

A = zeros(12,12);


% Angular kinematics

A(1,4) = 1;
A(2,5) = 1;
A(3,6) = 1;


% Translational dynamics

A(7,2) = -g;
A(8,1) =  g;


% Position dynamics

A(10,7) = 1;
A(11,8) = 1;
A(12,9) = 1;


%% ================================================================
% 4. B MATRIX
% ================================================================

B = zeros(12,4);


% Roll torque

B(4,1) = 1/Ix;


% Pitch torque

B(5,2) = 1/Iy;


% Yaw torque

B(6,3) = 1/Iz;


% Thrust deviation from hover

B(9,4) = -1/m;


%% ================================================================
% 5. DISTURBANCE MATRIX
% ================================================================

D = zeros(12,6);


% Wind forces

D(7,1) = 1/m;
D(8,2) = 1/m;
D(9,3) = 1/m;


% Wind torques

D(4,4) = 1/Ix;
D(5,5) = 1/Iy;
D(6,6) = 1/Iz;


%% ================================================================
% 6. POSITION OUTPUT MATRIX
% ================================================================
%
% We want integral control on:
%
% X
% Y
% Z
%
% Therefore:
%
% Cpos*x =
%
% [X Y Z]'
%
% ================================================================

Cpos = zeros(3,12);

Cpos(1,10) = 1;
Cpos(2,11) = 1;
Cpos(3,12) = 1;


%% ================================================================
% 7. LQI Q MATRIX
% ================================================================
%
% Original 12 states
% +
% 3 integral states
%
% Total = 15 states
%
% ================================================================

Qx = zeros(12,12);


% ------------------------------------------------
% Attitude
% ------------------------------------------------

Qx(1,1) = 100;
Qx(2,2) = 100;
Qx(3,3) = 50;


% ------------------------------------------------
% Angular velocities
% ------------------------------------------------

Qx(4,4) = 10;
Qx(5,5) = 10;
Qx(6,6) = 10;


% ------------------------------------------------
% Linear velocities
% ------------------------------------------------

Qx(7,7) = 10;
Qx(8,8) = 10;
Qx(9,9) = 20;


% ------------------------------------------------
% Position
% ------------------------------------------------

Qx(10,10) = 100;
Qx(11,11) = 100;
Qx(12,12) = 150;


%% ================================================================
% 8. INTEGRAL STATE WEIGHTS
% ================================================================
%
% These determine how strongly the controller eliminates
% position error.
%
% ================================================================

Qi = diag([500 500 700]);


%% ================================================================
% 9. AUGMENTED SYSTEM
% ================================================================
%
% Integral states:
%
% z_dot = -Cpos*x
%
% because desired position = 0.
%
%
% Augmented state:
%
% X_aug = [x
%          z]
%
% ================================================================

A_aug = [A             zeros(12,3);
         -Cpos         zeros(3,3)];


B_aug = [B;
         zeros(3,4)];


%% ================================================================
% 10. AUGMENTED Q MATRIX
% ================================================================

Q_aug = blkdiag(Qx,Qi);


%% ================================================================
% 11. R MATRIX
% ================================================================

R = diag([10 10 10 10]);


%% ================================================================
% 12. CHECK CONTROLLABILITY
% ================================================================

Co_aug = ctrb(A_aug,B_aug);

rank_Co_aug = rank(Co_aug);


disp(' ');
disp('================================================');
disp('        AUGMENTED CONTROLLABILITY');
disp('================================================');

fprintf('Augmented states = %d\n',size(A_aug,1));

fprintf('Controllability rank = %d\n',rank_Co_aug);


if rank_Co_aug == 15

    disp('Augmented system is FULLY CONTROLLABLE.');

else

    disp('WARNING: Augmented system is NOT fully controllable.');

end


%% ================================================================
% 13. CALCULATE LQI CONTROLLER
% ================================================================

[K_aug,S,e] = lqr( ...
    A_aug,...
    B_aug,...
    Q_aug,...
    R);


%% ================================================================
% 14. SEPARATE K AND Ki
% ================================================================

K = K_aug(:,1:12);

Ki = K_aug(:,13:15);


disp(' ');
disp('================================================');
disp('                 STATE GAIN K');
disp('================================================');

disp(K);


disp(' ');
disp('================================================');
disp('              INTEGRAL GAIN Ki');
disp('================================================');

disp(Ki);


%% ================================================================
% 15. CLOSED LOOP AUGMENTED SYSTEM
% ================================================================

Acl_aug = A_aug - B_aug*K_aug;

closed_loop_poles = eig(Acl_aug);


disp(' ');
disp('================================================');
disp('          CLOSED LOOP EIGENVALUES');
disp('================================================');

disp(closed_loop_poles);


max_real_part = max(real(closed_loop_poles));


fprintf('\nMaximum real part = %.6f\n',max_real_part);


if max_real_part < 0

    disp('LQI CLOSED LOOP IS ASYMPTOTICALLY STABLE.');

else

    disp('WARNING: LQI CLOSED LOOP IS NOT STABLE.');

end


%% ================================================================
% 16. INITIAL CONDITIONS
% ================================================================

x0 = zeros(12,1);

z0 = zeros(3,1);


% Complete augmented state

X0 = [x0;
      z0];


%% ================================================================
% 17. WIND PARAMETERS
% ================================================================

wind_start_time = 2.0;


% Wind force

wind_force_x = 2.0;
wind_force_y = 1.0;
wind_force_z = 0.0;


% Wind torque

wind_torque_x = 0.05;
wind_torque_y = 0.04;
wind_torque_z = 0.02;


%% ================================================================
% 18. WIND VECTOR
% ================================================================

wind_vector = [ ...
    wind_force_x;
    wind_force_y;
    wind_force_z;
    wind_torque_x;
    wind_torque_y;
    wind_torque_z];


%% ================================================================
% 19. DISTURBANCE FUNCTION
% ================================================================

disturbance_function = @(t) ...
    (t >= wind_start_time) * wind_vector;


%% ================================================================
% 20. SIMULATION TIME
% ================================================================

t_start = 0;

t_end = 20;

tspan = [t_start t_end];


%% ================================================================
% 21. LQI CLOSED LOOP DYNAMICS
% ================================================================
%
% X_aug =
%
% [x
%  z]
%
%
% Controller:
%
% u = -K*x - Ki*z
%
% ================================================================

lqi_dynamics = @(t,X) ...
    [ ...
    A*X(1:12) ...
    + B*(-K*X(1:12)-Ki*X(13:15)) ...
    + D*disturbance_function(t);

    -Cpos*X(1:12)
    ];


%% ================================================================
% 22. RUN SIMULATION
% ================================================================

[t,X] = ode45( ...
    lqi_dynamics,...
    tspan,...
    X0);


%% ================================================================
% 23. EXTRACT STATES
% ================================================================

x = X(:,1:12);

integral_states = X(:,13:15);


%% ================================================================
% 24. CALCULATE CONTROL INPUTS
% ================================================================

u_control = zeros(length(t),4);


for k = 1:length(t)

    x_current = x(k,:)';

    z_current = integral_states(k,:)';


    % LQI controller

    u_control(k,:) = ...
        (-K*x_current - Ki*z_current)';

end


%% ================================================================
% 25. ACTUAL THRUST
% ================================================================
%
% Important:
%
% The LQR controller calculates thrust deviation from hover.
%
% Actual thrust:
%
%       T = mg + delta_T
%
% ================================================================

actual_thrust = m*g + u_control(:,4);


%% ================================================================
% 26. DISPLAY FINAL POSITION
% ================================================================

disp(' ');
disp('================================================');
disp('            FINAL POSITION');
disp('================================================');

fprintf('Final X = %.8f m\n',x(end,10));
fprintf('Final Y = %.8f m\n',x(end,11));
fprintf('Final Z = %.8f m\n',x(end,12));


fprintf('\nFinal position error:\n');

fprintf('X error = %.8f m\n',-x(end,10));
fprintf('Y error = %.8f m\n',-x(end,11));
fprintf('Z error = %.8f m\n',-x(end,12));


%% ================================================================
% 27. MAXIMUM POSITION DEVIATION
% ================================================================

max_X_deviation = max(abs(x(:,10)));

max_Y_deviation = max(abs(x(:,11)));

max_Z_deviation = max(abs(x(:,12)));


disp(' ');
disp('================================================');
disp('       MAXIMUM POSITION DEVIATION');
disp('================================================');

fprintf('Maximum |X| = %.6f m\n',max_X_deviation);
fprintf('Maximum |Y| = %.6f m\n',max_Y_deviation);
fprintf('Maximum |Z| = %.6f m\n',max_Z_deviation);


%% ================================================================
% 28. ATTITUDE RESPONSE
% ================================================================

figure( ...
    'Name','LQI Attitude Response',...
    'NumberTitle','off',...
    'Color','w');


plot(t,rad2deg(x(:,1)),'LineWidth',1.5);

hold on;

plot(t,rad2deg(x(:,2)),'LineWidth',1.5);

plot(t,rad2deg(x(:,3)),'LineWidth',1.5);

xline(wind_start_time,'--','LineWidth',1.5);

yline(0,'--','LineWidth',1);


grid on;

xlabel('Time (s)');
ylabel('Angle (degrees)');

title('LQI Attitude Response to Wind');

legend( ...
    'Roll',...
    'Pitch',...
    'Yaw',...
    'Wind starts',...
    'Equilibrium',...
    'Location','best');


%% ================================================================
% 29. POSITION RESPONSE
% ================================================================

figure( ...
    'Name','LQI Position Response',...
    'NumberTitle','off',...
    'Color','w');


plot(t,x(:,10),'LineWidth',1.5);

hold on;

plot(t,x(:,11),'LineWidth',1.5);

plot(t,x(:,12),'LineWidth',1.5);

xline(wind_start_time,'--','LineWidth',1.5);

yline(0,'--','LineWidth',1);


grid on;

xlabel('Time (s)');
ylabel('Position (m)');

title('LQI Position Recovery After Wind Disturbance');

legend( ...
    'X position',...
    'Y position',...
    'Z position',...
    'Wind starts',...
    'Original position',...
    'Location','best');


%% ================================================================
% 30. POSITION ERROR
% ================================================================

figure( ...
    'Name','Position Error',...
    'NumberTitle','off',...
    'Color','w');


plot(t,-x(:,10),'LineWidth',1.5);

hold on;

plot(t,-x(:,11),'LineWidth',1.5);

plot(t,-x(:,12),'LineWidth',1.5);

xline(wind_start_time,'--','LineWidth',1.5);

yline(0,'--','LineWidth',1);


grid on;

xlabel('Time (s)');
ylabel('Position Error (m)');

title('Position Error Under Wind Disturbance');

legend( ...
    'X error',...
    'Y error',...
    'Z error',...
    'Wind starts',...
    'Zero error',...
    'Location','best');


%% ================================================================
% 31. ANGULAR VELOCITY
% ================================================================

figure( ...
    'Name','Angular Velocity',...
    'NumberTitle','off',...
    'Color','w');


plot(t,x(:,4),'LineWidth',1.5);

hold on;

plot(t,x(:,5),'LineWidth',1.5);

plot(t,x(:,6),'LineWidth',1.5);

xline(wind_start_time,'--','LineWidth',1.5);

yline(0,'--','LineWidth',1);


grid on;

xlabel('Time (s)');
ylabel('Angular velocity (rad/s)');

title('Angular Velocity Response');

legend( ...
    'p',...
    'q',...
    'r',...
    'Wind starts',...
    'Equilibrium',...
    'Location','best');


%% ================================================================
% 32. LINEAR VELOCITY
% ================================================================

figure( ...
    'Name','Linear Velocity',...
    'NumberTitle','off',...
    'Color','w');


plot(t,x(:,7),'LineWidth',1.5);

hold on;

plot(t,x(:,8),'LineWidth',1.5);

plot(t,x(:,9),'LineWidth',1.5);

xline(wind_start_time,'--','LineWidth',1.5);

yline(0,'--','LineWidth',1);


grid on;

xlabel('Time (s)');
ylabel('Velocity (m/s)');

title('Linear Velocity Response');

legend( ...
    'u',...
    'v',...
    'w',...
    'Wind starts',...
    'Equilibrium',...
    'Location','best');


%% ================================================================
% 33. CONTROL INPUTS
% ================================================================

figure( ...
    'Name','LQI Control Inputs',...
    'NumberTitle','off',...
    'Color','w');


plot(t,u_control(:,1),'LineWidth',1.5);

hold on;

plot(t,u_control(:,2),'LineWidth',1.5);

plot(t,u_control(:,3),'LineWidth',1.5);

plot(t,actual_thrust,'LineWidth',1.5);

xline(wind_start_time,'--','LineWidth',1.5);


grid on;

xlabel('Time (s)');
ylabel('Control input');

title('LQI Control Effort');

legend( ...
    '\tau_x',...
    '\tau_y',...
    '\tau_z',...
    'Actual thrust',...
    'Wind starts',...
    'Location','best');


%% ================================================================
% 34. INTEGRAL STATES
% ================================================================

figure( ...
    'Name','Integral States',...
    'NumberTitle','off',...
    'Color','w');


plot(t,integral_states(:,1),'LineWidth',1.5);

hold on;

plot(t,integral_states(:,2),'LineWidth',1.5);

plot(t,integral_states(:,3),'LineWidth',1.5);

xline(wind_start_time,'--','LineWidth',1.5);


grid on;

xlabel('Time (s)');
ylabel('Integral state');

title('Position Error Integral States');

legend( ...
    'Integral X',...
    'Integral Y',...
    'Integral Z',...
    'Wind starts',...
    'Location','best');


%% ================================================================
% 35. 3D TRAJECTORY
% ================================================================

figure( ...
    'Name','3D Trajectory',...
    'NumberTitle','off',...
    'Color','w');


plot3( ...
    x(:,10),...
    x(:,11),...
    x(:,12),...
    'LineWidth',1.5);


hold on;


% Original position

plot3( ...
    0,0,0,...
    'kx',...
    'MarkerSize',14,...
    'LineWidth',3);


% Wind-start point

[~,wind_index] = min(abs(t-wind_start_time));


plot3( ...
    x(wind_index,10),...
    x(wind_index,11),...
    x(wind_index,12),...
    'ko',...
    'MarkerSize',8,...
    'LineWidth',2);


grid on;

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('3D Quadrotor Trajectory Under Wind');

legend( ...
    'Trajectory',...
    'Original position',...
    'Wind starts',...
    'Location','best');

view(3);


%% ================================================================
% 36. XY TRAJECTORY
% ================================================================

figure( ...
    'Name','XY Trajectory',...
    'NumberTitle','off',...
    'Color','w');


plot( ...
    x(:,10),...
    x(:,11),...
    'LineWidth',1.5);


hold on;


plot( ...
    0,0,...
    'kx',...
    'MarkerSize',14,...
    'LineWidth',3);


plot( ...
    x(wind_index,10),...
    x(wind_index,11),...
    'ko',...
    'MarkerSize',8,...
    'LineWidth',2);


grid on;

xlabel('X Position (m)');
ylabel('Y Position (m)');

title('X-Y Trajectory and Recovery');

legend( ...
    'Trajectory',...
    'Original position',...
    'Wind starts',...
    'Location','best');

axis equal;


%% ================================================================
% 37. FINAL STABILITY SUMMARY
% ================================================================

disp(' ');
disp('================================================');
disp('          LQI WIND TEST COMPLETED');
disp('================================================');


fprintf('\nWind starts at %.2f seconds.\n',...
    wind_start_time);


fprintf('\nMaximum position deviation:\n');

fprintf('X = %.6f m\n',max_X_deviation);

fprintf('Y = %.6f m\n',max_Y_deviation);

fprintf('Z = %.6f m\n',max_Z_deviation);


fprintf('\nFinal position:\n');

fprintf('X = %.8f m\n',x(end,10));

fprintf('Y = %.8f m\n',x(end,11));

fprintf('Z = %.8f m\n',x(end,12));


fprintf('\nFinal attitude:\n');

fprintf('Roll  = %.8f deg\n',rad2deg(x(end,1)));

fprintf('Pitch = %.8f deg\n',rad2deg(x(end,2)));

fprintf('Yaw   = %.8f deg\n',rad2deg(x(end,3)));


fprintf('\nFinal position error magnitude = %.10f m\n',...
    norm(x(end,10:12)));


disp(' ');
disp('================================================');
disp('               SIMULATION FINISHED');
disp('================================================');





%% ================================================================
% 37. 2D QUADROTOR ANIMATION - WIND DISTURBANCE
% ================================================================
%
% The animation shows:
%
%   - Original position
%   - Drone trajectory
%   - Wind-start position
%   - Current quadrotor position
%   - Quadrotor orientation
%   - Current X, Y, Z
%   - Current roll and pitch
%   - Wind status
%
% ================================================================


figure( ...
    'Name','2D LQI Quadrotor Wind Disturbance Animation',...
    'NumberTitle','off',...
    'Color','w');


%% ================================================================
% 37.1 POSITION DATA
% ================================================================

Xpos = x(:,10);

Ypos = x(:,11);

Zpos = x(:,12);


%% ================================================================
% 37.2 FIND WIND START POSITION
% ================================================================

[~,wind_index] = min(abs(t-wind_start_time));


wind_X = Xpos(wind_index);

wind_Y = Ypos(wind_index);


%% ================================================================
% 37.3 ANIMATION LIMITS
% ================================================================

% Include the original position and complete trajectory

all_X = [Xpos; 0];

all_Y = [Ypos; 0];


margin = 0.5;


xmin = min(all_X) - margin;
xmax = max(all_X) + margin;

ymin = min(all_Y) - margin;
ymax = max(all_Y) + margin;


% Prevent very small viewing area

if (xmax-xmin) < 2

    xmin = xmin - 1;
    xmax = xmax + 1;

end


if (ymax-ymin) < 2

    ymin = ymin - 1;
    ymax = ymax + 1;

end


%% ================================================================
% 37.4 CREATE AXES
% ================================================================

ax = axes;

hold(ax,'on');

grid(ax,'on');

axis(ax,'equal');

axis(ax,[xmin xmax ymin ymax]);


xlabel('X Position (m)');

ylabel('Y Position (m)');

title('2D LQI Quadrotor Wind Disturbance');


%% ================================================================
% 37.5 ORIGINAL POSITION
% ================================================================

original_position = plot( ...
    0,...
    0,...
    'kx',...
    'MarkerSize',16,...
    'LineWidth',3);


%% ================================================================
% 37.6 WIND START POSITION
% ================================================================

wind_position = plot( ...
    NaN,...
    NaN,...
    'ko',...
    'MarkerSize',9,...
    'LineWidth',2);


%% ================================================================
% 37.7 TRAJECTORY
% ================================================================

trajectory = plot( ...
    NaN,...
    NaN,...
    'LineWidth',1.5);


%% ================================================================
% 37.8 QUADROTOR PARAMETERS
% ================================================================

arm_length = 0.4;


%% ================================================================
% 37.9 QUADROTOR ARMS
% ================================================================

arm1 = plot( ...
    NaN,...
    NaN,...
    'LineWidth',4);


arm2 = plot( ...
    NaN,...
    NaN,...
    'LineWidth',4);


%% ================================================================
% 37.10 MOTOR LOCATIONS
% ================================================================

motor1 = plot( ...
    NaN,...
    NaN,...
    'o',...
    'MarkerSize',9,...
    'LineWidth',2);


motor2 = plot( ...
    NaN,...
    NaN,...
    'o',...
    'MarkerSize',9,...
    'LineWidth',2);


motor3 = plot( ...
    NaN,...
    NaN,...
    'o',...
    'MarkerSize',9,...
    'LineWidth',2);


motor4 = plot( ...
    NaN,...
    NaN,...
    'o',...
    'MarkerSize',9,...
    'LineWidth',2);


%% ================================================================
% 37.11 DRONE CENTER
% ================================================================

center = plot( ...
    NaN,...
    NaN,...
    'o',...
    'MarkerSize',8,...
    'LineWidth',2);


%% ================================================================
% 37.12 INFORMATION TEXT
% ================================================================

info_text = text( ...
    xmin + 0.04*(xmax-xmin),...
    ymax - 0.04*(ymax-ymin),...
    '',...
    'FontSize',10,...
    'VerticalAlignment','top');


%% ================================================================
% 37.13 WIND ARROW
% ================================================================
%
% The arrow indicates the direction of the applied horizontal wind.
%
% ================================================================

wind_arrow_length = 0.7;


if abs(wind_force_x) > 0 || abs(wind_force_y) > 0

    wind_magnitude = sqrt( ...
        wind_force_x^2 + wind_force_y^2);


    wind_dx = wind_arrow_length * ...
        wind_force_x / wind_magnitude;


    wind_dy = wind_arrow_length * ...
        wind_force_y / wind_magnitude;

else

    wind_dx = 0;
    wind_dy = 0;

end


wind_arrow = quiver( ...
    0,...
    0,...
    0,...
    0,...
    0,...
    'LineWidth',2,...
    'MaxHeadSize',0.5,...
    'Visible','off');


wind_label = text( ...
    0,...
    0,...
    'WIND',...
    'FontSize',10,...
    'FontWeight','bold',...
    'HorizontalAlignment','center',...
    'Visible','off');


%% ================================================================
% 37.14 ANIMATION LOOP
% ================================================================

for k = 1:length(t)


    %% ------------------------------------------------------------
    % Current state
    % -------------------------------------------------------------

    Xc = x(k,10);

    Yc = x(k,11);

    Zc = x(k,12);


    phi = x(k,1);

    theta = x(k,2);

    psi = x(k,3);


    %% ------------------------------------------------------------
    % Quadrotor orientation
    % -------------------------------------------------------------
    %
    % For the 2D animation we use yaw angle psi to rotate the
    % X-Y quadrotor frame.
    %
    % -------------------------------------------------------------

    dx1 = arm_length*cos(psi);

    dy1 = arm_length*sin(psi);


    dx2 = arm_length*cos(psi + pi/2);

    dy2 = arm_length*sin(psi + pi/2);


    %% ------------------------------------------------------------
    % Arm 1
    % -------------------------------------------------------------

    x1_start = Xc - dx1;

    y1_start = Yc - dy1;

    x1_end = Xc + dx1;

    y1_end = Yc + dy1;


    %% ------------------------------------------------------------
    % Arm 2
    % -------------------------------------------------------------

    x2_start = Xc - dx2;

    y2_start = Yc - dy2;

    x2_end = Xc + dx2;

    y2_end = Yc + dy2;


    %% ------------------------------------------------------------
    % Update arm 1
    % -------------------------------------------------------------

    set(arm1,...
        'XData',[x1_start x1_end],...
        'YData',[y1_start y1_end]);


    %% ------------------------------------------------------------
    % Update arm 2
    % -------------------------------------------------------------

    set(arm2,...
        'XData',[x2_start x2_end],...
        'YData',[y2_start y2_end]);


    %% ------------------------------------------------------------
    % Update motors
    % -------------------------------------------------------------

    set(motor1,...
        'XData',x1_start,...
        'YData',y1_start);


    set(motor2,...
        'XData',x1_end,...
        'YData',y1_end);


    set(motor3,...
        'XData',x2_start,...
        'YData',y2_start);


    set(motor4,...
        'XData',x2_end,...
        'YData',y2_end);


    %% ------------------------------------------------------------
    % Update drone center
    % -------------------------------------------------------------

    set(center,...
        'XData',Xc,...
        'YData',Yc);


    %% ------------------------------------------------------------
    % Update trajectory
    % -------------------------------------------------------------

    set(trajectory,...
        'XData',Xpos(1:k),...
        'YData',Ypos(1:k));


    %% ------------------------------------------------------------
    % Wind status
    % -------------------------------------------------------------

    if t(k) < wind_start_time

        wind_status = 'NO WIND';

        set(wind_arrow,...
            'Visible','off');

        set(wind_label,...
            'Visible','off');

        set(wind_position,...
            'XData',NaN,...
            'YData',NaN);

    else

        wind_status = 'WIND ACTIVE';

        set(wind_arrow,...
            'XData',Xc - wind_dx,...
            'YData',Yc - wind_dy,...
            'UData',wind_dx,...
            'VData',wind_dy,...
            'Visible','on');


        set(wind_label,...
            'Position',[ ...
                Xc - wind_dx/2,...
                Yc - wind_dy/2 + 0.15],...
            'Visible','on');


        set(wind_position,...
            'XData',wind_X,...
            'YData',wind_Y);

    end


    %% ------------------------------------------------------------
    % Position error
    % -------------------------------------------------------------

    position_error = sqrt( ...
        Xc^2 + ...
        Yc^2 + ...
        Zc^2);


    %% ------------------------------------------------------------
    % Update information text
    % -------------------------------------------------------------

    info_text.String = sprintf( ...
        ['Time: %.2f s\n' ...
         'X: %.3f m\n' ...
         'Y: %.3f m\n' ...
         'Z: %.3f m\n' ...
         'Roll: %.2f deg\n' ...
         'Pitch: %.2f deg\n' ...
         'Yaw: %.2f deg\n' ...
         'Position error: %.4f m\n' ...
         'Wind: %s'],...
         t(k),...
         Xc,...
         Yc,...
         Zc,...
         rad2deg(phi),...
         rad2deg(theta),...
         rad2deg(psi),...
         position_error,...
         wind_status);


    %% ------------------------------------------------------------
    % Update title
    % -------------------------------------------------------------

    if t(k) < wind_start_time

        title(sprintf( ...
            '2D LQI Quadrotor | Stable Before Wind | t = %.2f s',...
            t(k)));

    else

        title(sprintf( ...
            '2D LQI Quadrotor | Wind Disturbance | t = %.2f s',...
            t(k)));

    end


    %% ------------------------------------------------------------
    % Refresh animation
    % -------------------------------------------------------------

    drawnow;


    %% ------------------------------------------------------------
    % Animation speed
    % -------------------------------------------------------------

    pause(0.01);

end


%% ================================================================
% 38. ANIMATION COMPLETED
% ================================================================

disp(' ');
disp('================================================');
disp('       2D ANIMATION COMPLETED');
disp('================================================');

fprintf('Original position: (0, 0, 0) m\n');

fprintf('Final position: (%.6f, %.6f, %.6f) m\n',...
    x(end,10),...
    x(end,11),...
    x(end,12));

fprintf('Final position error = %.8f m\n',...
    norm(x(end,10:12)));




%% ================================================================
% 39. 3D QUADROTOR ANIMATION - PHYSICAL ORIENTATION CONVENTION
% ================================================================
%
% IMPORTANT:
%
% The mathematical model uses:
%
%     u_dot = -g*theta
%     v_dot =  g*phi
%
% and:
%
%     B(9,4) = -1/m
%
% Therefore the controller/model convention and the visual
% quadrotor convention are not identical.
%
% For visualization we use:
%
%     roll_display  = -roll_model
%     pitch_display = -pitch_model
%     yaw_display   =  yaw_model
%
% This makes the animation visually represent the corrective
% tilt of the quadrotor.
%
% The displayed thrust vector is kept consistent with this
% visualization convention.
%
% Wind force  --> disturbance direction
% Thrust      --> controller corrective direction
%
% ================================================================


figure( ...
    'Name','3D LQI Quadrotor - Physical Wind Response',...
    'NumberTitle','off',...
    'Color','w');


%% ================================================================
% 39.1 POSITION DATA
% ================================================================

Xpos = x(:,10);
Ypos = x(:,11);
Zpos = x(:,12);


%% ================================================================
% 39.2 WIND START INDEX
% ================================================================

[~,wind_index] = min(abs(t-wind_start_time));


wind_X = Xpos(wind_index);
wind_Y = Ypos(wind_index);
wind_Z = Zpos(wind_index);


%% ================================================================
% 39.3 ANIMATION LIMITS
% ================================================================

all_X = [Xpos;0];
all_Y = [Ypos;0];
all_Z = [Zpos;0];


margin = 1.0;


xmin = min(all_X) - margin;
xmax = max(all_X) + margin;

ymin = min(all_Y) - margin;
ymax = max(all_Y) + margin;

zmin = min(all_Z) - margin;
zmax = max(all_Z) + margin;


if xmax-xmin < 2

    xmin = xmin - 1;
    xmax = xmax + 1;

end


if ymax-ymin < 2

    ymin = ymin - 1;
    ymax = ymax + 1;

end


if zmax-zmin < 2

    zmin = zmin - 1;
    zmax = zmax + 1;

end


%% ================================================================
% 39.4 CREATE 3D AXES
% ================================================================

ax = axes;

hold(ax,'on');

grid(ax,'on');

axis(ax,'equal');

axis(ax,[xmin xmax ymin ymax zmin zmax]);


xlabel('X Position (m)');
ylabel('Y Position (m)');
zlabel('Z Position (m)');


view(35,25);


title('3D LQI Quadrotor - Wind Disturbance Rejection');


%% ================================================================
% 39.5 ORIGINAL POSITION
% ================================================================

original_position = plot3( ...
    0,0,0,...
    'kx',...
    'MarkerSize',16,...
    'LineWidth',3);


%% ================================================================
% 39.6 WIND START POSITION
% ================================================================

wind_position = plot3( ...
    NaN,NaN,NaN,...
    'ko',...
    'MarkerSize',10,...
    'LineWidth',2);


%% ================================================================
% 39.7 TRAJECTORY
% ================================================================

trajectory = plot3( ...
    NaN,NaN,NaN,...
    'LineWidth',1.5);


%% ================================================================
% 39.8 QUADROTOR SIZE
% ================================================================

arm_length = 0.5;


%% ================================================================
% 39.9 QUADROTOR ARMS
% ================================================================

arm1 = plot3( ...
    NaN,NaN,NaN,...
    'LineWidth',5);


arm2 = plot3( ...
    NaN,NaN,NaN,...
    'LineWidth',5);


%% ================================================================
% 39.10 MOTOR LOCATIONS
% ================================================================

motor1 = plot3( ...
    NaN,NaN,NaN,...
    'o',...
    'MarkerSize',9,...
    'LineWidth',2);


motor2 = plot3( ...
    NaN,NaN,NaN,...
    'o',...
    'MarkerSize',9,...
    'LineWidth',2);


motor3 = plot3( ...
    NaN,NaN,NaN,...
    'o',...
    'MarkerSize',9,...
    'LineWidth',2);


motor4 = plot3( ...
    NaN,NaN,NaN,...
    'o',...
    'MarkerSize',9,...
    'LineWidth',2);


%% ================================================================
% 39.11 DRONE CENTER
% ================================================================

center = plot3( ...
    NaN,NaN,NaN,...
    'o',...
    'MarkerSize',8,...
    'LineWidth',2);


%% ================================================================
% 39.12 BODY AXES
% ================================================================

body_x_axis = plot3( ...
    NaN,NaN,NaN,...
    'LineWidth',2);


body_y_axis = plot3( ...
    NaN,NaN,NaN,...
    'LineWidth',2);


body_z_axis = plot3( ...
    NaN,NaN,NaN,...
    'LineWidth',2);


%% ================================================================
% 39.13 THRUST VECTOR
% ================================================================
%
% In this VISUALIZATION convention:
%
%     roll_display  = -roll_model
%     pitch_display = -pitch_model
%
% Therefore the displayed thrust direction is:
%
%     +body_Z_display
%
% This is intentionally different from the mathematical
% body-Z convention used internally by the model.
%
% ================================================================

thrust_arrow = quiver3( ...
    NaN,NaN,NaN,...
    NaN,NaN,NaN,...
    0,...
    'LineWidth',3,...
    'MaxHeadSize',0.6);


%% ================================================================
% 39.14 WIND FORCE VECTOR
% ================================================================

wind_arrow = quiver3( ...
    NaN,NaN,NaN,...
    NaN,NaN,NaN,...
    0,...
    'LineWidth',3,...
    'MaxHeadSize',0.6,...
    'Visible','off');


%% ================================================================
% 39.15 WIND TORQUE VECTOR
% ================================================================

wind_torque_arrow = quiver3( ...
    NaN,NaN,NaN,...
    NaN,NaN,NaN,...
    0,...
    'LineWidth',2,...
    'MaxHeadSize',0.5,...
    'Visible','off');


%% ================================================================
% 39.16 INFORMATION TEXT
% ================================================================

info_text = text( ...
    xmin + 0.03*(xmax-xmin),...
    ymax - 0.03*(ymax-ymin),...
    zmax,...
    '',...
    'FontSize',10,...
    'VerticalAlignment','top');


%% ================================================================
% 39.17 VISUALIZATION PARAMETERS
% ================================================================

axis_length = 0.7;

thrust_arrow_scale = 0.8;

wind_arrow_scale = 1.0;

torque_arrow_scale = 0.5;


%% ================================================================
% 39.18 ANIMATION SPEED
% ================================================================

animation_step = 3;


%% ================================================================
% 39.19 ANIMATION LOOP
% ================================================================

for k = 1:animation_step:length(t)


    %% ============================================================
    % CURRENT POSITION
    % =============================================================

    Xc = x(k,10);
    Yc = x(k,11);
    Zc = x(k,12);


    drone_position = [Xc;Yc;Zc];


    %% ============================================================
    % ORIGINAL MODEL ATTITUDE
    % =============================================================

    phi_model   = x(k,1);
    theta_model = x(k,2);
    psi_model   = x(k,3);


    %% ============================================================
    % DISPLAY ATTITUDE
    % ============================================================
    %
    % IMPORTANT CHANGE:
    %
    % Roll and pitch are reversed ONLY for visualization.
    %
    % =============================================================

    phi_display   = -phi_model;
    theta_display = -theta_model;
    psi_display   = psi_model;


    %% ============================================================
    % ROTATION MATRICES
    % =============================================================

    Rx = [ ...
        1 0 0;
        0 cos(phi_display) -sin(phi_display);
        0 sin(phi_display)  cos(phi_display)];


    Ry = [ ...
        cos(theta_display) 0 sin(theta_display);
        0 1 0;
        -sin(theta_display) 0 cos(theta_display)];


    Rz = [ ...
        cos(psi_display) -sin(psi_display) 0;
        sin(psi_display)  cos(psi_display) 0;
        0 0 1];


    %% ============================================================
    % BODY TO WORLD ROTATION
    % ============================================================

    Rot = Rz * Ry * Rx;


    %% ============================================================
    % BODY AXES
    % ============================================================

    body_X = Rot*[1;0;0];

    body_Y = Rot*[0;1;0];

    body_Z = Rot*[0;0;1];


    %% ============================================================
    % MOTOR POSITIONS
    % ============================================================

    motor1_body = [ arm_length; 0; 0 ];

    motor2_body = [-arm_length; 0; 0 ];

    motor3_body = [ 0; arm_length; 0 ];

    motor4_body = [ 0;-arm_length; 0 ];


    %% ============================================================
    % TRANSFORM MOTOR POSITIONS
    % ============================================================

    motor1_world = ...
        Rot*motor1_body + drone_position;


    motor2_world = ...
        Rot*motor2_body + drone_position;


    motor3_world = ...
        Rot*motor3_body + drone_position;


    motor4_world = ...
        Rot*motor4_body + drone_position;


    %% ============================================================
    % UPDATE ARM 1
    % ============================================================

    set(arm1,...
        'XData',[motor1_world(1) motor2_world(1)],...
        'YData',[motor1_world(2) motor2_world(2)],...
        'ZData',[motor1_world(3) motor2_world(3)]);


    %% ============================================================
    % UPDATE ARM 2
    % ============================================================

    set(arm2,...
        'XData',[motor3_world(1) motor4_world(1)],...
        'YData',[motor3_world(2) motor4_world(2)],...
        'ZData',[motor3_world(3) motor4_world(3)]);


    %% ============================================================
    % UPDATE MOTORS
    % ============================================================

    set(motor1,...
        'XData',motor1_world(1),...
        'YData',motor1_world(2),...
        'ZData',motor1_world(3));


    set(motor2,...
        'XData',motor2_world(1),...
        'YData',motor2_world(2),...
        'ZData',motor2_world(3));


    set(motor3,...
        'XData',motor3_world(1),...
        'YData',motor3_world(2),...
        'ZData',motor3_world(3));


    set(motor4,...
        'XData',motor4_world(1),...
        'YData',motor4_world(2),...
        'ZData',motor4_world(3));


    %% ============================================================
    % UPDATE CENTER
    % ============================================================

    set(center,...
        'XData',Xc,...
        'YData',Yc,...
        'ZData',Zc);


    %% ============================================================
    % UPDATE TRAJECTORY
    % ============================================================

    set(trajectory,...
        'XData',Xpos(1:k),...
        'YData',Ypos(1:k),...
        'ZData',Zpos(1:k));


    %% ============================================================
    % BODY X AXIS
    % ============================================================

    body_x_end = ...
        drone_position + axis_length*body_X;


    set(body_x_axis,...
        'XData',[Xc body_x_end(1)],...
        'YData',[Yc body_x_end(2)],...
        'ZData',[Zc body_x_end(3)]);


    %% ============================================================
    % BODY Y AXIS
    % ============================================================

    body_y_end = ...
        drone_position + axis_length*body_Y;


    set(body_y_axis,...
        'XData',[Xc body_y_end(1)],...
        'YData',[Yc body_y_end(2)],...
        'ZData',[Zc body_y_end(3)]);


    %% ============================================================
    % BODY Z AXIS
    % ============================================================

    body_z_end = ...
        drone_position + axis_length*body_Z;


    set(body_z_axis,...
        'XData',[Xc body_z_end(1)],...
        'YData',[Yc body_z_end(2)],...
        'ZData',[Zc body_z_end(3)]);


    %% ============================================================
    % ACTUAL THRUST
    % ============================================================

    T_current = actual_thrust(k);


    %% ============================================================
    % DISPLAY THRUST DIRECTION
    % ============================================================
    %
    % With the reversed visualization convention:
    %
    %       thrust = +body_Z
    %
    % ============================================================

    thrust_direction = body_Z;


    %% ============================================================
    % THRUST VISUAL MAGNITUDE
    % ============================================================

    thrust_visual_length = ...
        thrust_arrow_scale * ...
        abs(T_current)/(m*g);


    thrust_visual_length = ...
        min(thrust_visual_length,1.5);


    %% ============================================================
    % THRUST VECTOR
    % ============================================================

    thrust_vector = ...
        thrust_visual_length * thrust_direction;


    set(thrust_arrow,...
        'XData',Xc,...
        'YData',Yc,...
        'ZData',Zc,...
        'UData',thrust_vector(1),...
        'VData',thrust_vector(2),...
        'WData',thrust_vector(3),...
        'Visible','on');


    %% ============================================================
    % WIND
    % ============================================================

    if t(k) < wind_start_time


        wind_status = 'NO WIND';


        set(wind_arrow,...
            'Visible','off');


        set(wind_torque_arrow,...
            'Visible','off');


        set(wind_position,...
            'XData',NaN,...
            'YData',NaN,...
            'ZData',NaN);


    else


        wind_status = 'WIND ACTIVE';


        %% ========================================================
        % WIND FORCE VECTOR
        % ========================================================

        wind_force_vector = [ ...
            wind_force_x;
            wind_force_y;
            wind_force_z];


        wind_magnitude = norm(wind_force_vector);


        if wind_magnitude > 0

            wind_direction = ...
                wind_force_vector/wind_magnitude;

        else

            wind_direction = [0;0;0];

        end


        wind_visual_vector = ...
            wind_arrow_scale*wind_direction;


        %% ========================================================
        % DISPLAY WIND
        % ========================================================

        set(wind_arrow,...
            'XData',Xc,...
            'YData',Yc,...
            'ZData',Zc,...
            'UData',wind_visual_vector(1),...
            'VData',wind_visual_vector(2),...
            'WData',wind_visual_vector(3),...
            'Visible','on');


        %% ========================================================
        % WIND START POSITION
        % ========================================================

        set(wind_position,...
            'XData',wind_X,...
            'YData',wind_Y,...
            'ZData',wind_Z);


        %% ========================================================
        % WIND TORQUE
        % ========================================================

        torque_vector = [ ...
            wind_torque_x;
            wind_torque_y;
            wind_torque_z];


        torque_magnitude = norm(torque_vector);


        if torque_magnitude > 0

            torque_direction = ...
                torque_vector/torque_magnitude;

        else

            torque_direction = [0;0;0];

        end


        torque_visual_vector = ...
            torque_arrow_scale*torque_direction;


        set(wind_torque_arrow,...
            'XData',Xc,...
            'YData',Yc,...
            'ZData',Zc,...
            'UData',torque_visual_vector(1),...
            'VData',torque_visual_vector(2),...
            'WData',torque_visual_vector(3),...
            'Visible','on');

    end


    %% ============================================================
    % POSITION ERROR
    % ============================================================

    position_error = sqrt( ...
        Xc^2 + ...
        Yc^2 + ...
        Zc^2);


    %% ============================================================
    % DISPLAY ANGLES
    % ============================================================

    roll_display_deg = ...
        rad2deg(phi_display);


    pitch_display_deg = ...
        rad2deg(theta_display);


    yaw_display_deg = ...
        rad2deg(psi_display);


    %% ============================================================
    % INFORMATION TEXT
    % ============================================================

    info_text.String = sprintf( ...
        ['Time: %.2f s\n' ...
         'X: %.3f m\n' ...
         'Y: %.3f m\n' ...
         'Z: %.3f m\n' ...
         '\n' ...
         'Roll: %.2f deg\n' ...
         'Pitch: %.2f deg\n' ...
         'Yaw: %.2f deg\n' ...
         '\n' ...
         'Position error: %.4f m\n' ...
         'Thrust: %.3f N\n' ...
         '\n' ...
         'Wind: %s'],...
         t(k),...
         Xc,...
         Yc,...
         Zc,...
         roll_display_deg,...
         pitch_display_deg,...
         yaw_display_deg,...
         position_error,...
         T_current,...
         wind_status);


    %% ============================================================
    % TITLE
    % ============================================================

    if t(k) < wind_start_time

        title(sprintf( ...
            '3D LQI Quadrotor | Stable | t = %.2f s',...
            t(k)));

    else

        title(sprintf( ...
            '3D LQI Quadrotor | Wind Rejection | t = %.2f s',...
            t(k)));

    end


    %% ============================================================
    % REFRESH
    % ============================================================

    drawnow limitrate;


    %% ============================================================
    % ANIMATION SPEED
    % ============================================================

    pause(0.005);

end


%% ================================================================
% 40. 3D ANIMATION COMPLETED
% ================================================================

disp(' ');
disp('================================================');
disp('       3D ANIMATION COMPLETED');
disp('================================================');


fprintf('\nOriginal position:\n');

fprintf('X = 0.000000 m\n');
fprintf('Y = 0.000000 m\n');
fprintf('Z = 0.000000 m\n');


fprintf('\nFinal position:\n');

fprintf('X = %.6f m\n',x(end,10));

fprintf('Y = %.6f m\n',x(end,11));

fprintf('Z = %.6f m\n',x(end,12));


fprintf('\nFinal position error:\n');

fprintf('Error = %.8f m\n',...
    norm(x(end,10:12)));


fprintf('\nFinal displayed attitude:\n');

fprintf('Roll  = %.6f deg\n',...
    -rad2deg(x(end,1)));

fprintf('Pitch = %.6f deg\n',...
    -rad2deg(x(end,2)));

fprintf('Yaw   = %.6f deg\n',...
    rad2deg(x(end,3)));


disp(' ');
disp('================================================');