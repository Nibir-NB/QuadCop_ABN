%% ================================================================
%                    QUADROTOR LQR CONTROLLER
% ================================================================
%
% Linearized quadrotor model based on Section 2.7
%
% State vector:
%
% x = [phi theta psi p q r u v w X Y Z]'
%
% where:
%   phi   = roll angle
%   theta = pitch angle
%   psi   = yaw angle
%
%   p = roll angular velocity
%   q = pitch angular velocity
%   r = yaw angular velocity
%
%   u = x-direction velocity
%   v = y-direction velocity
%   w = z-direction velocity
%
%   X = x-position
%   Y = y-position
%   Z = z-position
%
%
% Control input:
%
% U = [tau_x tau_y tau_z f_t]'
%
% where:
%   tau_x = roll torque
%   tau_y = pitch torque
%   tau_z = yaw torque
%   f_t   = total thrust
%
%
% Linear model:
%
%       x_dot = A*x + B*u + D*d
%
% LQR controller:
%
%       u = -K*x
%
% Closed-loop system:
%
%       x_dot = (A-B*K)x
%
% ================================================================


clc;
clear;
close all;


%% ================================================================
% 1. QUADROTOR PARAMETERS
% ================================================================

m = 1.0;            % Mass [kg]
g = 9.81;           % Gravity [m/s^2]

Ix = 0.01;          % Moment of inertia about x-axis [kg.m^2]
Iy = 0.01;          % Moment of inertia about y-axis [kg.m^2]
Iz = 0.02;          % Moment of inertia about z-axis [kg.m^2]


%% ================================================================
% 2. STATE VECTOR
% ================================================================

% State order:
%
% 1  = phi
% 2  = theta
% 3  = psi
% 4  = p
% 5  = q
% 6  = r
% 7  = u
% 8  = v
% 9  = w
% 10 = X
% 11 = Y
% 12 = Z


n = 12;             % Number of states
m_input = 4;        % Number of control inputs


%% ================================================================
% 3. A MATRIX
% ================================================================
%
% From the state equations:
%
% phi_dot   = p
% theta_dot = q
% psi_dot   = r
%
% p_dot = tau_x / Ix
% q_dot = tau_y / Iy
% r_dot = tau_z / Iz
%
% u_dot = -g*theta
% v_dot =  g*phi
% w_dot = -f_t/m
%
% X_dot = u
% Y_dot = v
% Z_dot = w
%
% ================================================================

A = zeros(12,12);


% Angular kinematics

A(1,4) = 1;                 % phi_dot = p

A(2,5) = 1;                 % theta_dot = q

A(3,6) = 1;                 % psi_dot = r


% Translational dynamics

A(7,2) = -g;                % u_dot = -g*theta

A(8,1) =  g;                % v_dot =  g*phi


% Position kinematics

A(10,7) = 1;                % X_dot = u

A(11,8) = 1;                % Y_dot = v

A(12,9) = 1;                % Z_dot = w


%% ================================================================
% 4. B MATRIX
% ================================================================
%
% Input:
%
% U = [tau_x tau_y tau_z f_t]'
%
% From the state equations:
%
% p_dot = tau_x / Ix
% q_dot = tau_y / Iy
% r_dot = tau_z / Iz
% w_dot = -f_t / m
%
% Therefore:
%
% B(4,1) = 1/Ix
% B(5,2) = 1/Iy
% B(6,3) = 1/Iz
% B(9,4) = -1/m
%
% ================================================================

B = zeros(12,4);


% Roll torque

B(4,1) = 1/Ix;


% Pitch torque

B(5,2) = 1/Iy;


% Yaw torque

B(6,3) = 1/Iz;


% Total thrust

B(9,4) = -1/m;


%% ================================================================
% 5. D MATRIX
% ================================================================
%
% Disturbance vector:
%
% d = [f_wx f_wy f_wz tau_wx tau_wy tau_wz]'
%
% ================================================================

D = zeros(12,6);


% Wind forces

D(7,1) = 1/m;               % f_wx -> u_dot

D(8,2) = 1/m;               % f_wy -> v_dot

D(9,3) = 1/m;               % f_wz -> w_dot


% Wind torques

D(4,4) = 1/Ix;              % tau_wx -> p_dot

D(5,5) = 1/Iy;              % tau_wy -> q_dot

D(6,6) = 1/Iz;              % tau_wz -> r_dot


%% ================================================================
% 6. DISPLAY A, B AND D
% ================================================================

disp(' ');
disp('================================================');
disp('                 A MATRIX');
disp('================================================');

disp(A);


disp(' ');
disp('================================================');
disp('                 B MATRIX');
disp('================================================');

disp(B);


disp(' ');
disp('================================================');
disp('                 D MATRIX');
disp('================================================');

disp(D);


%% ================================================================
% 7. CHECK MATRIX DIMENSIONS
% ================================================================

disp(' ');
disp('================================================');
disp('             MATRIX DIMENSIONS');
disp('================================================');

fprintf('A = %d x %d\n',size(A,1),size(A,2));
fprintf('B = %d x %d\n',size(B,1),size(B,2));
fprintf('D = %d x %d\n',size(D,1),size(D,2));


%% ================================================================
% 8. CONTROLLABILITY CHECK
% ================================================================

Co = ctrb(A,B);

rank_Co = rank(Co);

disp(' ');
disp('================================================');
disp('             CONTROLLABILITY CHECK');
disp('================================================');

fprintf('Controllability matrix size = %d x %d\n', ...
    size(Co,1),size(Co,2));

fprintf('Rank of controllability matrix = %d\n',rank_Co);

fprintf('Number of states = %d\n',n);


if rank_Co == n

    disp(' ');
    disp('The system is FULLY CONTROLLABLE.');

else

    disp(' ');
    disp('WARNING: The system is NOT fully controllable.');

end


%% ================================================================
% 9. OPEN-LOOP EIGENVALUES
% ================================================================

open_loop_poles = eig(A);

disp(' ');
disp('================================================');
disp('             OPEN-LOOP EIGENVALUES');
disp('================================================');

disp(open_loop_poles);


%% ================================================================
% 10. LQR Q MATRIX
% ================================================================
%
% State vector:
%
% [phi theta psi p q r u v w X Y Z]
%
% Q MUST BE 12 x 12.
%
% Larger value = larger penalty on that state.
%
% ================================================================

Q = zeros(12,12);


% Attitude states

Q(1,1) = 100;       % phi
Q(2,2) = 100;       % theta
Q(3,3) = 50;        % psi


% Angular velocity states

Q(4,4) = 10;        % p
Q(5,5) = 10;        % q
Q(6,6) = 10;        % r


% Linear velocity states

Q(7,7) = 10;        % u
Q(8,8) = 10;        % v
Q(9,9) = 20;        % w


% Position states

Q(10,10) = 50;      % X
Q(11,11) = 50;      % Y
Q(12,12) = 100;     % Z


%% ================================================================
% 11. LQR R MATRIX
% ================================================================
%
% Input vector:
%
% [tau_x tau_y tau_z f_t]
%
% R MUST BE 4 x 4.
%
% ================================================================

R = zeros(4,4);


R(1,1) = 10;         % tau_x

R(2,2) = 10;         % tau_y

R(3,3) = 10;         % tau_z

R(4,4) = 10;         % f_t


%% ================================================================
% 12. VERIFY Q AND R
% ================================================================

disp(' ');
disp('================================================');
disp('             Q AND R DIMENSIONS');
disp('================================================');

fprintf('Q = %d x %d\n',size(Q,1),size(Q,2));

fprintf('R = %d x %d\n',size(R,1),size(R,2));


% Safety checks

if ~isequal(size(Q),[12 12])

    error('Q must be a 12 x 12 matrix.');

end


if ~isequal(size(R),[4 4])

    error('R must be a 4 x 4 matrix.');

end


%% ================================================================
% 13. DISPLAY Q AND R
% ================================================================

disp(' ');
disp('================================================');
disp('                 Q MATRIX');
disp('================================================');

disp(Q);


disp(' ');
disp('================================================');
disp('                 R MATRIX');
disp('================================================');

disp(R);


%% ================================================================
% 14. CALCULATE LQR CONTROLLER
% ================================================================
%
% MATLAB solves the continuous-time Algebraic Riccati Equation:
%
% A'P + PA - PBR^(-1)B'P + Q = 0
%
% and calculates:
%
% K = R^(-1)B'P
%
% ================================================================

[K,S,e] = lqr(A,B,Q,R);


%% ================================================================
% 14. LQR GAIN
% ================================================================

[K,S,e_lqr] = lqr(A,B,Q,R);

disp(' ');
disp('================================================');
disp('                 LQR GAIN K');
disp('================================================');

disp(K);


%% ================================================================
% 15. USER INPUT - DESIRED DRONE POSITION
% ================================================================
%
% The user enters the desired:
%
% X position
% Y position
% Z position
%
% Example:
%
% X = 5
% Y = 3
% Z = 2
%
% ================================================================

disp(' ');
disp('================================================');
disp('          DESIRED DRONE POSITION');
disp('================================================');

desired_X = input('Enter desired X position (m): ');
desired_Y = input('Enter desired Y position (m): ');
desired_Z = input('Enter desired Z position (m): ');


%% ================================================================
% 16. DESIRED STATE
% ================================================================
%
% State vector:
%
% [phi theta psi p q r u v w X Y Z]'
%
% For a stationary final position:
%
% phi   = 0
% theta = 0
% psi   = 0
% p     = 0
% q     = 0
% r     = 0
% u     = 0
% v     = 0
% w     = 0
%
% X,Y,Z are the desired positions.
%
% ================================================================

x_des = zeros(12,1);

x_des(1)  = 0;             % desired phi
x_des(2)  = 0;             % desired theta
x_des(3)  = 0;             % desired psi

x_des(4)  = 0;             % desired p
x_des(5)  = 0;             % desired q
x_des(6)  = 0;             % desired r

x_des(7)  = 0;             % desired u
x_des(8)  = 0;             % desired v
x_des(9)  = 0;             % desired w

x_des(10) = desired_X;     % desired X
x_des(11) = desired_Y;     % desired Y
x_des(12) = desired_Z;     % desired Z


%% ================================================================
% 17. DISPLAY DESIRED POSITION
% ================================================================

disp(' ');
disp('================================================');
disp('             TARGET POSITION');
disp('================================================');

fprintf('Target X = %.2f m\n',desired_X);
fprintf('Target Y = %.2f m\n',desired_Y);
fprintf('Target Z = %.2f m\n',desired_Z);


%% ================================================================
% 18. INITIAL STATE
% ================================================================
%
% Drone initially starts at:
%
% X = 0
% Y = 0
% Z = 0
%
% with zero velocity and zero attitude.
%
% ================================================================

x0 = zeros(12,1);


% Initial position

x0(10) = 0;             % X

x0(11) = 0;             % Y

x0(12) = 0;             % Z


%% ================================================================
% 19. SIMULATION TIME
% ================================================================

t_start = 0;

t_end = 10;

tspan = [t_start t_end];


%% ================================================================
% 20. CLOSED-LOOP DYNAMICS FOR POSITION TRACKING
% ================================================================
%
% Error:
%
%       e = x - x_des
%
% LQR control:
%
%       u = -K*e
%
% Therefore:
%
%       x_dot = A*x + B*u
%
%       x_dot = A*x - B*K*(x-x_des)
%
% ================================================================

closed_loop_dynamics = @(t,x) ...
    A*x - B*K*(x-x_des);


%% ================================================================
% 21. RUN SIMULATION
% ================================================================

[t,x] = ode45( ...
    closed_loop_dynamics,...
    tspan,...
    x0);


%% ================================================================
% 22. CALCULATE CONTROL INPUTS
% ================================================================

u_control = zeros(length(t),4);


for k = 1:length(t)

    % State error

    state_error = x(k,:)' - x_des;

    % LQR control

    u_control(k,:) = (-K*state_error)';

end


%% ================================================================
% 23. CALCULATE POSITION ERROR
% ================================================================

position_error_X = desired_X - x(:,10);

position_error_Y = desired_Y - x(:,11);

position_error_Z = desired_Z - x(:,12);


%% ================================================================
% 24. DISPLAY FINAL POSITION
% ================================================================

disp(' ');
disp('================================================');
disp('              FINAL DRONE POSITION');
disp('================================================');

fprintf('Final X = %.4f m\n',x(end,10));

fprintf('Final Y = %.4f m\n',x(end,11));

fprintf('Final Z = %.4f m\n',x(end,12));


fprintf('\nPosition error:\n');

fprintf('X error = %.4f m\n',desired_X-x(end,10));

fprintf('Y error = %.4f m\n',desired_Y-x(end,11));

fprintf('Z error = %.4f m\n',desired_Z-x(end,12));


%% ================================================================
% 25. 3D POSITION RESPONSE
% ================================================================

figure('Name','3D Position Response',...
       'NumberTitle','off');

plot3(x(:,10),...
      x(:,11),...
      x(:,12),...
      'LineWidth',1.5);

hold on;

plot3(desired_X,...
      desired_Y,...
      desired_Z,...
      'kx',...
      'MarkerSize',14,...
      'LineWidth',3);

grid on;

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');

title('LQR Drone Position Tracking');

legend('Drone trajectory',...
       'Desired position',...
       'Location','best');

view(3);


%% ================================================================
% 26. X-Y TRAJECTORY
% ================================================================

figure('Name','X-Y Trajectory',...
       'NumberTitle','off');

plot(x(:,10),...
     x(:,11),...
     'LineWidth',1.5);

hold on;

plot(desired_X,...
     desired_Y,...
     'kx',...
     'MarkerSize',14,...
     'LineWidth',3);

plot(x(1,10),...
     x(1,11),...
     'ko',...
     'MarkerSize',8,...
     'LineWidth',2);

grid on;

xlabel('X (m)');
ylabel('Y (m)');

title('Drone X-Y Trajectory');

legend('Trajectory',...
       'Target',...
       'Starting point',...
       'Location','best');

axis equal;


%% ================================================================
% 27. Z POSITION RESPONSE
% ================================================================

figure('Name','Altitude Response',...
       'NumberTitle','off');

plot(t,...
     x(:,12),...
     'LineWidth',1.5);

hold on;

plot(t,...
     desired_Z*ones(size(t)),...
     '--',...
     'LineWidth',1.5);

grid on;

xlabel('Time (s)');
ylabel('Z Position (m)');

title('Drone Altitude Response');

legend('Actual Z',...
       'Desired Z',...
       'Location','best');


%% ================================================================
% 28. ATTITUDE RESPONSE
% ================================================================

figure('Name','Attitude Response',...
       'NumberTitle','off');

plot(t,...
     rad2deg(x(:,1)),...
     'LineWidth',1.5);

hold on;

plot(t,...
     rad2deg(x(:,2)),...
     'LineWidth',1.5);

plot(t,...
     rad2deg(x(:,3)),...
     'LineWidth',1.5);

grid on;

xlabel('Time (s)');
ylabel('Angle (degrees)');

legend('\phi - Roll',...
       '\theta - Pitch',...
       '\psi - Yaw');

title('Drone Attitude Response');


%% ================================================================
% 29. CONTROL INPUTS
% ================================================================

figure('Name','LQR Control Inputs',...
       'NumberTitle','off');

plot(t,...
     u_control(:,1),...
     'LineWidth',1.5);

hold on;

plot(t,...
     u_control(:,2),...
     'LineWidth',1.5);

plot(t,...
     u_control(:,3),...
     'LineWidth',1.5);

plot(t,...
     u_control(:,4),...
     'LineWidth',1.5);

grid on;

xlabel('Time (s)');
ylabel('Control Input');

legend('\tau_x',...
       '\tau_y',...
       '\tau_z',...
       'f_t');

title('LQR Control Inputs');


%% ================================================================
% 30. 2D QUADROTOR ANIMATION
% ================================================================
%
% The animation shows:
%
%   - Starting position
%   - Current drone position
%   - Desired position
%   - X-Y trajectory
%   - Drone orientation
%   - Current X,Y,Z
%   - Current simulation time
%
% ================================================================


figure('Name','2D LQR Quadrotor Animation',...
       'NumberTitle','off',...
       'Color','w');


%% Animation limits

Xpos = x(:,10);

Ypos = x(:,11);


% Include target position when calculating limits

all_X = [Xpos; desired_X];

all_Y = [Ypos; desired_Y];


margin = 1;


xmin = min(all_X) - margin;

xmax = max(all_X) + margin;

ymin = min(all_Y) - margin;

ymax = max(all_Y) + margin;


% Prevent extremely small viewing area

if (xmax-xmin) < 2

    xmin = xmin - 1;

    xmax = xmax + 1;

end


if (ymax-ymin) < 2

    ymin = ymin - 1;

    ymax = ymax + 1;

end


%% Create axes

ax = axes;

hold(ax,'on');

grid(ax,'on');

axis(ax,'equal');

axis(ax,[xmin xmax ymin ymax]);


xlabel('X Position (m)');

ylabel('Y Position (m)');

title('2D LQR Quadrotor Position Tracking');


%% Target position

target = plot( ...
    desired_X,...
    desired_Y,...
    'kx',...
    'MarkerSize',14,...
    'LineWidth',3);


%% Starting position

start_point = plot( ...
    x0(10),...
    x0(11),...
    'ko',...
    'MarkerSize',8,...
    'LineWidth',2);


%% Trajectory

trajectory = plot( ...
    NaN,...
    NaN,...
    'LineWidth',1.5);


%% Quadrotor

arm_length = 0.4;


arm1 = plot( ...
    NaN,...
    NaN,...
    'LineWidth',4);


arm2 = plot( ...
    NaN,...
    NaN,...
    'LineWidth',4);


%% Motors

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


%% Drone center

center = plot( ...
    NaN,...
    NaN,...
    'o',...
    'MarkerSize',7,...
    'LineWidth',2);


%% Information text

info_text = text( ...
    xmin + 0.04*(xmax-xmin),...
    ymax - 0.04*(ymax-ymin),...
    '',...
    'FontSize',10,...
    'VerticalAlignment','top');


%% ================================================================
% 31. ANIMATION LOOP
% ================================================================

for k = 1:length(t)


    %% Current position

    Xc = x(k,10);

    Yc = x(k,11);

    Zc = x(k,12);


    %% Current yaw angle

    psi = x(k,3);


    %% Calculate quadrotor arm directions

    dx1 = arm_length*cos(psi);

    dy1 = arm_length*sin(psi);


    dx2 = arm_length*cos(psi + pi/2);

    dy2 = arm_length*sin(psi + pi/2);


    %% Arm 1

    x1_start = Xc - dx1;

    y1_start = Yc - dy1;

    x1_end = Xc + dx1;

    y1_end = Yc + dy1;


    %% Arm 2

    x2_start = Xc - dx2;

    y2_start = Yc - dy2;

    x2_end = Xc + dx2;

    y2_end = Yc + dy2;


    %% Update arms

    set(arm1,...
        'XData',[x1_start x1_end],...
        'YData',[y1_start y1_end]);


    set(arm2,...
        'XData',[x2_start x2_end],...
        'YData',[y2_start y2_end]);


    %% Update motors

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


    %% Update center

    set(center,...
        'XData',Xc,...
        'YData',Yc);


    %% Update trajectory

    set(trajectory,...
        'XData',Xpos(1:k),...
        'YData',Ypos(1:k));


    %% Update information

    info_text.String = sprintf( ...
        ['Time: %.2f s\n' ...
         'X: %.3f m\n' ...
         'Y: %.3f m\n' ...
         'Z: %.3f m\n' ...
         'Target: (%.2f, %.2f, %.2f)'],...
         t(k),...
         Xc,...
         Yc,...
         Zc,...
         desired_X,...
         desired_Y,...
         desired_Z);


    %% Update title

    title(sprintf( ...
        '2D LQR Quadrotor Animation | t = %.2f s',...
        t(k)));


    %% Refresh animation

    drawnow;


    %% Animation speed

    pause(0.005);

end


%% ================================================================
% 32. ANIMATION COMPLETED
% ================================================================

disp(' ');
disp('================================================');
disp('          POSITION TRACKING COMPLETED');
disp('================================================');

fprintf('Desired position: (%.2f, %.2f, %.2f) m\n',...
    desired_X,...
    desired_Y,...
    desired_Z);

fprintf('Final position:   (%.2f, %.2f, %.2f) m\n',...
    x(end,10),...
    x(end,11),...
    x(end,12));