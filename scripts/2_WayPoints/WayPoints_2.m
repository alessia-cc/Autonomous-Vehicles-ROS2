%% Introduction
% Alessia Cecchini | Politecnico di Milano 
% Autonomous Vehicles

close all
clear all
clc

%% Plot settings
set(groot, ...
    'defaultAxesFontName', 'Times New Roman', ...
    'defaultAxesFontSize', 20, ...
    'defaultAxesLineWidth', 1.2, ...
    'defaultLineLineWidth', 3, ...
    'defaultAxesTickLabelInterpreter', 'latex', ...
    'defaultTextInterpreter', 'latex', ...
    'defaultLegendInterpreter', 'latex', ...
    'defaultAxesTitleFontWeight', 'bold', ...
    'defaultAxesTitleFontSizeMultiplier', 1.5, ...
    'defaultLegendFontSize', 20, ...
    'defaultColorbarFontName', 'Times New Roman', ...
    'defaultColorbarFontSize', 20);

%% 1. Create the overall simulation environment
waypoints = [0 0 0;
             5 0 pi/2;
             5 5 5/4*pi;
             -5 -5 pi/2;
             -5 5 0;
             0 0 0;
             3 3 3/4*pi;
             -3 0 3/2*pi;
             0 -3 pi/4;
             3 0 pi/2;
             0 0 3/2*pi];

% On the terminal:

% export TURTLEBOT3_MODEL=burger
% ros2 launch turtlebot3_gazebo empty_world.launch.py
% ros2 bag record -a -o tb3_assignment2
% ros2 topic hz /odom

% --> Rate of /odom topic: 50 Hz

% Define the node and its ID domain
node = ros2node("/matlab_tb3");

% Odometry (SUBSCRIBER)
odomSub = ros2subscriber(node, "/odom", "nav_msgs/Odometry");

% Command velocity (PUBLISHER)
[velPub, velMsg] = ros2publisher(node, "/cmd_vel", "geometry_msgs/TwistStamped");

%% 2. Closed-loop control algorithm
% Constraints
toll = 0.05; % Final distance tolerance [m]
angle_toll = deg2rad(3); % Final orientation tolerance [rad]
v_max = 0.2; % [m/s]
om_max = 0.4; % [rad/s]

% Controller parameters
Ts = 0.05;                 % Sampling period [s] -> 20 Hz
Kp_dist = 0.5;             % Linear proportional gain
Kp_heading = 1.5;          % Angular proportional gain
  
% Initial command
velMsg.twist.linear.x = 0;
velMsg.twist.angular.z = 0;

for i = 1:size(waypoints, 1)

    targetPosition = waypoints(i, 1:2);
    targetHeading = waypoints(i, 3);

    fprintf('Moving towards waypoint %d\n', i);

    while true

        % Start control cycle
        t_cycle = tic;

        % Acquire odometry
        odomMsg = receive(odomSub, 1);

        actualPosition = [odomMsg.pose.pose.position.x, odomMsg.pose.pose.position.y];

        quat = [odomMsg.pose.pose.orientation.w, odomMsg.pose.pose.orientation.x, odomMsg.pose.pose.orientation.y, odomMsg.pose.pose.orientation.z];

        actualHeading = quat2eul(quat);
        actualHeading = actualHeading(1);

        % Distance from target
        dx = targetPosition(1) - actualPosition(1);
        dy = targetPosition(2) - actualPosition(2);

        distance = hypot(dx, dy);

        % Initialize commands
        v_cmd = 0;
        om_cmd = 0;

        if distance > toll

            % Desired heading towards waypoint
            gamma = atan2(dy, dx);

            % Heading error
            e_heading = atan2(sin(gamma - actualHeading), cos(gamma - actualHeading)); % angle wrt global reference system

            % Angular velocity control
            om_cmd = Kp_heading * e_heading;
            om_cmd = max(-om_max, min(om_max, om_cmd));

            % Linear velocity control
            v_cmd = min(Kp_dist * distance, v_max);
            v_cmd = v_cmd * max(0, cos(e_heading));

        else

            % Final orientation control
            e_heading = atan2(sin(targetHeading - actualHeading), cos(targetHeading - actualHeading));

            om_cmd = Kp_heading * e_heading;
            om_cmd = max(-om_max, min(om_max, om_cmd));

            % Stop translation
            v_cmd = 0;

            % Check waypoint completion
            if abs(e_heading) < angle_toll
                break;
            end
        end

        % Publish velocity commands
        velMsg.twist.linear.x = v_cmd;
        velMsg.twist.angular.z = om_cmd;

        % Update timestamp
        t = datetime('now', 'TimeZone', 'UTC');
        s = posixtime(t);

        velMsg.header.stamp.sec = int32(floor(s));
        velMsg.header.stamp.nanosec = uint32(round((s-floor(s))*1e9));

        send(velPub, velMsg);

        % Maintain constant sampling period
        elapsed = toc(t_cycle);
        pause(max(0, Ts - elapsed));

    end

    fprintf('Waypoint %d reached\n', i);

end

% Stop robot
velMsg.twist.linear.x = 0;
velMsg.twist.angular.z = 0;

t = datetime('now', 'TimeZone', 'UTC');
s = posixtime(t);

velMsg.header.stamp.sec = int32(floor(s));
velMsg.header.stamp.nanosec = uint32(round((s-floor(s))*1e9));

send(velPub, velMsg);


%% 3. Trajectory & control sequence analysis
% Selection of the bag containing the recordings
bagFolder =""; % folder with metadata.yaml + *.mcap
bag = ros2bagreader(bagFolder);

% Select a TOPIC: /odom
sel = select(bag, "Topic", "/odom");

% Read messages as struct
odomMsg_analysis = readMessages(sel);

n = numel(odomMsg_analysis);
x = zeros(n, 1);
y = zeros(n, 1);
v = zeros(n, 1);
om = zeros(n, 1);


% Extraction of the trajectory
for i = 1:n
    x(i) = odomMsg_analysis{i, 1}.pose.pose.position.x;
    y(i) = odomMsg_analysis{i, 1}.pose.pose.position.y;
    v(i) = odomMsg_analysis{i, 1}.twist.twist.linear.x;
    om(i) = odomMsg_analysis{i, 1}.twist.twist.angular.z;
end

% Extraction of the quaternions [w x y z]
quat = zeros(n, 4);

for i = 1:n

    quat(i, :) = [odomMsg_analysis{i, 1}.pose.pose.orientation.w, ...
        odomMsg_analysis{i, 1}.pose.pose.orientation.x, ...
        odomMsg_analysis{i, 1}.pose.pose.orientation.y, ...
        odomMsg_analysis{i, 1}.pose.pose.orientation.z];
end

% Conversion from quaternions to euler angles [yaw pitch roll]
eul = zeros(n, 3);

for i = 1:n

    eul(i, :) = quat2eul(quat(i, :));
end

yaw = eul(:, 1); % only yaw angle
yaw = wrapTo2Pi(yaw);
yaw(yaw >= 2*pi - 1e-6) = 0;

% Extraction of time /odom
for i = 1:n
    sec_odom(i) = odomMsg_analysis{i, 1}.header.stamp.sec;
    nanosec_odom(i) = odomMsg_analysis{i, 1}.header.stamp.nanosec;
end

sec_odom = sec_odom - sec_odom(1);
nanosec_odom = nanosec_odom - nanosec_odom(1);
sec_odom = double(sec_odom);
nanosec_odom = (double(nanosec_odom/1e6))/1e3;

time_odom = sec_odom + nanosec_odom;

% Plot trajectory
figure;
scatter(x, y, 15, time_odom, 'filled');

colormap(turbo);
cb = colorbar;
cb.Label.String = 'Time [s]';
cb.Label.Interpreter = 'latex';

title('Trajectory');
xlabel('$x$ [m]');
ylabel('$y$ [m]');

xlim padded;
ylim padded;
axis equal;
grid on;

% Plot yaw - v - om over time
figure;
subplot(3, 1, 1);
plot(time_odom, yaw);
title('Yaw over time');
ylabel('$\phi$ [rad]');
xlim tight;
ylim padded;
yticks(0:pi/2:2*pi);
yticklabels({'$0$', '$\frac{\pi}{2}$', '$\pi$', '$\frac{3\pi}{2}$', '$2\pi$'});
grid on;

subplot(3, 1, 2);
plot(time_odom, v);
title('Linear velocity over time');
ylabel('$v$ [m/s]');
xlim tight;
ylim padded;
grid on;

subplot(3, 1, 3);
plot(time_odom, om);
title('Angular velocity over time');
xlabel('Time [s]');
ylabel('$\omega$ [rad/s]');
xlim tight;
ylim padded;
grid on;

% Plot yaw - x - y over time
figure;
subplot(3, 1, 1);
plot(time_odom, yaw);
title('Yaw over time');
ylabel('$\phi$ [rad]');
xlim tight;
ylim padded;
yticks(0:pi/2:2*pi);
yticklabels({'$0$', '$\frac{\pi}{2}$', '$\pi$', '$\frac{3\pi}{2}$', '$2\pi$'});
grid on;

subplot(3, 1, 2);
plot(time_odom, x);
title('$x$ coordinate over time');
ylabel('$x$ [m]');
xlim tight;
ylim padded;
grid on;

subplot(3, 1, 3);
plot(time_odom, y);
title('$y$ coordinate over time');
xlabel('Time [s]');
ylabel('$y$ [m]');
xlim tight;
ylim padded;
grid on;


