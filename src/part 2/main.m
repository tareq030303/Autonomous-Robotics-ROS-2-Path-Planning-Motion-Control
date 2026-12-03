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

% Terminal commands for Gazebo simulation and bag recording:
% export TURTLEBOT3_MODEL=burger
% ros2 launch turtlebot3_gazebo empty_world.launch.py
% ros2 bag record -a -o tb3_assignment2
% ros2 topic hz /odom  (Rate of /odom topic: 50 Hz)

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
bagFolder = "/home/federico/Desktop/Autonomous Vehicles/Ex 7 - Ass 2/Assignment 2/tb3_assignment2";
tStartRun = [];   % [s from bag start] start of the run (TODO: filter bag interval if needed)

% Read the bag (every topic uses the bag timestamp, so they are aligned)
bag = ros2bagreader(bagFolder);
t0  = bag.StartTime; % [s] Start time of the registration

selOdom = select(bag, "Topic", "/odom");
tOdom   = selOdom.MessageList.Time - t0; % Scale time to start from 0 s
odom    = readMessages(selOdom);

x  = cellfun(@(m) m.pose.pose.position.x,  odom);
y  = cellfun(@(m) m.pose.pose.position.y,  odom);
v  = cellfun(@(m) m.twist.twist.linear.x,  odom);
om = cellfun(@(m) m.twist.twist.angular.z, odom);
quat = cell2mat(cellfun(@(m) [m.pose.pose.orientation.w, m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z], odom, 'UniformOutput', false));
eul = quat2eul(quat); % [yaw pitch roll]
yaw = mod(eul(:,1), 2*pi);
yaw(yaw >= 2*pi - 1e-6) = 0;

selCmd = select(bag, "Topic", "/cmd_vel");
tCmd   = selCmd.MessageList.Time - t0; % Scale time to start from 0 s
cmd    = readMessages(selCmd);

vCmd   = cellfun(@(m) m.twist.linear.x,  cmd);
omCmd  = cellfun(@(m) m.twist.angular.z, cmd);

% 1) Plot trajectory
theta = linspace(0, 2*pi, 200);
x_toll = toll * cos(theta);
y_toll = toll * sin(theta);

figure;
scatter(x, y, 15, tOdom, 'filled');
hold on;
plot(waypoints(:, 1), waypoints(:, 2), 'kx', 'MarkerSize', 6, 'LineWidth', 1.2);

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

figure;
scatter(x, y, 15, tOdom, 'filled');
hold on;

% Waypoints
plot(waypoints(:, 1), waypoints(:, 2), 'kx', 'MarkerSize', 5, 'LineWidth', 1.2);

% Tolerance circle for each waypoint
for i = 1:size(waypoints, 1)
    plot(waypoints(i, 1) + x_toll, waypoints(i, 2) + y_toll, 'k', 'LineWidth', 1.2);
end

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

% 2) Yaw, v, omega (measured and commanded)
yawTicks = 0:pi/2:2*pi;
yawLabels = {'$0$', '$\frac{\pi}{2}$', '$\pi$', '$\frac{3\pi}{2}$', '$2\pi$'};

figure;
tiledlayout(3, 1);

nexttile;
plot(tOdom, yaw);
grid on;
title('Yaw');
ylabel('$\phi$ [rad]');
xlim tight;
ylim padded;
yticks(yawTicks);
yticklabels(yawLabels);

nexttile;
plot(tOdom, v);
hold on;
plot(tCmd, vCmd, '*', 'MarkerSize', 2);
grid on;
title('Linear velocity');
ylabel('$v$ [m/s]');
xlim tight;
ylim padded;
legend('/odom', '/cmd\_vel', 'Location', 'best');

nexttile;
plot(tOdom, om);
hold on;
plot(tCmd, omCmd, '*', 'MarkerSize', 2);
grid on;
title('Angular velocity');
ylabel('$\omega$ [rad/s]');
xlabel('Time [s]');
xlim tight;
ylim padded;
legend('/odom', '/cmd\_vel', 'Location', 'best');

% 3) Yaw, x, y
figure;
tiledlayout(3, 1);

nexttile;
plot(tOdom, yaw);
grid on;
title('Yaw');
ylabel('$\phi$ [rad]');
yticks(yawTicks);
yticklabels(yawLabels);
xlim tight;
ylim padded;

nexttile;
plot(tOdom, x);
grid on;
title('$x$ coordinate');
ylabel('$x$ [m]');
xlim tight;
ylim padded;

nexttile;
plot(tOdom, y);
grid on;
title('$y$ coordinate');
ylabel('$y$ [m]');
xlabel('Time [s]');
xlim tight;
ylim padded;