close all
clear all
clc

% On the terminal:

% export TURTLEBOT3_MODEL=waffle_pi
% ros2 launch turtlebot3_gazebo empty_world.launch.py
% ros2 bag record -a -o tb3_assignment5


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


%% Spawn the red sphere
worldName = "default";

% Find the path
scriptDir_red = fileparts(mfilename('fullpath'));
modelPath_red = fullfile(scriptDir_red, "red_sphere.sdf");

% Define the position of the ball
x_red = 0;
y_red = 1;
z_red = 0.1;

% We added "export ROS_DOMAIN_ID=30"
cmd_red = sprintf('unset LD_LIBRARY_PATH; export ROS_DOMAIN_ID=30; source /opt/ros/jazzy/setup.bash; ros2 run ros_gz_sim create -world %s -file ''%s'' -name red_sphere -x %.2f -y %.2f -z %.2f', ...
    worldName, modelPath_red, x_red, y_red, z_red);

% Assign the results of cmd
% out = platform we're working with (i.e. gazebo)
% status = if it is different from zero, then it worked
[status_red, out_red] = system(['bash -c "' cmd_red '"']);

% Final result
if status_red == 0
    fprintf("Sphere is on Gazebo!\n%s\n", out_red);
else
    warning("It did not work (status %d):\n%s", status_red, out_red);
end


%% Spawn the big red sphere
worldName = "default";

% Find the path
scriptDir_big_red = fileparts(mfilename('fullpath'));
modelPath_big_red = fullfile(scriptDir_big_red, "big_red_sphere.sdf");

% Define the position of the ball
x_big_red = -3;
y_big_red = 0;
z_big_red = 0.3;

% We added "export ROS_DOMAIN_ID=30"
cmd_big_red = sprintf('unset LD_LIBRARY_PATH; export ROS_DOMAIN_ID=30; source /opt/ros/jazzy/setup.bash; ros2 run ros_gz_sim create -world %s -file ''%s'' -name big_red_sphere -x %.2f -y %.2f -z %.2f', ...
    worldName, modelPath_big_red, x_big_red, y_big_red, z_big_red);

% Assign the results of cmd
% out = platform we're working with (i.e. gazebo)
% status = if it is different from zero, then it worked
[status_big_red, out_big_red] = system(['bash -c "' cmd_big_red '"']);

% Final result
if status_big_red == 0
    fprintf("Sphere is on Gazebo!\n%s\n", out_big_red);
else
    warning("It did not work (status %d):\n%s", status_big_red, out_big_red);
end


%% Spawn the big purple sphere
worldName = "default";

% Find the path
scriptDir_big_purple = fileparts(mfilename('fullpath'));
modelPath_big_purple = fullfile(scriptDir_big_purple, "big_purple_sphere.sdf");

% Define the position of the ball
x_big_purple = 3;
y_big_purple = 0;
z_big_purple = 0.3;

% We added "export ROS_DOMAIN_ID=30"
cmd_big_purple = sprintf('unset LD_LIBRARY_PATH; export ROS_DOMAIN_ID=30; source /opt/ros/jazzy/setup.bash; ros2 run ros_gz_sim create -world %s -file ''%s'' -name big_purple_sphere -x %.2f -y %.2f -z %.2f', ...
    worldName, modelPath_big_purple, x_big_purple, y_big_purple, z_big_purple);

% Assign the results of cmd
% out = platform we're working with (i.e. gazebo)
% status = if it is different from zero, then it worked
[status_big_purple, out_big_purple] = system(['bash -c "' cmd_big_purple '"']);

% Final result
if status_big_purple == 0
    fprintf("Sphere is on Gazebo!\n%s\n", out_big_purple);
else
    warning("It did not work (status %d):\n%s", status_big_purple, out_big_purple);
end


%% Connect Gazebo with Simulink
setenv('ROS_DOMAIN_ID', '30')


%% plot_assignment5.m - post-processing of the ROS 2 bag and of the Simulink logs
% Run it with "out" already in the workspace (do NOT use "clear all" before).

save('sim_out.mat','out')

assert(exist('out', 'var') == 1, 'Variable "out" not found: run or load the simulation results first.');


%% Settings
bagFolder = "/home/federico/Desktop/Autonomous Vehicles/Ex 10 - Ass 5/Assignment 5/tb3_assignment5";
tStartRun = [];   % [s from bag start] start of the run saved in "out"; [] = first /cmd_vel

% Nominal information on the spheres
sphName  = ["Red", "Big red", "Big purple"];
sphXY    = [0 1; -3 0; 3 0];
sphR     = [0.1 0.3 0.3];
sphZ     = [0.1 0.3 0.3];
sphColor = [1 0 0; 1 0 0; 0.5 0 0.5];

% Lidar position on the TurtleBot3 waffle_pi (check against your URDF)
lidarX = -0.064;                               % [m] with respect to base_link
lidarH =  0.132;                               % [m] above the ground
sphRcut = sqrt(sphR.^2 - (sphZ - lidarH).^2);  % sphere radius at lidar height


%% Read the bag (every topic uses the bag time stamp, so they are aligned)
bag = ros2bagreader(bagFolder);
t0  = bag.StartTime; % [s] Start time of the registration ~= 0 because it counts time from 1970!

selOdom = select(bag, "Topic", "/odom");
tOdom   = selOdom.MessageList.Time - t0; % Scale time in order to have 0 s when the simulation starts!!!
odom    = readMessages(selOdom);

x  = cellfun(@(m) m.pose.pose.position.x,  odom);
y  = cellfun(@(m) m.pose.pose.position.y,  odom);
v  = cellfun(@(m) m.twist.twist.linear.x,  odom);
om = cellfun(@(m) m.twist.twist.angular.z, odom);
quat = cell2mat(cellfun(@(m) [m.pose.pose.orientation.w, m.pose.pose.orientation.x, m.pose.pose.orientation.y, m.pose.pose.orientation.z], odom, 'UniformOutput', false));
eul = quat2eul(quat); % [yaw pitch roll]
yaw = mod(eul(:,1), 2*pi);

selCmd = select(bag, "Topic", "/cmd_vel");
tCmd   = selCmd.MessageList.Time - t0; % Scale time in order to have 0 s when the simulation starts!!!
cmd    = readMessages(selCmd);

vCmd   = cellfun(@(m) m.twist.linear.x,  cmd);
omCmd  = cellfun(@(m) m.twist.angular.z, cmd);


%% First lidar scan
if isempty(tStartRun)
    if isempty(tCmd)
        tStartRun = 0;
    else
        tStartRun = tCmd(1);
    end
end

selScan = select(bag, "Topic", "/scan");
tScan   = selScan.MessageList.Time - t0;
kScan   = find(tScan <= tStartRun, 1, 'last');

if isempty(kScan)
    kScan = 1;
end

msg  = readMessages(selScan, kScan);
scan = msg{1};

d     = double(scan.ranges(:));
th    = double(scan.angle_min) + double(scan.angle_increment) * (0:numel(d)-1)';
valid = isfinite(d) & d >= double(scan.range_min) & d <= double(scan.range_max);

% Robot pose when that scan was taken
[~, i0] = min(abs(tOdom - tScan(kScan)));
x0 = x(i0);  y0 = y(i0);  yaw0 = yaw(i0);

% Lidar polar coordinates -> odom frame (N x 2)
toWorld = @(dist, ang) [x0 + lidarX*cos(yaw0) + dist.*cos(yaw0 + ang), ...
                        y0 + lidarX*sin(yaw0) + dist.*sin(yaw0 + ang)];


%% Simulink logs
minVals  = lastRows(out.min_values_lidar, 2);  % [angle, range]
selBalls = lastRows(out.sel_balls, 3);         % [angle, range, area]

enemy = double(squeeze(out.enemy_angle.Data));
targetAngle = NaN;
if ~isempty(enemy) && ~isempty(selBalls)
    targetAngle = enemy(end);
end

if isempty(selBalls)
    warning('sel_balls is empty: red balls and target direction are not drawn.');
end


%% Plots
% 1) Trajectory colored by time
dx = 0.1;
x_ideal_traj = linspace(x(1), (x(end) - 0.5), 200);
y_ideal_traj = x_ideal_traj * tan(targetAngle);

theta = linspace(0, 2*pi, 200);
x_circle = sphR(2) * cos(theta) + sphXY(2, 1);
y_circle = sphR(2) * sin(theta) + sphXY(2, 2);

figure;
plot(sphXY(2, 1), sphXY(2, 2), 'rx', 'MarkerSize', 6);
hold on;
plot(x_circle, y_circle, 'r');
hold on;
scatter(x, y, 15, tOdom, 'filled');
hold on;
plot(minVals(3, 2)*cos(minVals(3, 1)), minVals(3, 2)*sin(minVals(3, 1)), 'bo', 'MarkerSize', 6, 'MarkerFaceColor', 'b');
hold on;
plot(x_ideal_traj, y_ideal_traj, 'b--', 'LineWidth', 1.5);
colormap(turbo);
cb = colorbar;
cb.Label.String = 'Time [s]';
cb.Label.Interpreter = 'latex';
title('Trajectory');
xlabel('$x$ [m]');
ylabel('$y$ [m]');
legend('Nominal center', '', 'Real trajectory', 'Lidar position estimate', 'Ideal trajectory');
xlim padded;
axis equal;
grid on;

% 2) Yaw, v, omega (measured and commanded)
yawTicks = 0:pi/2:2*pi;
yawLabels = {'$0$', '$\frac{\pi}{2}$', '$\pi$', '$\frac{3\pi}{2}$', '$2\pi$'};

figure;
tiledlayout(3, 1);

nexttile;
plot(tOdom, yaw);
hold on;
grid on;
yline(mod(yaw0 + targetAngle, 2*pi), 'r--', 'Target heading', 'LineWidth', 1.5);
title('Yaw');
ylabel('$\phi$ [rad]');
xlim tight;
ylim padded;
yticks(yawTicks);
yticklabels(yawLabels);

nexttile;
plot(tOdom, v);
hold on;
plot(tCmd, vCmd, '*', 'MarkerSize', 4);
grid on;
title('Linear velocity');
ylabel('$v$ [m/s]');
xlim tight;
ylim padded;
legend('/odom', '/cmd\_vel', 'Location', 'best');

nexttile;
plot(tOdom, om);
hold on;
plot(tCmd, omCmd, '*', 'MarkerSize', 4);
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

% 4) Map: spheres, first scan, detections, trajectory
figure;
hold on;
grid on;

for i = 1:3
    plot(sphXY(i,1) + sphR(i)*cos(theta), sphXY(i,2) + sphR(i)*sin(theta), 'Color', sphColor(i,:), 'DisplayName', char(sphName(i)));
end

pScan = toWorld(d(valid), th(valid));
plot(pScan(:,1), pScan(:,2), '*', 'Color', [0 0 0.5], 'Markersize', 4, 'DisplayName', 'Laser scan');
pMin = toWorld(minVals(:,2), minVals(:,1));
plot(pMin(:,1), pMin(:,2), 'bo', 'MarkerSize', 6, 'MarkerFaceColor', 'b', 'DisplayName', 'Minima selection');

title('Laser scan map');
xlabel('$x$ [m]');
ylabel('$y$ [m]');
xlim padded;
axis equal;
legend('Location', 'best');

% 5) Selected red balls: why one is considered the biggest
figure;
tiledlayout(1, 3);
labels = compose('%.0f deg', rad2deg(selBalls(:,1)));
vals = [selBalls(:,3), selBalls(:,2), selBalls(:,3) .* selBalls(:,2).^2];
names = {'Area [px]', 'Range [m]', '$A \cdot r^2$ [px m$^2$]'};

for j = 1:3
    nexttile;
    bar(vals(:,j));
    grid on;
    xticks(1:size(vals,1));
    xticklabels(labels);
    title(names{j});
end

% 6) Simulink area signal from blob analysis (Simulink time, not bag time)
figure;
A = double(squeeze(out.area.Data));

if size(A,1) ~= numel(out.area.Time)
    A = A.';
end

plot(out.area.Time, A(:, 1));
grid on;
title('Blob Analysis area');
xlabel('Time [s]');
ylabel('Area [px]');

% 7) Errors
minVals(1, 1) = 0;

sphTheta = [atan2(sphXY(3, 2), sphXY(3, 1)); atan2(sphXY(1, 2), sphXY(1, 1)); atan2(sphXY(2, 2), sphXY(2, 1))];
abs_theta_error = abs(sphTheta - minVals(:, 1));

sphRange = [sqrt(sphXY(3, 2)^2 + sphXY(3, 1)^2); sqrt(sphXY(1, 2)^2 + sphXY(1, 1)^2); sqrt(sphXY(2, 2)^2 + sphXY(2, 1)^2)];
abs_range_error = abs(sphRange - minVals(:, 2));

results = table(sphTheta, minVals(:, 1), abs_theta_error, sphRange, minVals(:, 2), abs_range_error, 'VariableNames', {'Nom. angle [rad]', 'Est. angle [rad]', 'Angle error [rad]', 'Nom. range [m]', 'Est. range [m]', 'Range error [m]'});
disp(results);

%% Local function
function M = lastRows(s, ncol)
% Last non-empty sample of a logged matrix signal, without the zero rows
    M = zeros(0, ncol);
    if istimetable(s)                 % variable-size signal: one cell per time step
        c = s{:,1};
        k = find(~cellfun(@isempty, c), 1, 'last');
        if ~isempty(k), M = reshape(double(c{k}), [], ncol); end
    elseif ~isempty(s.Data)           % timeseries: rows x cols x time
        M = double(s.Data(:,:,end));
    end
    M = M(M(:,2) > 0 & isfinite(M(:,2)), :);
end

