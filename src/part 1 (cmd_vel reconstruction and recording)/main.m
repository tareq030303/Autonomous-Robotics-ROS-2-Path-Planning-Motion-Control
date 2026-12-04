%% Introduction
% Politecnico di Milano | tareq.elkajjyouy@mail.polimi.it
clear all 
close all
clc


%% Import the bag
bagFolder = "/home/tareq030303/Desktop/Autonomous Vehicles/tb3_nocmd"; % folder with metadata.yaml + *.mcap
bag = ros2bagreader(bagFolder);
% With this code, we select the bag that we need. 


%% Select the topic (i.e. "/odom"); read messages as struct (i.e. variable container => put all together)
sel = select(bag, "Topic", "/odom");

% Focus on a certain specific interval of time 
t0 = sel.StartTime ; 
t1 = sel.EndTime ;
sel = select(sel, "Time", [t0 t1]);

% Define the values of it
odomMsgs = readMessages(sel);


%% Define the trajectory by getting the info

x_trajectory = zeros(1, length(odomMsgs));
y_trajectory = zeros(1, length(odomMsgs));
z_trajectory = zeros(1, length(odomMsgs));

for i = 1: length(odomMsgs)
    x_trajectory(i) = odomMsgs{i}.pose.pose.position.x;
    y_trajectory(i) = odomMsgs{i}.pose.pose.position.y;
    z_trajectory(i) = odomMsgs{i}.pose.pose.position.z;
end


%% Plot the figure 

% ls = odomMsgs{50}; 
% sc = getOdometry(ls); 
figure;
plot(x_trajectory, y_trajectory, LineWidth= 2, Color = "magenta");
grid on;
axis equal;
title('Robot trajectory');
xlabel("x [m]")
ylabel("y [m]")


%% Plot the animation

figure;
plot(x_trajectory, y_trajectory, "Color", "magenta", "LineWidth", 2);
hold on
for i = 2460:2500
    robotMarker = plot(x_trajectory(i), y_trajectory(i), "bo", "MarkerFaceColor", "b");
    drawnow;
end
grid on; 
axis equal;
title("Robot trajectory animation");
xlabel("x [m]"); 
ylabel("y [m]");


%% Segmentation behavior

% We know that for each time instant we do a step. We check if we go left
% or right. We must define the orientation of each segment for each time
% instant.

% Define the projections of the all the segments
dx = diff(x_trajectory);
dy = diff(y_trajectory);

% Define the angle between each segment 
theta = atan2(dy, dx);
theta_wrapped = wrapTo2Pi(theta);

ds = sqrt(dx.^2 + dy.^2);

% last values are = 0 because then the system remains still.
% the initial values are very small because the system is very slow at the beginning.
% very complex to define segmentation with only delta x and delta y.

% to check if delta theta's sign is compliant with the direction, we can
% check the animation by choosing the interval of interest. This is very
% useful for the report animations to show and prove.

% Define the change of the angle for each step
dtheta = diff(theta_wrapped);

dtheta_mean = mean(dtheta);
dtheta_median = median(dtheta);

dtheta2 = zeros(1, length(dtheta));

for i = 1: length(dtheta)
    if dtheta(i) <= 1e-10 && dtheta(i) > 0 
        dtheta2(i) = 0;
    elseif dtheta(i) >= -1e-10 && dtheta(i) < 0
        dtheta2(i) = 0;
    else
        dtheta2(i) = dtheta(i);
    end
end


% to deal with outliers, we define an interval and from which we find the
% outlier and we impose the outlier value = mean of the interval excluding
% that specific value.
% the outliers are given by the noise

% We define a reference system considering that clockwise = right (i.e.delta_theta < 0, counterclockwise = left (i.e. delta theta > 0 ).
[~, left] = find(dtheta2 > 0);                     % i.e. positive orientation
[~, right] = find(dtheta2 < 0);                    % i.e. negative orientation
[~, straight] = find(dtheta2 == 0);                % i.e. null orientation


%% Plot the segmentation behavior

% Assign to each component of the trajectory a specific color (depending on the direction left, right or straight)
color_matrix = zeros(length(x_trajectory), 3); 
for i = 1:length(x_trajectory)
    if ismember(i, left)
        color_matrix(i, :) = [1, 0, 0];  % left (red)
    elseif ismember(i, right)
        color_matrix(i, :) = [0, 1, 0];  % right (green)
    elseif ismember(i, straight)
        color_matrix(i, :) = [0, 0, 1];  % straight (blue)
    else
        color_matrix(i, :) = [1, 0, 1];  % other
    end
end


%% Plot the figure considering the colors and the trajectories
% Define the plot considering different colors
figure;
scatter(x_trajectory, y_trajectory, 5, color_matrix); % in the last point, there exists a different color.
grid on;
axis equal;
title('Coloured trajectory');
xlabel("x [m]")
ylabel("y [m]")

% Legend of the plot
hold on;
h1 = plot(nan, nan, '.', 'Color', [1, 0, 0], 'MarkerSize', 20);
h2 = plot(nan, nan, '.', 'Color', [0, 1, 0], 'MarkerSize', 20);
h3 = plot(nan, nan, '.', 'Color', [0, 0, 1], 'MarkerSize', 20);
h4 = plot(nan, nan, '.', 'Color', [1, 0, 1], 'MarkerSize', 20);
legend([h1, h2, h3, h4], {'Left', 'Right', 'Straight', 'Others'});


%% Last step
% I define the vectors associated to the movements
x_vel = zeros(1, length(odomMsgs));
y_vel = zeros(1, length(odomMsgs));
z_vel = zeros(1, length(odomMsgs));
x_ang_vel = zeros(1, length(odomMsgs));
y_ang_vel = zeros(1, length(odomMsgs));
z_ang_vel = zeros(1, length(odomMsgs));

% I exploit the info associated the velocities
for i = 1: length(odomMsgs)
    x_vel(i) = odomMsgs{i}.twist.twist.linear.x;
    y_vel(i) = odomMsgs{i}.twist.twist.linear.y;
    z_vel(i) = odomMsgs{i}.twist.twist.linear.z;
    x_ang_vel(i) = odomMsgs{i}.twist.twist.angular.x; % It is = 0 because it is a plane problem 
    y_ang_vel(i) = odomMsgs{i}.twist.twist.angular.y; % It is = 0 because it is a plane problem 
    z_ang_vel(i) = odomMsgs{i}.twist.twist.angular.z; % it is like our versor theta K 
end

% Indeed, the values are all zero except for z
max(x_ang_vel);
max(y_ang_vel);
max(z_ang_vel);

% Define the linear velocity

max(z_vel);
min(z_vel); % as they are both zero, I exclude them in the linear velocity

% Define the velocity for each step
vel = sqrt(x_vel.^2 + y_vel.^2);


%% Define the time associated to the sensor which is analyzing the interval in analysis.
time_cmd = zeros(1, length(odomMsgs));
for i = 1:length(odomMsgs)
    time_cmd(i) = double(odomMsgs{i}.header.stamp.sec) + double(odomMsgs{i}.header.stamp.nanosec) * 1e-9; % I use "double" because nanosec and sec have different classes and choosing double would mean to have the same class of the other matlab variables'.
end


%% Apply the filters

% Apply a filter to the velocity and angular velocity (I applied many different filters)
vel_sgolay = smoothdata(vel, 'sgolay');
vel_gaussian = smoothdata(vel);
vel_mean = movmean(vel, 5);
vel_med = movmedian(vel, 5);
vel_gauss = smoothdata(vel, 'gaussian', 5);


% Apply a filter to the angular velocity (I applied many different filters)
ang_vel_sgolay = smoothdata(z_ang_vel, 'sgolay');
ang_vel_gaussian = smoothdata(z_ang_vel);
ang_vel_mean = movmean(z_ang_vel, 5);
ang_vel_med = movmedian(z_ang_vel, 5);
ang_vel_gauss = smoothdata(z_ang_vel, 'gaussian', 5);

% Butterworth filter
fs = 1 / mean(diff(time_cmd)); 
fc = 2;
[b, a] = butter(2, fc/(fs/2), 'low'); 
vel_butter = filtfilt(b, a, vel); 

% Butterworth filter for angular velocity
fs = 1 / mean(diff(time_cmd)); 
fc = 2;
[b, a] = butter(2, fc/(fs/2), 'low'); 
ang_vel_butter = filtfilt(b, a, z_ang_vel); 

% Kalman filter
% Define the parameters
Q_vel = 0.001; % Covariance noise of process.
R_vel = 0.05;  % Covariance noise of measure.

Q_ang = 0.001; % Covariance noise of process.
R_ang = 0.05;  % Covariance noise of measure.

% Define the kalman vectors
vel_kalman = zeros(1, length(vel));
ang_vel_kalman = zeros(1, length(z_ang_vel));

% Define the initial state for velocity (by defining x0 and P0)
x_est_vel = vel(1);
P_vel = 1; % First uncertainty (it will converge)

% Define the initial state for angular velocity (by defining x0 and P0)
x_est_ang = z_ang_vel(1);
P_ang = 1; 

% Iterate Kalman filter
for i = 1:length(vel)
    % Execute the prediction
    x_pred_vel = x_est_vel; 
    P_pred_vel = P_vel + Q_vel;
    x_pred_ang = x_est_ang;
    P_pred_ang = P_ang + Q_ang;

    % Gain matrix Kk
    K_vel = P_pred_vel / (P_pred_vel + R_vel); 
    K_ang = P_pred_ang / (P_pred_ang + R_ang);  

    % Execute the propagation
    x_est_vel = x_pred_vel + K_vel * (vel(i) - x_pred_vel); % Update state
    P_vel = (1 - K_vel) * P_pred_vel;                       % Update uncertainty
    x_est_ang = x_pred_ang + K_ang * (z_ang_vel(i) - x_pred_ang);
    P_ang = (1 - K_ang) * P_pred_ang;

    % Save the data
    vel_kalman(i) = x_est_vel;                              
    ang_vel_kalman(i) = x_est_ang; 

end

%% Develop the control sequence 
% Our control sequences will be our /cmd_vel
control_sequence_sgolay = table(time_cmd, vel_sgolay, ang_vel_sgolay, 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'}); 
control_sequence_gaussian = table(time_cmd, vel_gaussian, ang_vel_gaussian, 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'}); 
control_sequence_moving_average = table(time_cmd, vel_mean, ang_vel_mean, 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'}); 
control_sequence_median = table(time_cmd, vel_med, ang_vel_med, 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'}); 
control_sequence_kalman = table(time_cmd(:), vel_kalman(:), ang_vel_kalman(:), 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'});


%% Plot the velocity figures 
figure;

% Sgolay
plot(time_cmd, vel_sgolay, '-b', LineWidth=2)
title("Velocity with Sgolay filter")

% Gaussian
hold on
plot(time_cmd, vel_gaussian, '--r', LineWidth=2)
title("Velocity with Gaussian filter")

% Butter
hold on
plot(time_cmd, vel_butter, 'g', LineWidth=2)
title("Velocity with Gaussian filter")

% Mean
hold on
plot(time_cmd, vel_mean, ':g', LineWidth=2)

% Median
hold on
plot(time_cmd, vel_med, '-.m', LineWidth=2)

% Kalman
hold on
plot(time_cmd, vel_kalman, 'm', LineWidth=2)

% Real plot
hold on
plot(time_cmd, vel, '-k', LineWidth=2)
xlabel("Time [s]")
ylabel("Velocity [m/s]")
title("Velocity behavior WITH and WITHOUT filter")
grid on;
legend("Sgolay", "Gaussian", "Butter", "Mean", "Median", "Kalman", "Real", Location="best")
% legend("Sgolay", "Gaussian", "Mean", "Median", "Real", "Kalman", Location="best")


%% Plot the angular velocity figures 
figure;
% Sgolay
plot(time_cmd, z_ang_vel, '-b', LineWidth=2)

% Gaussian
hold on
plot(time_cmd, ang_vel_gaussian, '--r', LineWidth=2)

% Butter
hold on
plot(time_cmd, ang_vel_butter, 'g', LineWidth=2)

% Mean
hold on
plot(time_cmd, ang_vel_mean, ':g', LineWidth=2)

% Median
hold on
plot(time_cmd, ang_vel_med, '-.m', LineWidth=2)

% Kalman
hold on
plot(time_cmd, ang_vel_kalman, 'm', LineWidth=2)

% Real plot
hold on
plot(time_cmd, ang_vel_sgolay, '-k', LineWidth=2)
xlabel("Time [s]")
ylabel("Angular velocity [s^-1]")
title("Angular velocity behavior WITH and WITHOUT filter")
grid on;
legend("Sgolay", "Gaussian", "Butter", "Mean", "Median", "Kalman", "Real", Location="best")
% legend("Sgolay", "Gaussian", "Mean", "Median", "Real", "Kalman", Location="best")



%% Save the control sequences as a .csv file 

% Write the MATLAB table to a standard .csv file
% writetable(control_sequence_kalman, 'control_sequence_kalman.csv'); % as we already have the table, we save the table as it is.

 

%% EXTRA A - STEP 2: REPLAY OF /cmd_vel IN GAZEBO

% Ensure timestamps start from 0
t_seq = control_sequence_kalman.Time_s - control_sequence_kalman.Time_s(1);

% Initialize the writer for the new bag
bagPath = "/home/tareq030303/Desktop/cmd_vel_bag";
writer = ros2bagwriter(bagPath);
velMsg = ros2message("geometry_msgs/Twist");

% Write commands iteratively into the bag
for i = 1:height(control_sequence_kalman)
    velMsg.linear.x = control_sequence_kalman.Linear_X(i);
    velMsg.angular.z = control_sequence_kalman.Angular_Z(i);

    % Write the message associating it with the exact timestamp (in seconds)
    write(writer, "/cmd_vel", t_seq(i), velMsg);
end
clear writer; % Close and save the bag file


% TODO: check segment vectors extraction
% x_left = x_trajectory(left);
% y_left = y_trajectory(left);
% x_right = x_trajectory(right);
% y_right = y_trajectory(right);
% x_straight = x_trajectory(straight);
% y_straight = y_trajectory(straight);