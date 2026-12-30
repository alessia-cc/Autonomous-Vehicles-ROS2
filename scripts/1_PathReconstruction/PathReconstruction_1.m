%% Introduction
% Alessia Cecchini | Politecnico di Milano 
% Autonomous Vehicles 

clear all 
close all
clc


%% Import the bag
bagFolder = ""; % folder with metadata.yaml + *.mcap
bag = ros2bagreader(bagFolder);
% With this code, we select the bag that we need. 


%% Select the topic (i.e. "/odom"); read messages as struct (i.e. raggruppatore di variabili => put all together)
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
figure(Color = "w", Name = "Robot trajectory");
hold on;
plot(x_trajectory, y_trajectory, LineWidth = 2.5, Color = "#1F4E9A", DisplayName = "Trajectory");
plot(x_trajectory(1), y_trajectory(1), "o", MarkerSize = 10, LineWidth = 1.5, ...
    MarkerEdgeColor = "k", MarkerFaceColor = "#2CA02C", DisplayName = "Start");
plot(x_trajectory(end), y_trajectory(end), "s", MarkerSize = 11, LineWidth = 1.5, ...
    MarkerEdgeColor = "k", MarkerFaceColor = "#D62728", DisplayName = "End");
hold off;

grid on;
box on;
axis equal;
axis padded;

set(gca, Color = "w", XColor = "k", YColor = "k", GridColor = "k", GridAlpha = 0.15, ...
    FontSize = 12, LineWidth = 1);
title("Robot trajectory", FontSize = 15, Color = "k");
xlabel("x [m]");
ylabel("y [m]");
legend(Location = "bestoutside", Color = "w", TextColor = "k", EdgeColor = "#BFBFBF");

%% Plot the animation
figure(Color = "w", Name = "Robot trajectory animation");
hold on;
plot(x_trajectory, y_trajectory, LineWidth = 2.5, Color = "#1F4E9A", DisplayName = "Trajectory");
plot(x_trajectory(1), y_trajectory(1), "o", MarkerSize = 10, LineWidth = 1.5, ...
    MarkerEdgeColor = "k", MarkerFaceColor = "#2CA02C", DisplayName = "Start");
plot(x_trajectory(end), y_trajectory(end), "s", MarkerSize = 11, LineWidth = 1.5, ...
    MarkerEdgeColor = "k", MarkerFaceColor = "#D62728", DisplayName = "End");
robotMarker = plot(x_trajectory(2460), y_trajectory(2460), "o", MarkerSize = 12, LineWidth = 1.5, ...
    MarkerEdgeColor = "k", MarkerFaceColor = "#FF9F1C", DisplayName = "Robot");

grid on;
box on;
axis equal;
axis padded;

set(gca, Color = "w", XColor = "k", YColor = "k", GridColor = "k", GridAlpha = 0.15, ...
    FontSize = 12, LineWidth = 1);
title("Robot trajectory animation", FontSize = 15, Color = "k");
xlabel("x [m]");
ylabel("y [m]");
legend(Location = "bestoutside", Color = "w", TextColor = "k", EdgeColor = "#BFBFBF", AutoUpdate = "off");

for i = 1:250:length(x_trajectory)
    set(robotMarker, XData = x_trajectory(i), YData = y_trajectory(i));
    drawnow;
    pause(0.05);
end
hold off;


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
dtheta = wrapToPi(diff(theta));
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
    if ismember(i-1, left)
        color_matrix(i, :) = [1, 0, 0];  % left (red)
    elseif ismember(i-1, right)
        color_matrix(i, :) = [0, 1, 0];  % right (green)
    elseif ismember(i-1, straight)
        color_matrix(i, :) = [0, 0, 1];  % straight (blue)
    else
        color_matrix(i, :) = [1, 0, 1];  % other
    end
end


%% Plot the figure considering the colors and the trajectories
% Define the plot considering different colors
base_colors = [1 0 0; 0 1 0; 0 0 1; 1 0 1];
new_colors = [0.84 0.15 0.16; 0.17 0.63 0.17; 0.12 0.31 0.60; 1.00 0.62 0.11];
[~, color_index] = ismember(color_matrix, base_colors, "rows");

figure(Color = "w", Name = "Segmentation behavior");
scatter(x_trajectory, y_trajectory, 20, new_colors(color_index, :), "filled"); % in the last point, there exists a different color.
grid on;
box on;
axis equal;
axis padded;
set(gca, Color = "w", XColor = "k", YColor = "k", GridColor = "k", GridAlpha = 0.15, ...
    FontSize = 12, LineWidth = 1);
title("Segmentation behavior", FontSize = 15, Color = "k");
xlabel("x [m]");
ylabel("y [m]");
% Legend of the plot (I created it from scratch with Gemini)
hold on;
h1 = plot(nan, nan, '.', 'Color', new_colors(1, :), 'MarkerSize', 20);
h2 = plot(nan, nan, '.', 'Color', new_colors(2, :), 'MarkerSize', 20);
h3 = plot(nan, nan, '.', 'Color', new_colors(3, :), 'MarkerSize', 20);
h4 = plot(nan, nan, '.', 'Color', new_colors(4, :), 'MarkerSize', 20);
legend([h1, h2, h3, h4], {'Left', 'Right', 'Straight', 'Others'}, ...
    Location = "bestoutside", Color = "w", TextColor = "k", EdgeColor = "#BFBFBF");
hold off;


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


%% Define cmd_vel and represent the final plot


% Butterworth filter
% We chose fc = 2 as it falls from fc = 2
fs = 1 / mean(diff(time_cmd)); 
fc = 2;
[b, a] = butter(2, fc/(fs/2), 'low'); 
vel_butter = filtfilt(b, a, vel); 

% Define the thresholds
v_th = 0.01;
w_th = 0.05;

% Apply the Butterworth filter
v_final = filtfilt(b, a, x_vel);
w_final = filtfilt(b, a, z_ang_vel);

% Apply the threshold to left, right and straight
idx_left     = w_final >  w_th;
idx_right    = w_final < -w_th;
idx_straight = abs(w_final) <= w_th & abs(v_final) >  v_th;
idx_stopped  = abs(w_final) <= w_th & abs(v_final) <= v_th;

% Define the plot of the segmentation behavior 
figure(Color = "w", Name = "Segmentation behavior - final");
hold on;
plot(x_trajectory, y_trajectory, Color = [0.75 0.75 0.75], HandleVisibility = "off");
scatter(x_trajectory(idx_left), y_trajectory(idx_left), 20, [0.84 0.15 0.16], "filled", DisplayName = "Left");
scatter(x_trajectory(idx_right), y_trajectory(idx_right), 20, [0.17 0.63 0.17], "filled", DisplayName = "Right");
scatter(x_trajectory(idx_straight), y_trajectory(idx_straight), 20, [0.12 0.31 0.60], "filled", DisplayName = "Straight");
scatter(x_trajectory(idx_stopped), y_trajectory(idx_stopped), 20, [1.00 0.62 0.11], "filled", DisplayName = "Stopped");
hold off;
grid on;
box on;
axis equal;
axis padded;
set(gca, Color = "w", XColor = "k", YColor = "k", GridColor = "k", GridAlpha = 0.15, ...
    FontSize = 12, LineWidth = 1);
title("Segmentation behavior", FontSize = 15, Color = "k");
xlabel("x [m]");
ylabel("y [m]");
legend(Location = "bestoutside", Color = "w", TextColor = "k", EdgeColor = "#BFBFBF");

% Define the cmd_vel
t_final = time_cmd - time_cmd(1);
control_sequence_final = table(t_final(:), v_final(:), w_final(:), 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'});

% Define the plots for velocity and angular velocity
figure(Color = "w", Name = "Estimated cmd_vel - final");
subplot(2, 1, 1);
plot(t_final, x_vel, 'k', t_final, v_final, 'r', LineWidth = 1.2);
grid on;
xlabel("Time [s]");
ylabel("Linear x [m/s]");
title("Estimated linear velocity");
legend("Raw", "Butterworth", Location = "best");
subplot(2, 1, 2);
plot(t_final, z_ang_vel, 'k', t_final, w_final, 'r', LineWidth = 1.2);
grid on;
xlabel("Time [s]");
ylabel("Angular z [rad/s]");
title("Estimated angular velocity");
legend("Raw", "Butterworth", Location = "best");


%% Apply the filters
% Apply a filter to the velocity and angular velocity (I applied many different filters)
vel_sgolay = smoothdata(vel, 'sgolay');
vel_gaussian = smoothdata(vel, 'gaussian');
vel_mean = movmean(vel, 5);
vel_med = movmedian(vel, 5);
vel_gauss = smoothdata(vel, 'gaussian', 5);


% Apply a filter to the angular velocity (I applied many different filters)
ang_vel_sgolay = smoothdata(z_ang_vel, 'sgolay');
ang_vel_gaussian = smoothdata(z_ang_vel, 'gaussian');
ang_vel_mean = movmean(z_ang_vel, 5);
ang_vel_med = movmedian(z_ang_vel, 5);
ang_vel_gauss = smoothdata(z_ang_vel, 'gaussian', 5);

% Butterworth filter

% To find the correct the value of fc to choose
N_fft = length(x_vel);
f = (0:N_fft-1)*(fs/N_fft);
P_vel = abs(fft(x_vel - mean(x_vel))).^2 / N_fft;
figure; 
semilogy(f(1:floor(N_fft/2)), P_vel(1:floor(N_fft/2)));
title("PSD")
xlabel('Frequency [Hz]'); 
ylabel('Power'); 
grid on;

% We chose fc = 2 as it falls from fc = 2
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
dtt = mean(diff(time_cmd));
Q_vel = ((0.5 / 3) * dtt)^2; % Covariance noise of process.
R_vel = 10 * Q_vel; % Covariance noise of measure.

Q_ang = ((1.5 / 3) * dtt)^2; % Covariance noise of process.
R_ang = 10 * Q_ang; % Covariance noise of measure.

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
control_sequence_sgolay = table(time_cmd(:), vel_sgolay(:), ang_vel_sgolay(:), 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'});
control_sequence_gaussian = table(time_cmd(:), vel_gaussian(:), ang_vel_gaussian(:), 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'});
control_sequence_moving_average = table(time_cmd(:), vel_mean(:), ang_vel_mean(:), 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'});
control_sequence_median = table(time_cmd(:), vel_med(:), ang_vel_med(:), 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'});
control_sequence_kalman = table(time_cmd(:), vel_kalman(:), ang_vel_kalman(:), 'VariableNames', {'Time_s', 'Linear_X', 'Angular_Z'});

%% Plot the velocity figures
figure(Color = "w", Name = "Velocity", Position = [100 100 1100 500]);
% Sgolay
plot(time_cmd, vel_sgolay, '-', Color = "#0072B2", LineWidth = 1.8)
% Gaussian
hold on
plot(time_cmd, vel_gaussian, '--', Color = "#D55E00", LineWidth = 1.8)
% Butter
hold on
plot(time_cmd, vel_butter, '-', Color = "#009E73", LineWidth = 1.8)
% Mean
hold on
plot(time_cmd, vel_mean, ':', Color = "#E69F00", LineWidth = 2.2)
% Median
hold on
plot(time_cmd, vel_med, '-.', Color = "#CC79A7", LineWidth = 1.8)
% Kalman
hold on
plot(time_cmd, vel_kalman, '-', Color = "#7B3FB5", LineWidth = 1.8)
% Real plot
hold on
plot(time_cmd, vel, '-', Color = [0 0 0 0.35], LineWidth = 1)
xlabel("Time [s]")
ylabel("Velocity [m/s]")
title("Velocity behavior WITH and WITHOUT filter", FontSize = 15, Color = "k")
grid on;
box on;
axis tight;
set(gca, Color = "w", XColor = "k", YColor = "k", GridColor = "k", GridAlpha = 0.15, ...
    FontSize = 12, LineWidth = 1);
legend("Sgolay", "Gaussian", "Butter", "Mean", "Median", "Kalman", "Real", ...
    Location = "bestoutside", Color = "w", TextColor = "k", EdgeColor = "#BFBFBF")
% legend("Sgolay", "Gaussian", "Mean", "Median", "Real", "Kalman", Location="best")

%% Plot the angular velocity figures
figure(Color = "w", Name = "Angular velocity", Position = [100 100 1100 500]);
% Sgolay
plot(time_cmd, ang_vel_sgolay, '-', Color = "#0072B2", LineWidth = 1.8)
% Gaussian
hold on
plot(time_cmd, ang_vel_gaussian, '--', Color = "#D55E00", LineWidth = 1.8)
% Butter
hold on
plot(time_cmd, ang_vel_butter, '-', Color = "#009E73", LineWidth = 1.8)
% Mean
hold on
plot(time_cmd, ang_vel_mean, ':', Color = "#E69F00", LineWidth = 2.2)
% Median
hold on
plot(time_cmd, ang_vel_med, '-.', Color = "#CC79A7", LineWidth = 1.8)
% Kalman
hold on
plot(time_cmd, ang_vel_kalman, '-', Color = "#7B3FB5", LineWidth = 1.8)
% Real plot
hold on
plot(time_cmd, z_ang_vel, '-', Color = [0 0 0 0.35], LineWidth = 1)
xlabel("Time [s]")
ylabel("Angular velocity [rad/s]")
title("Angular velocity behavior WITH and WITHOUT filter", FontSize = 15, Color = "k")
grid on;
box on;
axis tight;
set(gca, Color = "w", XColor = "k", YColor = "k", GridColor = "k", GridAlpha = 0.15, ...
    FontSize = 12, LineWidth = 1);
legend("Sgolay", "Gaussian", "Butter", "Mean", "Median", "Kalman", "Real", ...
    Location = "bestoutside", Color = "w", TextColor = "k", EdgeColor = "#BFBFBF")
% legend("Sgolay", "Gaussian", "Mean", "Median", "Real", "Kalman", Location="best")


%% Save the control sequences as a .csv file 

% Write the MATLAB table to a standard .csv file 
% This creates a clean CSV with headers, easily readable by a ROS 2 Python node (pandas or csv module)
% writetable(control_sequence_kalman, 'control_sequence_kalman.csv'); % as we already have the table, we save the table as it is.


%% EXTRA A - STEP 2: REPLAY DI /cmd_vel IN GAZEBO

% Impose that everything starts from zero
t_seq = control_sequence_kalman.Time_s - control_sequence_kalman.Time_s(1);

% Initialize the writer for the new bag
bagPath = "";
if isfolder(bagPath)
    rmdir(bagPath, 's');
end
writer = ros2bagwriter(bagPath);
velMsg = ros2message("geometry_msgs/Twist");

% Write iteratively the bag commands 
for i = 1:height(control_sequence_kalman)
    velMsg.linear.x = control_sequence_kalman.Linear_X(i);
    velMsg.angular.z = control_sequence_kalman.Angular_Z(i);

    % Write the message by associating it the exact timestamp (in seconds)
    write(writer, "/cmd_vel", t_seq(i), velMsg);
end

% Close and save the file in the bag
% clear writer; 
delete(writer);

