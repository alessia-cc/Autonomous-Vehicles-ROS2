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






% useless for now
% x_left = x_trajectory(left);
% y_left = y_trajectory(left);
% x_right = x_trajectory(right);
% y_right = y_trajectory(right);
% x_straight = x_trajectory(straight);
% y_straight = y_trajectory(straight);

%% DOMANDE

% 1. va bene aver usato per la posizione un filtro con if else come quello che ha fatto?

% 2. cosa significa applicare il control sequence? va bene quella sola riga?

% 3. come valuto quei grafici e come dico qual è il migliore?

% 4. Scegliere il miglior filtro e saper motivarli tutti.

% 5. Spiegare e creare un metodo per troncare i valori = 0 della posizione

% 6. 



% Mean non è smooth ma è il migliore
% Kalman è il migliore e pure smooth




%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%



% %% FROM NOW ON, EVERYTHING IS CLAUDE AND NOTHING ELSE!!!
% %  ADDITIONAL PLOTS AND TABLES (to be appended at the end of the script)
% %  ========================================================================
% %  Use the variables calculated above WITHOUT modifying them.
% %  ========================================================================
% 
% % Colors shared by all figures
% col_blue    = [ 37 125 224]/255;
% col_orange  = [244 114  48]/255;
% col_cyan    = [  0 184 148]/255;
% col_yellow  = [242 166   0]/255;
% col_pink    = [238 127 172]/255;
% col_green   = [  0 138  23]/255;
% col_purple  = [106  76 226]/255;
% col_red     = [236  70  71]/255;
% col_gray    = [0.65 0.65 0.65];
% blue_ramp   = [linspace(0.72,0.03,256)', linspace(0.85,0.18,256)', linspace(0.98,0.40,256)'];
% 
% % Supporting quantities
% N_samples  = length(odomMsgs);
% t_odom     = time_cmd - time_cmd(1);     % time starting from 0 s
% dt_msg     = diff(time_cmd);             % time interval between messages [s]
% dt_samples = [dt_msg, 0];                % duration associated with each sample [s]
% ds_samples = [ds, 0];                    % distance travelled in each sample [m]
% dist_cum   = [0, cumsum(ds)];            % cumulative travelled distance [m]
% 
% % Robot orientation read directly from /odom (quaternion -> yaw)
% yaw_odom = zeros(1, N_samples);
% for k = 1:N_samples
%     q = odomMsgs{k}.pose.pose.orientation;
%     yaw_odom(k) = atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y^2 + q.z^2));
% end
% 
% 
% %% N1. Trajectory: start, end, heading direction and velocity
% % Equally spaced arrows in distance (not time), avoiding clustering when stationary
% ticks     = linspace(0, dist_cum(end), 27);
% ticks     = ticks(2:end-1);
% arrow_idx = arrayfun(@(d) find(dist_cum >= d, 1), ticks);
% side      = max(max(x_trajectory) - min(x_trajectory), max(y_trajectory) - min(y_trajectory));
% arrow_len = 0.04 * side;
% 
% figure('Name', 'N1 - Trajectory', 'Position', [80 80 1200 520]);
% tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
% 
% nexttile;
% scatter(x_trajectory, y_trajectory, 14, t_odom, 'filled');
% hold on;
% quiver(x_trajectory(arrow_idx), y_trajectory(arrow_idx), ...
%        arrow_len*cos(yaw_odom(arrow_idx)), arrow_len*sin(yaw_odom(arrow_idx)), 0, ...
%        'Color', 'k', 'LineWidth', 1.1, 'MaxHeadSize', 0.8);
% h_start = plot(x_trajectory(1), y_trajectory(1), 'o', 'MarkerSize', 12, ...
%                'MarkerFaceColor', col_green, 'MarkerEdgeColor', 'k');
% h_end   = plot(x_trajectory(end), y_trajectory(end), 's', 'MarkerSize', 12, ...
%                'MarkerFaceColor', col_red, 'MarkerEdgeColor', 'k');
% colormap(gca, blue_ramp);
% cb = colorbar;
% cb.Label.String = 'Time [s]';
% legend([h_start, h_end], {'Start', 'End'}, 'Location', 'best');
% axis equal; grid on;
% xlabel('x [m]'); ylabel('y [m]');
% title('Path over time (arrows = robot heading)');
% 
% nexttile;
% scatter(x_trajectory, y_trajectory, 14, vel, 'filled');
% colormap(gca, blue_ramp);
% cb = colorbar;
% cb.Label.String = 'Linear velocity [m/s]';
% axis equal; grid on;
% xlabel('x [m]'); ylabel('y [m]');
% title('Path coloured by speed');
% 
% 
% %% N2. All raw twist components (same scale for each row)
% signals  = {x_vel, y_vel, z_vel, x_ang_vel, y_ang_vel, z_ang_vel};
% labels   = {'Linear x [m/s]', 'Linear y [m/s]', 'Linear z [m/s]', ...
%             'Angular x [rad/s]', 'Angular y [rad/s]', 'Angular z [rad/s]'};
% lim_lin = 1.1 * max([abs(x_vel), abs(y_vel), abs(z_vel), 1e-3]);
% lim_ang = 1.1 * max([abs(x_ang_vel), abs(y_ang_vel), abs(z_ang_vel), 1e-3]);
% 
% figure('Name', 'N2 - Twist Components', 'Position', [80 80 1200 600]);
% tl = tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
% for k = 1:6
%     nexttile;
%     plot(t_odom, signals{k}, 'Color', col_blue, 'LineWidth', 1.2);
%     grid on;
%     if k <= 3
%         ylim([-lim_lin lim_lin]);
%     else
%         ylim([-lim_ang lim_ang]);
%     end
%     title(labels{k});
% end
% xlabel(tl, 'Time [s]');
% title(tl, 'Raw /odom twist components (same scale for each row)');
% 
% ComponentTable = table(labels', cellfun(@min, signals)', cellfun(@max, signals)', ...
%     cellfun(@std, signals)', 'VariableNames', {'Component', 'Min', 'Max', 'Std_dev'});
% disp('=== TWIST COMPONENTS ===');
% disp(ComponentTable);
% 
% 
% %% N3. Travelled distance and orientation over time
% figure('Name', 'N3 - Distance and Orientation', 'Position', [80 80 1100 750]);
% tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
% 
% ax1 = nexttile;
% plot(t_odom, dist_cum, 'Color', col_blue, 'LineWidth', 2);
% grid on;
% ylabel('Distance [m]');
% title('Travelled distance (flat sections = no translation)');
% 
% ax2 = nexttile;
% plot(t_odom, rad2deg(unwrap(yaw_odom)), 'Color', col_purple, 'LineWidth', 2);
% grid on;
% ylabel('Yaw [deg]');
% title('Continuous heading (increasing = left turn, decreasing = right turn)');
% 
% ax3 = nexttile;
% plot(t_odom(1:end-1), rad2deg(theta), '.', 'Color', col_orange, 'MarkerSize', 7);
% hold on;
% plot(t_odom, rad2deg(yaw_odom), '.', 'Color', col_blue, 'MarkerSize', 7);
% grid on;
% ylabel('Heading [deg]'); xlabel('Time [s]');
% legend('atan2(dy, dx)', 'Yaw from quaternion', 'Location', 'best');
% title('Heading from positions vs heading from odometry');
% 
% linkaxes([ax1 ax2 ax3], 'x');
% 
% 
% %% N4. dtheta diagnostics: jumps caused by the 0 <-> 2*pi transition
% dtheta_corrected = atan2(sin(diff(theta)), cos(diff(theta)));   % wrapped to [-pi, pi]
% jump_idx         = find(abs(dtheta) > pi);
% 
% figure('Name', 'N4 - dtheta Diagnostics', 'Position', [80 80 1100 550]);
% tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
% 
% ax1 = nexttile;
% plot(t_odom(2:end-1), rad2deg(dtheta), 'Color', col_blue);
% hold on;
% plot(t_odom(jump_idx + 1), rad2deg(dtheta(jump_idx)), 'o', 'Color', col_red, 'LineWidth', 1.5);
% grid on;
% ylabel('\Delta\theta [deg]');
% title(sprintf('diff(theta\\_wrapped): %d jumps larger than 180 deg (circles)', numel(jump_idx)));
% 
% ax2 = nexttile;
% plot(t_odom(2:end-1), rad2deg(dtheta_corrected), 'Color', col_blue);
% grid on;
% ylabel('\Delta\theta [deg]'); xlabel('Time [s]');
% title('Same quantity with the difference wrapped to [-180, 180] deg');
% 
% linkaxes([ax1 ax2], 'x');
% 
% 
% %% N5. /odom sampling quality
% figure('Name', 'N5 - Sampling', 'Position', [80 80 1100 420]);
% tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
% 
% nexttile;
% plot(t_odom(2:end), 1000*dt_msg, '.', 'Color', col_blue);
% yline(1000*mean(dt_msg), '--k', 'Mean');
% grid on;
% xlabel('Time [s]'); ylabel('\Delta t [ms]');
% title('Time between consecutive messages');
% 
% nexttile;
% histogram(1000*dt_msg, 40, 'FaceColor', col_blue);
% grid on;
% xlabel('\Delta t [ms]'); ylabel('Count');
% title('Distribution of \Delta t');
% 
% SamplingTable = table(1000*mean(dt_msg), 1000*std(dt_msg), 1000*min(dt_msg), ...
%     1000*max(dt_msg), 1/mean(dt_msg), ...
%     'VariableNames', {'Mean_dt_ms', 'Std_dt_ms', 'Min_dt_ms', 'Max_dt_ms', 'Mean_freq_Hz'});
% disp('=== SAMPLING ===');
% disp(SamplingTable);
% 
% 
% %% N6. Motion phases (based on velocities, using thresholds)
% threshold_v = 0.01;     % [m/s]   below this threshold there is no translation
% threshold_w = 0.05;     % [rad/s] below this threshold there is no rotation
% 
% translates = vel > threshold_v;
% rotates    = abs(z_ang_vel) > threshold_w;
% 
% phase = ones(1, N_samples);                         % 1 = stopped
% phase(translates & ~rotates) = 2;                  % 2 = straight
% phase(translates & z_ang_vel >  threshold_w) = 3;  % 3 = turning left
% phase(translates & z_ang_vel < -threshold_w) = 4;  % 4 = turning right
% phase(~translates & rotates) = 5;                  % 5 = spinning in place
% 
% phase_names = {'Stopped', 'Straight', 'Turn left', 'Turn right', 'Spin in place'};
% phase_colors = [col_gray; col_blue; col_red; col_green; col_purple];
% 
% motion_idx = find(translates | rotates);
% motion_start = t_odom(motion_idx(1));
% motion_end   = t_odom(motion_idx(end));
% 
% figure('Name', 'N6 - Motion Phases', 'Position', [80 80 1200 750]);
% tiledlayout(2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
% 
% nexttile([1 2]);
% scatter(t_odom, phase, 18, phase_colors(phase, :), 'filled');
% xline(motion_start, '--k', 'Motion starts');
% xline(motion_end, '--k', 'Motion ends');
% yticks(1:5); yticklabels(phase_names); ylim([0.5 5.5]);
% grid on;
% xlabel('Time [s]');
% title('Timeline of motion phases');
% 
% nexttile;
% hold on;
% for k = 1:5
%     plot([x_trajectory(phase == k), nan], [y_trajectory(phase == k), nan], '.', ...
%          'Color', phase_colors(k, :), 'MarkerSize', 9);
% end
% axis equal; grid on;
% xlabel('x [m]'); ylabel('y [m]');
% legend(phase_names, 'Location', 'best');
% title('Path coloured by phase');
% 
% nexttile;
% scatter(z_ang_vel, vel, 14, phase_colors(phase, :), 'filled');
% xline(threshold_w, ':k'); xline(-threshold_w, ':k'); yline(threshold_v, ':k');
% grid on;
% xlabel('Angular z [rad/s]'); ylabel('Linear velocity [m/s]');
% title('Which (v, \omega) combinations were used');
% 
% phase_duration   = zeros(5, 1);
% phase_distance = zeros(5, 1);
% for k = 1:5
%     phase_duration(k) = sum(dt_samples(phase == k));
%     phase_distance(k) = sum(ds_samples(phase == k));
% end
% PhaseTable = table(phase_names', phase_duration, 100*phase_duration/sum(phase_duration), phase_distance, ...
%     'VariableNames', {'Phase', 'Duration_s', 'Time_percentage', 'Distance_m'});
% disp('=== MOTION PHASES ===');
% disp(PhaseTable);
% fprintf('The robot moves from t = %.2f s to t = %.2f s (out of %.2f s total).\n\n', ...
%         motion_start, motion_end, t_odom(end));
% if any(x_vel < -threshold_v)
%     fprintf(['WARNING: x_vel contains negative values (reverse motion), but vel = sqrt(...) ' ...
%              'makes them positive.\n\n']);
% end
% 
% 
% %% N7. Filter comparison: performance metrics
% % Note: vel_gaussian uses smoothdata without a specified method, so it uses
% % the default moving average method.
% filter_names = {'Sgolay', 'Gaussian (smoothdata default)', 'Butterworth', ...
%                 'Moving mean', 'Moving median', 'Kalman'};
% filtered_v = {vel_sgolay, vel_gaussian, vel_butter, vel_mean, vel_med, vel_kalman};
% filtered_w = {ang_vel_sgolay, ang_vel_gaussian, ang_vel_butter, ang_vel_mean, ...
%               ang_vel_med, ang_vel_kalman};
% filter_colors = [col_blue; col_orange; col_cyan; col_yellow; col_pink; col_purple];
% 
% rmse_v = zeros(6,1); smooth_v = zeros(6,1); delay_v_ms = zeros(6,1);
% rmse_w = zeros(6,1); smooth_w = zeros(6,1); delay_w_ms = zeros(6,1);
% for k = 1:6
%     % RMSE relative to raw data: measures how much the filter deviates,
%     % NOT how accurate it is.
%     rmse_v(k) = sqrt(mean((filtered_v{k} - vel).^2));
%     rmse_w(k) = sqrt(mean((filtered_w{k} - z_ang_vel).^2));
%     % Reduction in sample-to-sample variations (higher = smoother)
%     smooth_v(k) = 100 * (1 - std(diff(filtered_v{k})) / std(diff(vel)));
%     smooth_w(k) = 100 * (1 - std(diff(filtered_w{k})) / std(diff(z_ang_vel)));
%     % Delay relative to raw data (positive = filtered signal arrives later)
%     delay_v_ms(k) = 1000 * mean(dt_msg) * ...
%         finddelay(vel - mean(vel), filtered_v{k} - mean(filtered_v{k}), 50);
%     delay_w_ms(k) = 1000 * mean(dt_msg) * ...
%         finddelay(z_ang_vel - mean(z_ang_vel), filtered_w{k} - mean(filtered_w{k}), 50);
% end
% 
% FilterTable = table(filter_names', rmse_v, smooth_v, delay_v_ms, rmse_w, smooth_w, delay_w_ms, ...
%     'VariableNames', {'Filter', 'RMSE_v', 'Smoothing_v_percent', 'Delay_v_ms', ...
%                       'RMSE_w', 'Smoothing_w_percent', 'Delay_w_ms'});
% disp('=== FILTER COMPARISON ===');
% disp(FilterTable);
% 
% 
% %% N8. Filter comparison: zoom on transitions, one filter per subplot
% % Linear velocity: first start
% k_v = find(vel > 0.5*max(vel), 1);
% window_v = t_odom(k_v) + [-1.5 2.5];
% 
% figure('Name', 'N8a - Linear Velocity Zoom', 'Position', [80 80 1200 600]);
% tl = tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
% for k = 1:6
%     nexttile;
%     plot(t_odom, vel, 'k', 'LineWidth', 1);
%     hold on;
%     plot(t_odom, filtered_v{k}, 'Color', filter_colors(k, :), 'LineWidth', 2);
%     xlim(window_v); grid on;
%     title(sprintf('%s (delay %.0f ms)', filter_names{k}, delay_v_ms(k)));
%     if k == 1
%         legend('Raw', 'Filtered', 'Location', 'best');
%     end
% end
% xlabel(tl, 'Time [s]'); ylabel(tl, 'Linear velocity [m/s]');
% title(tl, 'Zoom on the first start');
% 
% % Angular velocity: first significant turn
% k_w = find(abs(z_ang_vel) > 0.5*max(abs(z_ang_vel)), 1);
% window_w = t_odom(k_w) + [-1.5 2.5];
% 
% figure('Name', 'N8b - Angular Velocity Zoom', 'Position', [80 80 1200 600]);
% tl = tiledlayout(2, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
% for k = 1:6
%     nexttile;
%     plot(t_odom, z_ang_vel, 'k', 'LineWidth', 1);
%     hold on;
%     plot(t_odom, filtered_w{k}, 'Color', filter_colors(k, :), 'LineWidth', 2);
%     xlim(window_w); grid on;
%     title(sprintf('%s (delay %.0f ms)', filter_names{k}, delay_w_ms(k)));
%     if k == 1
%         legend('Raw', 'Filtered', 'Location', 'best');
%     end
% end
% xlabel(tl, 'Time [s]'); ylabel(tl, 'Angular velocity [rad/s]');
% title(tl, 'Zoom on the first significant turn');
% 
% 
% %% N9. Verification: which control sequence best reconstructs the trajectory?
% % Ideal kinematic integration (unicycle model) of (v, w), starting from the
% % initial pose provided by /odom. This is not a Gazebo simulation: it does
% % not include the robot dynamics.
% test_names = [{'Raw'}, filter_names];
% test_v = [{vel}, filtered_v];
% test_w = [{z_ang_vel}, filtered_w];
% test_colors = [col_gray; filter_colors];
% n_tests = numel(test_names);
% 
% x_reconstructed = zeros(n_tests, N_samples);
% y_reconstructed = zeros(n_tests, N_samples);
% final_yaw_error = zeros(n_tests, 1);
% for k = 1:n_tests
%     th_reconstructed = yaw_odom(1) + [0, cumsum(test_w{k}(1:end-1) .* dt_msg)];
%     th_mean = th_reconstructed(1:end-1) + test_w{k}(1:end-1) .* dt_msg / 2;
%     x_reconstructed(k, :) = x_trajectory(1) + [0, cumsum(test_v{k}(1:end-1) .* cos(th_mean) .* dt_msg)];
%     y_reconstructed(k, :) = y_trajectory(1) + [0, cumsum(test_v{k}(1:end-1) .* sin(th_mean) .* dt_msg)];
%     final_yaw_error(k) = rad2deg(atan2(sin(th_reconstructed(end) - yaw_odom(end)), ...
%                                        cos(th_reconstructed(end) - yaw_odom(end))));
% end
% position_error = sqrt((x_reconstructed - x_trajectory).^2 + (y_reconstructed - y_trajectory).^2);
% 
% figure('Name', 'N9 - Reconstructed Trajectories', 'Position', [80 80 1200 520]);
% tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
% 
% nexttile;
% plot(x_trajectory, y_trajectory, 'k', 'LineWidth', 3);
% hold on;
% for k = 1:n_tests
%     plot(x_reconstructed(k, :), y_reconstructed(k, :), 'Color', test_colors(k, :), 'LineWidth', 1.3);
% end
% axis equal; grid on;
% xlabel('x [m]'); ylabel('y [m]');
% legend([{'Odometry'}, test_names], 'Location', 'best');
% title('Odometry vs trajectory reconstructed from (v, \omega)');
% 
% nexttile;
% hold on;
% for k = 1:n_tests
%     plot(t_odom, position_error(k, :), 'Color', test_colors(k, :), 'LineWidth', 1.5);
% end
% grid on;
% xlabel('Time [s]'); ylabel('Position error [m]');
% legend(test_names, 'Location', 'best');
% title('Position error over time');
% 
% ReplayTable = table(test_names', position_error(:, end), mean(position_error, 2), ...
%     max(position_error, [], 2), final_yaw_error, ...
%     'VariableNames', {'Sequence', 'Final_error_m', 'Mean_error_m', ...
%                       'Max_error_m', 'Final_yaw_error_deg'});
% disp('=== TRAJECTORY RECONSTRUCTION ===');
% disp(ReplayTable);
