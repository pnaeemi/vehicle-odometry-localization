
%% Vehicle Localization Using Wheel-Based Odometry
% MAN Heavy-Duty Truck
% Localization and Mapping - BME
% Author: Parsa Naeimi

clear;
clc;
close all;

%% 1. Load measurement data

ebc = load('ebc2.mat');
gps = load('gps2.mat');

ebc_matrix = ebc.EBC2;
gps_matrix = gps.GPS2;

%% 2. Wheel speed reconstruction

timestamp = ebc_matrix(:,1);
mean_speed = ebc_matrix(:,3);

leftwheel = ebc_matrix(:,6);
rightwheel = ebc_matrix(:,7);

vl = mean_speed + leftwheel;
vr = mean_speed + rightwheel;

figure;
plot(timestamp, vl, 'b', timestamp, vr, 'r');
grid on;
xlabel('Time [s]');
ylabel('Wheel Speed [km/h]');
legend('Left Wheel', 'Right Wheel');
title('MAN Truck Wheel Speeds');

%% 3. Unit conversion and wheel displacement

vl_ms = vl / 3.6;
vr_ms = vr / 3.6;

dt = diff(timestamp);

W = 2.058; % Rear axle track width [m]

dl = vl_ms(1:end-1) .* dt;
dr = vr_ms(1:end-1) .* dt;

alpha = (dr - dl) / W;

%% 4. Wheel-based odometry

N = length(timestamp);

x = zeros(N,1);
y = zeros(N,1);
theta = zeros(N,1);

for i = 1:length(dl)

    if abs(alpha(i)) < 1e-10

        x(i+1) = x(i) + dl(i)*cos(theta(i));
        y(i+1) = y(i) + dl(i)*sin(theta(i));
        theta(i+1) = theta(i);

    else

        Rs = dl(i) / alpha(i);
        R = Rs + W/2;

        xc = x(i) - R*sin(theta(i));
        yc = y(i) + R*cos(theta(i));

        theta(i+1) = mod(theta(i) + alpha(i), 2*pi);

        x(i+1) = xc + R*sin(theta(i+1));
        y(i+1) = yc - R*cos(theta(i+1));

    end
end

figure;
plot(x, y, 'b');
grid on;
axis equal;
xlabel('X Position [m]');
ylabel('Y Position [m]');
title('Wheel-Based Odometry Trajectory');

%% 5. GPS reference trajectory

gps_time = gps_matrix(:,1);
gps_x = gps_matrix(:,3);
gps_y = gps_matrix(:,4);

figure;
plot(gps_x, gps_y, 'r');
grid on;
axis equal;
xlabel('X Position [m]');
ylabel('Y Position [m]');
title('GPS Reference Trajectory');

%% 6. Temporal synchronization

common_start = max(timestamp(1), gps_time(1));
common_end = min(timestamp(end), gps_time(end));

gps_idx = (gps_time >= common_start) & ...
          (gps_time <= common_end);

gps_time_common = gps_time(gps_idx);
gps_x_common = gps_x(gps_idx);
gps_y_common = gps_y(gps_idx);

odom_x_common = interp1(timestamp, x, gps_time_common);
odom_y_common = interp1(timestamp, y, gps_time_common);

%% 7. Translation to a common origin

gps_x_local = gps_x_common - gps_x_common(1);
gps_y_local = gps_y_common - gps_y_common(1);

odom_x_local = odom_x_common - odom_x_common(1);
odom_y_local = odom_y_common - odom_y_common(1);

figure;
plot(gps_x_local, gps_y_local, 'r');
hold on;
plot(odom_x_local, odom_y_local, 'b');
grid on;
axis equal;
xlabel('X Position [m]');
ylabel('Y Position [m]');
legend('GPS', 'Odometry');
title('Trajectory Comparison Before Rotation');

%% 8. Initial heading alignment

theta_gps = atan2( ...
    gps_y_local(2) - gps_y_local(1), ...
    gps_x_local(2) - gps_x_local(1));

theta_odom = atan2( ...
    odom_y_local(2) - odom_y_local(1), ...
    odom_x_local(2) - odom_x_local(1));

delta_theta = theta_gps - theta_odom;

rotationMatrix = [cos(delta_theta), -sin(delta_theta);
                  sin(delta_theta),  cos(delta_theta)];

odom_local_rot = rotationMatrix * ...
    [odom_x_local'; odom_y_local'];

odom_rot_x = odom_local_rot(1,:)';
odom_rot_y = odom_local_rot(2,:)';

figure;
plot(gps_x_local, gps_y_local, 'r');
hold on;
plot(odom_rot_x, odom_rot_y, 'b');
grid on;
axis equal;
xlabel('X Position [m]');
ylabel('Y Position [m]');
legend('GPS', 'Aligned Odometry');
title('GPS vs. Aligned Odometry Trajectory');

%% 9. Position error analysis

error_x = gps_x_local - odom_rot_x;
error_y = gps_y_local - odom_rot_y;

total_error = sqrt(error_x.^2 + error_y.^2);

mean_error = mean(total_error);
max_error = max(total_error);
final_error = total_error(end);
RMSE = sqrt(mean(total_error.^2));

time_local = gps_time_common - gps_time_common(1);

figure;
plot(time_local, total_error, 'b');
grid on;
xlabel('Time [s]');
ylabel('Position Error [m]');
title('Odometry Position Error over Time');

%% 10. Display evaluation results

fprintf('Matched GPS samples: %d\n', length(total_error));
fprintf('Mean Error: %.2f m\n', mean_error);
fprintf('Maximum Error: %.2f m\n', max_error);
fprintf('Final Error: %.2f m\n', final_error);
fprintf('RMSE: %.2f m\n', RMSE);
