%% test.m - Load the simulated sensor data produced by sim_sensors.m
clear; clc;

if isMATLABReleaseOlderThan("R2025a")
    % Older versions: set dark defaults by hand
    bg = [0.12 0.12 0.12];  ax = [0.16 0.16 0.16];  fg = [0.85 0.85 0.85];
    set(groot, 'defaultFigureColor', bg, ...
               'defaultAxesColor', ax, ...
               'defaultAxesXColor', fg, 'defaultAxesYColor', fg, 'defaultAxesZColor', fg, ...
               'defaultAxesGridColor', [0.6 0.6 0.6], ...
               'defaultTextColor', fg, ...
               'defaultLegendColor', ax, 'defaultLegendTextColor', fg, ...
               'defaultLegendEdgeColor', [0.4 0.4 0.4]);
else
    % R2025a and newer: built-in dark theme
    set(groot, 'defaultFigureTheme', 'dark');
end


if ~isfile('sim_data.mat')
    error('sim_data.mat not found - run sim_sensors.m first.');
end

load('sim_data.mat', 'truth', 'meas');

% truth : ground truth at 1 kHz (t, V, w_wheel, theta_wheel, i, v, a, wz, x, y, yaw, f_imu)
% meas.enc : encoders, 100 Hz  (t, counts, w_wheel)       columns = [left right]
% meas.cur : currents, 1 kHz   (t, adc_raw, i)            columns = [left right]
% meas.imu : MPU6050, 200 Hz   (t, acc [ax ay az], gyro_z)

%% encoder
data=meas.enc;
t=data.t;
counts=data.counts;
w_wheel=data.w_wheel;

% left
left_count=counts(:,1);

% right
right_count=counts(:,2);

r = 0.065/2; %wheel radius

%% params
tau=t(2)-t(1);
GearRatio=90;
WheelDistance=0.22;
PulsePerMotorRev=11;
counts_per_rev=4*PulsePerMotorRev*GearRatio;
left_count=left_count/(counts_per_rev)*2*pi;
right_count=right_count/(counts_per_rev)*2*pi;

figure(1);clf;hold on;grid on;title("Data");legend("show");

left_diff_count=zeros(size(t));
left_theta=zeros(size(t));
left_w=zeros(size(t));
left_v=zeros(size(t));

right_diff_count=zeros(size(t));
right_theta=zeros(size(t));
right_w=zeros(size(t));
right_v=zeros(size(t));

y_robot=zeros(size(t));
x_robot=zeros(size(t));
vy_robot=zeros(size(t));
vx_robot=zeros(size(t));
v_robot=zeros(size(t));
yaw_robot=zeros(size(t));
yaw_robot_clamped=zeros(size(t));
turn_robot=zeros(size(t));
distance_traveled=zeros(size(t));
%% kalman params
sigma_a=1/2;
% sigma_a=5;

q = 2*pi/counts_per_rev;
R  = q^2/12;

left_v_kalman=zeros(size(t));
left_w_kalman=zeros(size(t));
left_theta_kalman=zeros(size(t));
q11_l = sigma_a^2*tau^4/4;
q12_l = sigma_a^2*tau^3/2;
q22_l = sigma_a^2*tau^2;
p11_l=R;
p12_l=0;
p22_l=1;

right_v_kalman=zeros(size(t));
right_w_kalman=zeros(size(t));
right_theta_kalman=zeros(size(t));
q11_r = sigma_a^2*tau^4/4;
q12_r = sigma_a^2*tau^3/2;
q22_r = sigma_a^2*tau^2;
p11_r=R;
p12_r=0;
p22_r=1;

for i=1:length(t)
    if i>1
        left_theta(i)=left_count(i);
        left_diff_count(i)=left_theta(i)-left_theta(i-1);
        left_w(i)=left_diff_count(i)/tau;
        left_v(i)=left_w(i)*r;

        right_theta(i)=right_count(i);
        right_diff_count(i)=right_theta(i)-right_theta(i-1);
        right_w(i)=right_diff_count(i)/tau;
        right_v(i)=right_w(i)*r;


        %% kalman left w
        left_theta_prior=left_theta_kalman(i-1)+tau*left_w_kalman(i-1);
        left_w_prior=left_w_kalman(i-1);
        p11_prior=p11_l+2*tau*p12_l+tau^2*p22_l+q11_l;
        p12_prior=p12_l+tau*p22_l+q12_l;
        p22_prior=p22_l+q22_l;

        e=left_theta(i)-left_theta_prior;
        S  = p11_prior + R;
        K1 = p11_prior / S;
        K2 = p12_prior / S;

        left_theta_kalman(i) = left_theta_prior + K1*e;
        left_w_kalman(i)= left_w_prior + K2*e;

        p11_l = (1 - K1)*p11_prior;
        p12_l = (1 - K1)*p12_prior;
        p22_l = p22_prior - K2*p12_prior;
        %% kalman right w
        right_theta_prior=right_theta_kalman(i-1)+tau*right_w_kalman(i-1);
        right_w_prior=right_w_kalman(i-1);
        p11_prior=p11_r+2*tau*p12_r+tau^2*p22_r+q11_r;
        p12_prior=p12_r+tau*p22_r+q12_r;
        p22_prior=p22_r+q22_r;

        e=right_theta(i)-right_theta_prior;
        S  = p11_prior + R;
        K1 = p11_prior / S;
        K2 = p12_prior / S;

        right_theta_kalman(i) = right_theta_prior + K1*e;
        right_w_kalman(i)= right_w_prior + K2*e;

        p11_r = (1 - K1)*p11_prior;
        p12_r = (1 - K1)*p12_prior;
        p22_r = p22_prior - K2*p12_prior;

        %% from kalman
        left_v_kalman(i)=left_w_kalman(i)*r;
        right_v_kalman(i)=right_w_kalman(i)*r;


        v_robot(i)=0.5*right_v_kalman(i)+0.5*left_v_kalman(i);

        yaw_robot(i)=r*(right_theta_kalman(i)-left_theta_kalman(i))/WheelDistance*180/pi;
        yaw_robot_clamped(i)= mod(yaw_robot(i),360);
        turn_robot(i)=yaw_robot(i)/360;

        vx_robot(i)=v_robot(i)*cosd(yaw_robot_clamped(i));
        vy_robot(i)=v_robot(i)*sind(yaw_robot_clamped(i));

        x_robot(i)=x_robot(i-1)+tau*vx_robot(i);
        y_robot(i)=y_robot(i-1)+tau*vy_robot(i);

        distance_traveled(i)=distance_traveled(i-1)+tau*v_robot(i);
    end
end
plot(t,left_v,'r','LineWidth',2,'DisplayName','left v');
plot(t,right_v,'b','LineWidth',2,'DisplayName','right v');

plot(t,v_robot,'w','LineWidth',2,'DisplayName','v_{robot}');

plot(t,turn_robot,'m','LineWidth',2,'DisplayName','turn');
exportgraphics(gcf,"img/robot data.png",'BackgroundColor','current');

figure(2);clf;hold on;grid on;title("Robot on the Map");
axis("equal");
plot(truth.x,truth.y,'w','LineWidth',2);
plot(x_robot,y_robot,'m','LineWidth',2);
xticks(-0.2:0.2:3.2); yticks(-0.2:0.2:3.2);
xlim([-0.2,3.2]);ylim([-0.2,3.2]);
exportgraphics(gcf,"img/robot on the map.png",'BackgroundColor','current');

err_radius=abs((x_robot(end)-truth.x(end))+(y_robot(end)-truth.y(end))*1j);
disp("Position error distance:"+string(err_radius*1e3)+" mm");
disp("Distance traveled:"+string(distance_traveled(end))+" m");

figure(3);clf;hold on;grid on;legend("show");title("Counts");
stairs(t,counts(:,1),'r','LineWidth',2,'DisplayName','left count');
stairs(t,counts(:,2),'b','LineWidth',2,'DisplayName','right count');


figure(4);clf;hold on;grid on;legend("show");
%kalman verification
subplot(1,2,1);cla;hold on;grid on;legend("show");title("Kalman w estimation(left)");
plot(truth.t,truth.w_wheel(:,1),'w','LineWidth',2,'DisplayName','left true');
plot(t,left_w,'b','LineWidth',2,'DisplayName','left sensor');
plot(t,left_w_kalman,'m','LineWidth',2,'DisplayName','left kalman');

subplot(1,2,2);cla;hold on;grid on;legend("show");title("Kalman w estimation(right)");
plot(truth.t,truth.w_wheel(:,2),'w','LineWidth',2,'DisplayName','right true');
plot(t,right_w,'b','LineWidth',2,'DisplayName','right sensor');
plot(t,right_w_kalman,'m','LineWidth',2,'DisplayName','right kalman');
