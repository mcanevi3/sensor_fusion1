%% sim_sensors.m - Simple sensor-data simulator for the robot vacuum
%
% Step 1: simulate what the robot REALLY does (two DC motors + differential drive)
% Step 2: generate what each sensor would REPORT about it:
%           - 2x quadrature encoders  (JGB37-520, counted by ESP32 PCNT)
%           - 2x Hall current sensors (ACS712-05B -> divider -> ESP32 ADC)
%           - MPU6050                 (3-axis accelerometer + z gyro)
%
% All parameters are ASSUMED typical values. Replace them with datasheet /
% measured values when the parts arrive.
% Output: structs `truth` and `meas` (saved to sim_data.mat) and 4 figures.

clear; clc; close all;
rng(1);                         % fixed seed -> same noise every run

%% ===================== 1. PARAMETERS (assumed) ==========================
% --- Simulation ---
dt   = 1e-3;                    % physics step [s] (1 kHz)
T    = 20;                      % duration [s]

% --- Battery / driver (TB6612FNG) ---
Vbat = 11.1;                    % 3S Li-ion nominal [V]
fpwm = 20e3;                    % PWM frequency [Hz]

% --- JGB37-520 12 V gear motor, assumed 1:90 (~110 rpm at 12 V) ---
R    = 8.0;                     % armature resistance [ohm]  (stall ~1.5 A @ 12 V)
L    = 1.5e-3;                  % armature inductance [H]    (only sets PWM ripple)
Ke   = 0.0107;                  % back-EMF constant, motor side [V/(rad/s)]
Kt   = Ke;                      % torque constant [N m/A]
Jm   = 3e-6;                    % rotor inertia [kg m^2]
Tfm  = 1.0e-3;                  % motor friction torque [N m] (~0.1 A no-load)
N    = 90;                      % gear ratio
eta  = 0.8;                     % gearbox efficiency
PPR  = 11;                      % encoder pulses per MOTOR rev (per channel)

% --- Robot body ---
r    = 0.065/2;                 % wheel radius [m] (65 mm wheels)
W    = 0.22;                    % distance between the wheels [m]
m    = 2.0;                     % mass [kg]
Iz   = 0.5*m*0.15^2;            % yaw inertia, 30 cm disc [kg m^2]
crr  = 0.02;                    % rolling resistance coefficient
g    = 9.81;                    % [m/s^2]

% --- Scenario: motor voltages (open loop, no controller yet) ---
%       t_start  V_left  V_right     what happens
scen = [   0       0       0         % standing still -> shows sensor offsets
           1       8       8         % accelerate, drive straight
           5       5       9         % arc to the left
           8      -6       6         % spin in place
          10      10      10         % faster straight
          15       0       0  ];     % brake (driver short-brake) and stop
t_obst = [13 15];               % robot pushes against an obstacle (stall)
b_obst = 2000;                  % obstacle modeled as strong damping [N s/m]
t_fan  = [0.5 18];              % blower fan + brush running (vibration)

% --- Encoder ---
f_enc   = 100;                  % speed computed every 10 ms (control loop)
CPR     = 4*PPR*N;              % counts per WHEEL rev with x4 decoding (=3960)

% --- Current sensor: ACS712-05B (5 V) -> 10k/20k divider -> ESP32 ADC ---
f_cur   = 1000;                 % ADC sample rate [Hz]
S_acs   = 0.185;                % sensitivity [V/A]
V0_acs  = 2.5;                  % zero-current output [V]
n_acs   = 0.0035;               % output noise, 1-sigma [V] (~21 mV p-p)
off_acs = 0.010;                % zero-current offset error, 1-sigma [V]
gerr_acs= 0.015;                % sensitivity error, 1-sigma [-]
k_div   = 2/3;                  % divider so the 5 V output fits the ADC
adc_fs  = 3.1;                  % ADC full scale at max attenuation [V]
adc_bits= 12;
n_adc   = 0.002;                % ADC noise, 1-sigma [V] (~3 LSB)
off_adc = 0.015;                % ADC offset error, 1-sigma [V]
n_comm  = 6;                    % commutation ripples per motor rev (3-slot)
a_comm  = 0.10;                 % commutation ripple, fraction of current

% --- MPU6050 (accel +-2 g, gyro +-250 dps, DLPF ~44 Hz) ---
f_imu   = 200;                  % output data rate [Hz]
f_dlpf  = 44;                   % on-chip low-pass bandwidth [Hz]
d_imu   = 0.05;                 % mounted 5 cm ahead of the wheel axle [m]
tilt    = deg2rad([0.5 1.0]);   % mounting error [roll pitch] [rad]
acc_nd  = 400e-6*g;             % noise density [m/s^2/sqrt(Hz)]
acc_b   = 0.03*g;               % bias, 1-sigma per axis [m/s^2] (datasheet +-50 mg)
acc_sf  = 0.02;                 % scale-factor error, 1-sigma
acc_lsb = g/16384;              % [m/s^2 per LSB] at +-2 g
gyr_nd  = deg2rad(0.005);       % noise density [rad/s/sqrt(Hz)]
gyr_b   = deg2rad(2.0);         % bias, 1-sigma [rad/s] (uncalibrated)
gyr_sf  = 0.02;                 % scale-factor error, 1-sigma
gyr_lsb = deg2rad(1/131);       % [rad/s per LSB] at +-250 dps
vib_fan = 0.20;                 % fan/brush vibration after DLPF, 1-sigma [m/s^2]
vib_flr = 0.5;                  % floor-roughness vibration per (m/s) of speed

%% ===================== 2. TRUE MOTION ===================================
t  = (0:dt:T)';  n = numel(t);
Jw = N^2*Jm;                    % rotor inertia seen at the wheel (dominant!)
% Mass matrix of a no-slip differential drive, states = [w_left; w_right]
M  = [Jw + r^2*(m/4 + Iz/W^2),  r^2*(m/4 - Iz/W^2);
      r^2*(m/4 - Iz/W^2),       Jw + r^2*(m/4 + Iz/W^2)];

ww  = zeros(n,2);  thw = zeros(n,2);   % wheel speed [rad/s], angle [rad] (L,R)
wdw = zeros(n,2);                      % wheel angular acceleration [rad/s^2]
i_m = zeros(n,2);  Vm  = zeros(n,2);   % motor current [A], voltage [V]
x = zeros(n,1);  y = x;  th = x;       % position [m], heading [rad]

for k = 1:n
    Vm(k,:) = scen(find(scen(:,1) <= t(k), 1, 'last'), 2:3);
    Vm(k,:) = max(min(Vm(k,:), Vbat), -Vbat);
    w   = ww(k,:)';
    i   = (Vm(k,:)' - Ke*N*w)/R;       % L/R ~0.2 ms << dt -> quasi-static current
    tau = N*(eta*Kt*i - Tfm*tanh(N*w/5)) - crr*m*g/2*r*tanh(w/0.5);
    vk  = r*mean(w);
    if t(k) >= t_obst(1) && t(k) < t_obst(2)
        tau = tau - b_obst*max(vk,0)*r/2;          % obstacle pushes back
    end
    wd = M\tau;
    i_m(k,:) = i';  wdw(k,:) = wd';
    if k < n                                       % explicit Euler step
        ww(k+1,:)  = ww(k,:)  + wd'*dt;
        thw(k+1,:) = thw(k,:) + ww(k,:)*dt;
        x(k+1)  = x(k)  + vk*cos(th(k))*dt;
        y(k+1)  = y(k)  + vk*sin(th(k))*dt;
        th(k+1) = th(k) + r*(w(2)-w(1))/W*dt;
    end
end
v   = r*(ww(:,1)  + ww(:,2))/2;     vd  = r*(wdw(:,1) + wdw(:,2))/2;
wz  = r*(ww(:,2)  - ww(:,1))/W;     wzd = r*(wdw(:,2) - wdw(:,1))/W;

% true specific force at the IMU location, robot body frame [ax ay az]
f_b = [vd - wz.^2*d_imu,  v.*wz + wzd*d_imu,  g*ones(n,1)];

truth = struct('t',t, 'V',Vm, 'w_wheel',ww, 'theta_wheel',thw, 'i',i_m, ...
               'v',v, 'a',vd, 'wz',wz, 'x',x, 'y',y, 'yaw',th, 'f_imu',f_b);

%% ===================== 3. SENSOR MODELS =================================
% ---------- 3a. Encoders: PCNT counts -> wheel speed ----------
idx   = (1:round(1/(f_enc*dt)):n)';
cnt   = floor(thw(idx,:)*CPR/(2*pi));                 % integer PCNT register
w_enc = [0 0; diff(cnt)]*(2*pi/CPR)*f_enc;            % speed = delta counts / Ts
meas.enc = struct('t',t(idx), 'counts',cnt, 'w_wheel',w_enc);

% ---------- 3b. Current sensors: Hall sensor -> divider -> 12-bit ADC ----------
idx    = (1:round(1/(f_cur*dt)):n)';  nc = numel(idx);
i_t    = i_m(idx,:);
duty   = abs(Vm(idx,:))/Vbat;
dI_pwm = Vbat*duty.*(1-duty)/(L*fpwm);                % PWM ripple peak-peak [A]
i_phys = i_t ...
       + a_comm*abs(i_t).*sin(n_comm*N*thw(idx,:)) ...% brush commutation ripple
       + dI_pwm.*(rand(nc,2) - 0.5);                  % PWM ripple, random sample phase
v_acs  = V0_acs + off_acs*randn(1,2) ...              % fixed offset per sensor
       + S_acs*(1 + gerr_acs*randn(1,2)).*i_phys ...  % gain error per sensor
       + n_acs*randn(nc,2);                           % Hall noise
v_adc  = k_div*v_acs + off_adc*randn(1,2) + n_adc*randn(nc,2);
lsb    = adc_fs/2^adc_bits;
raw    = min(max(round(v_adc/lsb), 0), 2^adc_bits-1); % 12-bit ADC code
i_meas = (raw*lsb/k_div - V0_acs)/S_acs;              % firmware: nominal constants
meas.cur = struct('t',t(idx), 'adc_raw',raw, 'i',i_meas);

% ---------- 3c. MPU6050 accelerometer + z gyro ----------
Rx  = [1 0 0; 0 cos(tilt(1)) -sin(tilt(1)); 0 sin(tilt(1)) cos(tilt(1))];
Ry  = [cos(tilt(2)) 0 sin(tilt(2)); 0 1 0; -sin(tilt(2)) 0 cos(tilt(2))];
f_s = f_b*(Ry*Rx);                                    % misaligned mounting -> gravity leaks
a_lp = dt/(dt + 1/(2*pi*f_dlpf));                     % on-chip DLPF (1st-order approx.)
lp   = @(u) filter(a_lp, [1 a_lp-1], u, (1-a_lp)*u(1,:));
f_s  = lp(f_s);   gz_f = lp(wz);

idx = (1:round(1/(f_imu*dt)):n)';  ni = numel(idx);
fan = t(idx) >= t_fan(1) & t(idx) < t_fan(2);
vib = (vib_fan*fan + vib_flr*abs(v(idx))).*randn(ni,3);
acc = f_s(idx,:).*(1 + acc_sf*randn(1,3)) + acc_b*randn(1,3) ...
    + acc_nd*sqrt(f_dlpf)*randn(ni,3) + vib;
acc = min(max(round(acc/acc_lsb)*acc_lsb, -2*g), 2*g); % 16-bit, +-2 g range
gyr = gz_f(idx)*(1 + gyr_sf*randn) + gyr_b*randn ...
    + gyr_nd*sqrt(f_dlpf)*randn(ni,1) + deg2rad(0.05)*fan.*randn(ni,1);
gyr = round(gyr/gyr_lsb)*gyr_lsb;
meas.imu = struct('t',t(idx), 'acc',acc, 'gyro_z',gyr);

save('sim_data.mat', 'truth', 'meas');

%% ===================== 4. SUMMARY ======================================
fprintf('Encoder: %d counts/wheel rev -> speed resolution %.3f rad/s (%.1f mm/s) at %d Hz\n', ...
        CPR, 2*pi/CPR*f_enc, 2*pi/CPR*f_enc*r*1e3, f_enc);
fprintf('Current: 1 ADC LSB = %.1f mA, zero-current error L/R = %.0f / %.0f mA\n', ...
        lsb/k_div/S_acs*1e3, 1e3*mean(i_meas(t(1:f_cur)<0.9,:)));   % first 0.9 s: motors off
st = meas.imu.t < 0.45;                                              % still, fan off
fprintf('IMU at rest: ax %.3f, ay %.3f m/s^2 (true 0), gyro_z %.2f deg/s (true 0)\n', ...
        mean(acc(st,1)), mean(acc(st,2)), rad2deg(mean(gyr(st))));

%% ===================== 5. PLOTS =========================================
figure('Name','1 True motion','Position',[40 40 1100 700]);
subplot(2,2,1); plot(t,Vm); shade(t_obst); grid on
title('Motor voltage commands'); ylabel('V'); legend('left','right')
subplot(2,2,2); plot(t,v, t,wz); shade(t_obst); grid on
title('Robot speed and yaw rate'); legend('v [m/s]','\omega_z [rad/s]')
subplot(2,2,3); plot(t,i_m); shade(t_obst); grid on
title('Motor currents (true)'); ylabel('A'); xlabel('t [s]'); legend('left','right')
subplot(2,2,4); plot(x,y,'LineWidth',1.5); axis equal; grid on
title('Path'); xlabel('x [m]'); ylabel('y [m]')

figure('Name','2 Encoders','Position',[80 60 1100 700]);
subplot(2,1,1); plot(t,ww(:,2),'k','LineWidth',1.2); hold on
stairs(meas.enc.t, meas.enc.w_wheel(:,2)); shade(t_obst); grid on
title('Right wheel speed: true vs encoder (100 Hz)'); ylabel('rad/s'); legend('true','encoder')
subplot(2,1,2); plot(t,ww(:,2),'k','LineWidth',1.2); hold on
stairs(meas.enc.t, meas.enc.w_wheel(:,2),'.-'); xlim([0.9 2.5]); grid on
title('Zoom: quantization -> measured speed jumps between count levels'); xlabel('t [s]'); ylabel('rad/s')

figure('Name','3 Current sensors','Position',[120 80 1100 700]);
subplot(2,1,1); plot(meas.cur.t, meas.cur.i(:,2), 'Color',[0.6 0.75 1]); hold on
plot(t, i_m(:,2), 'k','LineWidth',1.2); shade(t_obst); grid on
title('Right motor current: true vs ACS712 + ESP32 ADC (1 kHz)'); ylabel('A'); legend('measured','true')
subplot(2,1,2); plot(meas.cur.t, meas.cur.i(:,2),'.-'); hold on
plot(t, i_m(:,2), 'k','LineWidth',1.2); xlim([0 2]); grid on
title('Zoom: offset at 0 A, start-up current peak, noise + ripple'); xlabel('t [s]'); ylabel('A')

figure('Name','4 MPU6050','Position',[160 100 1100 750]);
lbl = {'a_x forward [m/s^2]','a_y lateral [m/s^2]','a_z up [m/s^2]'};
for j = 1:3
    subplot(4,1,j); plot(meas.imu.t, acc(:,j), 'Color',[0.6 0.75 1]); hold on
    plot(t, f_b(:,j), 'k','LineWidth',1.2); shade(t_obst); grid on; ylabel(lbl{j})
end
subplot(4,1,1); ylim([-3 2]); legend('measured','true')
title('MPU6050 (200 Hz): measured vs true  (a_x clipped: obstacle impact reaches ~ -12 m/s^2)')
subplot(4,1,4); plot(meas.imu.t, rad2deg(gyr), 'Color',[0.6 0.75 1]); hold on
plot(t, rad2deg(wz), 'k','LineWidth',1.2); shade(t_obst); grid on
ylabel('\omega_z [deg/s]'); xlabel('t [s]')

function shade(tw)   % mark the obstacle/stall window
    xregion(tw(1), tw(2), 'FaceColor',[1 0.4 0.4], 'FaceAlpha',0.12);
end
