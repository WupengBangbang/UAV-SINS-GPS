% =========================================================================
%  UAV INS/GPS Integrated Navigation - Total-State Formulation
%  EKF (error-state) vs UKF (total-state) vs CKF (total-state)
% =========================================================================
%  This version uses TOTAL-STATE formulation for UKF/CKF:
%    - UKF/CKF propagate full navigation state through nonlinear SINS
%    - EKF still uses standard error-state (industry baseline)
%    - This amplifies nonlinear effects and shows clear filter differences
%
%  State vector for UKF/CKF (15x1, total-state):
%    x = [pitch, roll, yaw, vE, vN, vU, pN_m, pE_m, alt_m,
%         ebx, eby, ebz, dbx, dby, dbz]'
%    Position uses LOCAL METERS to avoid ill-conditioned covariance matrix.
%
%  State vector for EKF (15x1, error-state):
%    x = [phi_E, phi_N, phi_U, dvE, dvN, dvU, dLat, dLon, dAlt,
%         ebx, eby, ebz, dbx, dby, dbz]'
%
%  Requires: PSINS toolbox + sins_total_propagate.m + ukf_tu_total.m
%            + ckf_tu_total.m + ckf.m
% =========================================================================

clear; clc; close all;
fprintf('============================================================\n');
fprintf('  UAV INS/GPS - Total-State vs Error-State Comparison\n');
fprintf('  EKF(error-state) vs UKF(total-state) vs CKF(total-state)\n');
fprintf('============================================================\n\n');

%% ======================== 0. Initialize PSINS ========================
glvs;
psinstypedef(153);        % 15-state, position measurement (3-dim)

%% ======================== 1. Scenario Selection ======================
% Choose IMU grade to control nonlinearity level
SCENARIO = 'mems';  % 'tactical' or 'mems'
% 'mems' -> larger errors, more nonlinearity, bigger filter differences
% 'tactical' -> smaller errors, differences still visible but subtler

fprintf('[0/7] Scenario: %s-grade IMU\n\n', upper(SCENARIO));

%% ======================== 2. Trajectory Generation ===================
fprintf('[1/7] Generating UAV flight trajectory...\n');
ts = 0.01;               % IMU sampling interval: 10ms (100Hz)

att0 = [0; 0; 0] * pi/180;
vn0  = [0; 60; 0];
pos0 = [34.25; 108.92; 300] .* [pi/180; pi/180; 1];
avp0 = [att0; vn0; pos0];

initvel = 60;
seg = trjsegment([], 'init', initvel);

% Phase 1: Climb (0~80s)
seg = trjsegment(seg, 'climb', 5, 2, 0, 30);
seg = trjsegment(seg, 'uniform', 40);

% Phase 2: Cruise (80~180s)
seg = trjsegment(seg, 'uniform', 100);

% Phase 3: S-turn patrol (180~360s)
seg = trjsegment(seg, 'coturnright', 45, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 20);
seg = trjsegment(seg, 'coturnleft', 45, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 20);

% Phase 4: 360-degree orbit (360~480s)
seg = trjsegment(seg, 'coturnleft', 90, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 30);

% Phase 5: Return cruise (480~540s)
seg = trjsegment(seg, 'accelerate', 10, 0, 1);
seg = trjsegment(seg, 'uniform', 40);

% Phase 6: Final level (540~600s)
seg = trjsegment(seg, 'deaccelerate', 10, 0, 1);
seg = trjsegment(seg, 'uniform', 30);

trj = trjsimu(avp0, seg.wat, ts);
fprintf('   Trajectory: %.1f s, %d samples\n\n', trj.imu(end,7), size(trj.imu,1));

%% ======================== 3. Sensor Error Settings ===================
fprintf('[2/7] Setting sensor errors (%s-grade IMU)...\n', SCENARIO);

switch SCENARIO
    case 'tactical'
        % Tactical-grade IMU
        gyro_bias = 0.5;    % deg/h
        acc_bias  = 500;     % ug
        gyro_arw  = 0.05;   % deg/sqrt(h)
        acc_vrw   = 50;      % ug/sqrt(Hz)
        % Initial errors
        att_err_init = [0.5; 0.5; 2.0];   % deg
        vel_err_init = [0.2; 0.2; 0.5];   % m/s
        pos_err_init = [5; 5; 10];         % m
        gps_h_acc = 2.5;    % m
        gps_v_acc = 5.0;    % m
    case 'mems'
        % MEMS-grade IMU (larger errors -> more nonlinearity)
        gyro_bias = 30;      % deg/h
        acc_bias  = 5000;    % ug (5mg)
        gyro_arw  = 0.5;    % deg/sqrt(h)
        acc_vrw   = 200;     % ug/sqrt(Hz)
        % Larger initial errors to amplify nonlinear differences
        att_err_init = [2.0; 2.0; 10.0];  % deg (large yaw error!)
        vel_err_init = [1.0; 1.0; 2.0];   % m/s
        pos_err_init = [20; 20; 30];       % m
        gps_h_acc = 5.0;    % m
        gps_v_acc = 8.0;    % m
    otherwise
        error('Unknown scenario: %s', SCENARIO);
end

imuerr = imuerrset(gyro_bias, acc_bias, gyro_arw, acc_vrw);
imu = imuadderr(trj.imu, imuerr);

% GPS noise
dpos_gps_m = [gps_h_acc; gps_h_acc; gps_v_acc];
Re = 6378137; lat0_rad = pos0(1);
dpos_gps = [dpos_gps_m(1)/Re; dpos_gps_m(2)/(Re*cos(lat0_rad)); dpos_gps_m(3)];

% Initial alignment errors
davp0 = avpseterr(att_err_init, vel_err_init, pos_err_init);

fprintf('   Gyro bias: %.1f deg/h, Acc bias: %d ug\n', gyro_bias, acc_bias);
fprintf('   Initial att err: %.1f/%.1f/%.1f deg\n', att_err_init);
fprintf('   GPS accuracy: %.1fm(H), %.1fm(V)\n\n', gps_h_acc, gps_v_acc);

%% ======================== 4. GPS Outage Definition ===================
GPS_OUTAGE_START = 250;   % GPS outage start time (s)
GPS_OUTAGE_END   = 310;   % GPS outage end time (s)
fprintf('   GPS outage: %.0f ~ %.0f s (%.0f s duration)\n\n', ...
    GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END - GPS_OUTAGE_START);

%% ======================== 5. INS & Filter Initialization =============
fprintf('[3/7] Initializing SINS and Kalman filters...\n');

[nn, ts_imu, nts] = nnts(4, trj.ts);

% --- EKF: standard error-state with separate INS ---
ins_ekf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
kf_ekf = kfinit(nts, davp0, imuerr);
kf_ekf.Rk = diag(dpos_gps.^2);

% --- Get the perturbed initial AVP (same for all filters) ---
avp0_err = avpadderr(trj.avp0, davp0);
att0_err = avp0_err(1:3);
vn0_err  = avp0_err(4:6);
pos0_err = avp0_err(7:9);   % perturbed [lat; lon; alt] in [rad; rad; m]

% Reference point for local meters conversion
ref_lat0 = pos0(1);  % true initial latitude (rad)
ref_lon0 = pos0(2);  % true initial longitude (rad)

% --- UKF: total-state formulation ---
kf_ukf = [];
kf_ukf.n = 15;
kf_ukf.m = 3;
% Total state: [att(3); vn(3); pN_m; pE_m; alt_m; eb(3); db(3)]
% Convert perturbed lat/lon/alt to local meters (same initial error as EKF)
pN_init = (pos0_err(1) - ref_lat0) * Re;                  % lat error -> North meters
pE_init = (pos0_err(2) - ref_lon0) * Re * cos(ref_lat0);  % lon error -> East meters
alt_init = pos0_err(3);                                     % alt already in meters
kf_ukf.xk = [att0_err; vn0_err; pN_init; pE_init; alt_init; zeros(6,1)];

% Initial covariance (total-state): ALL in consistent physical units
P0_att = diag((att_err_init * pi/180).^2);             % rad^2
P0_vel = diag(vel_err_init.^2);                         % (m/s)^2
P0_pos = diag(pos_err_init.^2);                         % m^2 (directly!)
P0_eb  = diag(ones(3,1) * (gyro_bias*pi/180/3600)^2);  % (rad/s)^2
P0_db  = diag(ones(3,1) * (acc_bias*1e-6*9.8)^2);      % (m/s^2)^2
kf_ukf.Pxk = blkdiag(P0_att, P0_vel, P0_pos, P0_eb, P0_db);

% Process noise (total-state):
q_gyro = (gyro_arw * pi/180/60)^2;      % (rad)^2/s
q_accel = (acc_vrw * 1e-6 * 9.8)^2;     % (m/s)^2/s
Qk_att = q_gyro * nts * eye(3);
Qk_vel = q_accel * nts * eye(3);
Qk_pos = 1e-6 * eye(3);                  % m^2, small but not pathologically tiny
Qk_eb  = 1e-18 * eye(3);
Qk_db  = 1e-18 * eye(3);
kf_ukf.Qk = blkdiag(Qk_att, Qk_vel, Qk_pos, Qk_eb, Qk_db);

% Measurement noise (ALL in meters^2)
Rk_total = diag([gps_h_acc^2; gps_h_acc^2; gps_v_acc^2]);  % m^2
kf_ukf.Rk = Rk_total;
% Measurement matrix: H picks out position states (indices 7:9)
kf_ukf.Hk = [zeros(3,3), zeros(3,3), eye(3), zeros(3,3), zeros(3,3)];

% --- CKF: total-state formulation (same init as UKF) ---
kf_ckf = [];
kf_ckf.n = 15;
kf_ckf.m = 3;
kf_ckf.xk   = kf_ukf.xk;      % same initial state
kf_ckf.Pxk  = kf_ukf.Pxk;
kf_ckf.Qk   = kf_ukf.Qk;
kf_ckf.Rk   = kf_ukf.Rk;
kf_ckf.Hk   = kf_ukf.Hk;

fprintf('   EKF: error-state (15-dim, standard PSINS)\n');
fprintf('   UKF: total-state (15-dim, nonlinear SINS propagation)\n');
fprintf('   CKF: total-state (15-dim, nonlinear SINS propagation)\n\n');

%% ======================== 6. Main Navigation Loop ====================
fprintf('[4/7] Running navigation simulation...\n');

len = size(imu, 1);
gps_dt = 1;

nout = fix(len * ts_imu) + 10;
avp_ekf = zeros(nout, 10);
avp_ukf = zeros(nout, 10);
avp_ckf = zeros(nout, 10);
xkpk_ekf = zeros(nout, 31);
xkpk_ukf = zeros(nout, 31);
xkpk_ckf = zeros(nout, 31);

ki = 1;
t_start = tic;
progress_step = floor(len/nn/20);
progress_cnt = 0;

for k = 1:nn:len-nn+1
    k1 = k + nn - 1;
    wvm = imu(k:k1, 1:6);
    t = imu(k1, end);

    %% --- EKF: standard error-state INS + kfupdate ---
    ins_ekf = insupdate(ins_ekf, wvm);
    kf_ekf.Phikk_1 = kffk(ins_ekf);
    kf_ekf = kfupdate(kf_ekf);

    %% --- UKF: total-state propagation through SINS ---
    % Accumulate IMU increments for this step
    wm_step = sum(wvm(:, 1:3), 1)';   % total gyro increment (rad)
    vm_step = sum(wvm(:, 4:6), 1)';   % total accel increment (m/s)

    para_ukf.wm  = wm_step;
    para_ukf.vm  = vm_step;
    para_ukf.nts = nts;
    para_ukf.lat0 = ref_lat0;
    kf_ukf = ukf_tu_total(kf_ukf, @sins_total_propagate, para_ukf);

    %% --- CKF: total-state propagation through SINS ---
    para_ckf.wm  = wm_step;
    para_ckf.vm  = vm_step;
    para_ckf.nts = nts;
    para_ckf.lat0 = ref_lat0;
    kf_ckf = ckf_tu_total(kf_ckf, @sins_total_propagate, para_ckf);

    %% --- GPS measurement update at 1Hz ---
    if mod(round(t*100), round(gps_dt*100)) == 0
        % Check GPS outage
        gps_available = (t < GPS_OUTAGE_START) || (t > GPS_OUTAGE_END);

        if gps_available
            % Simulate GPS measurement (truth + noise, in meters for UKF/CKF)
            posGPS_rad = trj.avp(k1, 7:9)' + dpos_gps .* randn(3, 1);  % [lat;lon;alt] rad
            
            % Convert GPS to local meters for UKF/CKF
            gpsN_m = (posGPS_rad(1) - ref_lat0) * Re;
            gpsE_m = (posGPS_rad(2) - ref_lon0) * Re * cos(ref_lat0);
            gpsU_m = posGPS_rad(3);
            posGPS_m = [gpsN_m; gpsE_m; gpsU_m];

            %% EKF measurement update (error-state, uses radians)
            kf_ekf = kfupdate(kf_ekf, ins_ekf.pos - posGPS_rad, 'M');
            [kf_ekf, ins_ekf] = kffeedback(kf_ekf, ins_ekf, 1, 'avp');

            %% UKF measurement update (total-state, ALL in meters)
            % In total-state: GPS is a DIRECT position measurement
            % z = posGPS_m,  h(x) = H*x = x(7:9)
            % Innovation = z - h(x) = posGPS_m - x(7:9)
            kf_ukf.xkk_1 = kf_ukf.xk;
            kf_ukf.Pxkk_1 = kf_ukf.Pxk;
            zhat_ukf = kf_ukf.Hk * kf_ukf.xkk_1;  % predicted meas = filter pos
            innov_ukf = posGPS_m - zhat_ukf;         % innovation = GPS - predicted
            Pxz_ukf = kf_ukf.Pxkk_1 * kf_ukf.Hk';
            Pzz_ukf = kf_ukf.Hk * Pxz_ukf + kf_ukf.Rk;
            Pzz_ukf = (Pzz_ukf + Pzz_ukf') / 2;
            Kk_ukf = Pxz_ukf / Pzz_ukf;
            kf_ukf.xk = kf_ukf.xkk_1 + Kk_ukf * innov_ukf;
            kf_ukf.xk(1:3) = mod(kf_ukf.xk(1:3) + pi, 2*pi) - pi;
            kf_ukf.Pxk = kf_ukf.Pxkk_1 - Kk_ukf * Pzz_ukf * Kk_ukf';
            kf_ukf.Pxk = (kf_ukf.Pxk + kf_ukf.Pxk') / 2;

            %% CKF measurement update (total-state, ALL in meters)
            kf_ckf.xkk_1 = kf_ckf.xk;
            kf_ckf.Pxkk_1 = kf_ckf.Pxk;
            zhat_ckf = kf_ckf.Hk * kf_ckf.xkk_1;
            innov_ckf = posGPS_m - zhat_ckf;
            Pxz_ckf = kf_ckf.Pxkk_1 * kf_ckf.Hk';
            Pzz_ckf = kf_ckf.Hk * Pxz_ckf + kf_ckf.Rk;
            Pzz_ckf = (Pzz_ckf + Pzz_ckf') / 2;
            Kk_ckf = Pxz_ckf / Pzz_ckf;
            kf_ckf.xk = kf_ckf.xkk_1 + Kk_ckf * innov_ckf;
            kf_ckf.xk(1:3) = mod(kf_ckf.xk(1:3) + pi, 2*pi) - pi;
            kf_ckf.Pxk = kf_ckf.Pxkk_1 - Kk_ckf * Pzz_ckf * Kk_ckf';
            kf_ckf.Pxk = (kf_ckf.Pxk + kf_ckf.Pxk') / 2;
        end  % end gps_available

        %% Store results
        % EKF: from INS (already in [att; vn; lat,lon,alt])
        avp_ekf(ki,:) = [ins_ekf.avp', t];
        % UKF/CKF: convert local meters back to lat/lon/alt for avpcmp
        ukf_lat = ref_lat0 + kf_ukf.xk(7) / Re;
        ukf_lon = ref_lon0 + kf_ukf.xk(8) / (Re * cos(ref_lat0));
        ukf_alt = kf_ukf.xk(9);
        avp_ukf(ki,:) = [kf_ukf.xk(1:3)', kf_ukf.xk(4:6)', ukf_lat, ukf_lon, ukf_alt, t];
        
        ckf_lat = ref_lat0 + kf_ckf.xk(7) / Re;
        ckf_lon = ref_lon0 + kf_ckf.xk(8) / (Re * cos(ref_lat0));
        ckf_alt = kf_ckf.xk(9);
        avp_ckf(ki,:) = [kf_ckf.xk(1:3)', kf_ckf.xk(4:6)', ckf_lat, ckf_lon, ckf_alt, t];

        xkpk_ekf(ki,:) = [kf_ekf.xk; diag(kf_ekf.Pxk); t]';
        xkpk_ukf(ki,:) = [kf_ukf.xk; diag(kf_ukf.Pxk); t]';
        xkpk_ckf(ki,:) = [kf_ckf.xk; diag(kf_ckf.Pxk); t]';
        ki = ki + 1;
    end

    % Progress display
    progress_cnt = progress_cnt + 1;
    if mod(progress_cnt, progress_step) == 0
        fprintf('   Progress: %.0f%%\n', progress_cnt/(len/nn)*100);
    end
end

t_elapsed = toc(t_start);
ki = ki - 1;
avp_ekf = avp_ekf(1:ki, :);
avp_ukf = avp_ukf(1:ki, :);
avp_ckf = avp_ckf(1:ki, :);
xkpk_ekf = xkpk_ekf(1:ki, :);
xkpk_ukf = xkpk_ukf(1:ki, :);
xkpk_ckf = xkpk_ckf(1:ki, :);

fprintf('   Simulation completed in %.1f seconds\n\n', t_elapsed);

%% ======================== 7. Error Analysis ==========================
fprintf('[5/7] Computing navigation errors...\n');

avperr_ekf = avpcmp(avp_ekf, trj.avp);
avperr_ukf = avpcmp(avp_ukf, trj.avp);
avperr_ckf = avpcmp(avp_ckf, trj.avp);

t_vec = avperr_ekf(:, end);

att_err_ekf = avperr_ekf(:, 1:3) * 180/pi * 60;  % arcmin
att_err_ukf = avperr_ukf(:, 1:3) * 180/pi * 60;
att_err_ckf = avperr_ckf(:, 1:3) * 180/pi * 60;

vel_err_ekf = avperr_ekf(:, 4:6);
vel_err_ukf = avperr_ukf(:, 4:6);
vel_err_ckf = avperr_ckf(:, 4:6);

Re = 6378137;
clat = cos(trj.avp0(7));
pos_err_ekf = avperr_ekf(:, 7:9);
pos_err_ukf = avperr_ukf(:, 7:9);
pos_err_ckf = avperr_ckf(:, 7:9);
pos_err_ekf(:,1) = pos_err_ekf(:,1) * Re;
pos_err_ekf(:,2) = pos_err_ekf(:,2) * Re * clat;
pos_err_ukf(:,1) = pos_err_ukf(:,1) * Re;
pos_err_ukf(:,2) = pos_err_ukf(:,2) * Re * clat;
pos_err_ckf(:,1) = pos_err_ckf(:,1) * Re;
pos_err_ckf(:,2) = pos_err_ckf(:,2) * Re * clat;

% RMS (skip first 60s)
idx_stable = t_vec > 60;
rms_att_ekf = rms(att_err_ekf(idx_stable, :));
rms_att_ukf = rms(att_err_ukf(idx_stable, :));
rms_att_ckf = rms(att_err_ckf(idx_stable, :));
rms_vel_ekf = rms(vel_err_ekf(idx_stable, :));
rms_vel_ukf = rms(vel_err_ukf(idx_stable, :));
rms_vel_ckf = rms(vel_err_ckf(idx_stable, :));
rms_pos_ekf = rms(pos_err_ekf(idx_stable, :));
rms_pos_ukf = rms(pos_err_ukf(idx_stable, :));
rms_pos_ckf = rms(pos_err_ckf(idx_stable, :));

% GPS outage period RMS
idx_outage = (t_vec >= GPS_OUTAGE_START) & (t_vec <= GPS_OUTAGE_END);
rms_pos_ekf_out = rms(pos_err_ekf(idx_outage, :));
rms_pos_ukf_out = rms(pos_err_ukf(idx_outage, :));
rms_pos_ckf_out = rms(pos_err_ckf(idx_outage, :));

%% ======================== 8. Print Statistics =========================
fprintf('\n[6/7] Navigation accuracy comparison:\n');
fprintf('=================================================================\n');
fprintf('  Model:  EKF=error-state | UKF=total-state | CKF=total-state\n');
fprintf('=================================================================\n');
fprintf('  Overall RMS (after 60s):       EKF        UKF        CKF    Unit\n');
fprintf('-----------------------------------------------------------------\n');
fprintf('  Pitch error:     %8.3f   %8.3f   %8.3f    arcmin\n', rms_att_ekf(1), rms_att_ukf(1), rms_att_ckf(1));
fprintf('  Roll error:      %8.3f   %8.3f   %8.3f    arcmin\n', rms_att_ekf(2), rms_att_ukf(2), rms_att_ckf(2));
fprintf('  Yaw error:       %8.3f   %8.3f   %8.3f    arcmin\n', rms_att_ekf(3), rms_att_ukf(3), rms_att_ckf(3));
fprintf('  VE error:        %8.4f   %8.4f   %8.4f    m/s\n',    rms_vel_ekf(1), rms_vel_ukf(1), rms_vel_ckf(1));
fprintf('  VN error:        %8.4f   %8.4f   %8.4f    m/s\n',    rms_vel_ekf(2), rms_vel_ukf(2), rms_vel_ckf(2));
fprintf('  VU error:        %8.4f   %8.4f   %8.4f    m/s\n',    rms_vel_ekf(3), rms_vel_ukf(3), rms_vel_ckf(3));
fprintf('  Lat error:       %8.3f   %8.3f   %8.3f    m\n',      rms_pos_ekf(1), rms_pos_ukf(1), rms_pos_ckf(1));
fprintf('  Lon error:       %8.3f   %8.3f   %8.3f    m\n',      rms_pos_ekf(2), rms_pos_ukf(2), rms_pos_ckf(2));
fprintf('  Alt error:       %8.3f   %8.3f   %8.3f    m\n',      rms_pos_ekf(3), rms_pos_ukf(3), rms_pos_ckf(3));
fprintf('-----------------------------------------------------------------\n');
fprintf('  GPS Outage (%d~%ds):   EKF        UKF        CKF    Unit\n', GPS_OUTAGE_START, GPS_OUTAGE_END);
fprintf('-----------------------------------------------------------------\n');
fprintf('  Lat error:       %8.3f   %8.3f   %8.3f    m\n',      rms_pos_ekf_out(1), rms_pos_ukf_out(1), rms_pos_ckf_out(1));
fprintf('  Lon error:       %8.3f   %8.3f   %8.3f    m\n',      rms_pos_ekf_out(2), rms_pos_ukf_out(2), rms_pos_ckf_out(2));
fprintf('  Alt error:       %8.3f   %8.3f   %8.3f    m\n',      rms_pos_ekf_out(3), rms_pos_ukf_out(3), rms_pos_ckf_out(3));
fprintf('=================================================================\n\n');

%% ======================== 9. Plot Results ============================
fprintf('[7/7] Generating comparison plots...\n');

% Color scheme
c_ekf = [0, 0.447, 0.741];      % blue
c_ukf = [0.850, 0.325, 0.098];  % red-orange
c_ckf = [0.466, 0.674, 0.188];  % green

% GPS outage shading helper
shade_outage = @(ax) patch(ax, ...
    [GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
    [ax.YLim(1), ax.YLim(1), ax.YLim(2), ax.YLim(2)], ...
    [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.3);

% --- Figure 1: Attitude Errors ---
figure('Name', 'Attitude Errors - TotalState', 'Position', [50,400,1000,650]);
attlabel = {'Pitch Error (arcmin)', 'Roll Error (arcmin)', 'Yaw Error (arcmin)'};
for i = 1:3
    subplot(3,1,i);
    hold on;
    % GPS outage shading
    yl = [min([att_err_ekf(:,i); att_err_ukf(:,i); att_err_ckf(:,i)]), ...
          max([att_err_ekf(:,i); att_err_ukf(:,i); att_err_ckf(:,i)])];
    patch([GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
          [yl(1)*1.1, yl(1)*1.1, yl(2)*1.1, yl(2)*1.1], ...
          [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
    plot(t_vec, att_err_ekf(:,i), '-', 'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, att_err_ukf(:,i), '--', 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, att_err_ckf(:,i), '-.', 'Color', c_ckf, 'LineWidth', 0.9);
    ylabel(attlabel{i}); grid on;
    legend('GPS Outage', 'EKF(err-state)', 'UKF(total)', 'CKF(total)', 'Location', 'best');
    if i == 1, title('Attitude Estimation Errors (Total-State vs Error-State)'); end
    if i == 3, xlabel('Time (s)'); end
end

% --- Figure 2: Velocity Errors ---
figure('Name', 'Velocity Errors - TotalState', 'Position', [100,350,1000,650]);
vellabel = {'East Vel Error (m/s)', 'North Vel Error (m/s)', 'Up Vel Error (m/s)'};
for i = 1:3
    subplot(3,1,i);
    hold on;
    yl = [min([vel_err_ekf(:,i); vel_err_ukf(:,i); vel_err_ckf(:,i)]), ...
          max([vel_err_ekf(:,i); vel_err_ukf(:,i); vel_err_ckf(:,i)])];
    patch([GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
          [yl(1)*1.1, yl(1)*1.1, yl(2)*1.1, yl(2)*1.1], ...
          [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
    plot(t_vec, vel_err_ekf(:,i), '-', 'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, vel_err_ukf(:,i), '--', 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, vel_err_ckf(:,i), '-.', 'Color', c_ckf, 'LineWidth', 0.9);
    ylabel(vellabel{i}); grid on;
    legend('GPS Outage', 'EKF(err-state)', 'UKF(total)', 'CKF(total)', 'Location', 'best');
    if i == 1, title('Velocity Estimation Errors'); end
    if i == 3, xlabel('Time (s)'); end
end

% --- Figure 3: Position Errors ---
figure('Name', 'Position Errors - TotalState', 'Position', [150,300,1000,650]);
poslabel = {'Lat Error (m)', 'Lon Error (m)', 'Alt Error (m)'};
for i = 1:3
    subplot(3,1,i);
    hold on;
    yl = [min([pos_err_ekf(:,i); pos_err_ukf(:,i); pos_err_ckf(:,i)]), ...
          max([pos_err_ekf(:,i); pos_err_ukf(:,i); pos_err_ckf(:,i)])];
    patch([GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
          [yl(1)*1.1, yl(1)*1.1, yl(2)*1.1, yl(2)*1.1], ...
          [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
    plot(t_vec, pos_err_ekf(:,i), '-', 'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, pos_err_ukf(:,i), '--', 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, pos_err_ckf(:,i), '-.', 'Color', c_ckf, 'LineWidth', 0.9);
    ylabel(poslabel{i}); grid on;
    legend('GPS Outage', 'EKF(err-state)', 'UKF(total)', 'CKF(total)', 'Location', 'best');
    if i == 1, title('Position Estimation Errors'); end
    if i == 3, xlabel('Time (s)'); end
end

% --- Figure 4: 3D Position Error ---
figure('Name', '3D Position Error - TotalState', 'Position', [200,250,1000,500]);
subplot(1,2,1);
lat0 = trj.avp0(7); lon0 = trj.avp0(8);
traj_E = (trj.avp(:,8) - lon0) * Re * cos(lat0);
traj_N = (trj.avp(:,7) - lat0) * Re;
plot(traj_E, traj_N, 'k-', 'LineWidth', 1.5); hold on;
plot(traj_E(1), traj_N(1), 'gs', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(traj_E(end), traj_N(end), 'rs', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
xlabel('East (m)'); ylabel('North (m)');
title('UAV Ground Track'); legend('Trajectory', 'Start', 'End', 'Location', 'best');
grid on; axis equal;

subplot(1,2,2);
pos3d_ekf = sqrt(pos_err_ekf(:,1).^2 + pos_err_ekf(:,2).^2 + pos_err_ekf(:,3).^2);
pos3d_ukf = sqrt(pos_err_ukf(:,1).^2 + pos_err_ukf(:,2).^2 + pos_err_ukf(:,3).^2);
pos3d_ckf = sqrt(pos_err_ckf(:,1).^2 + pos_err_ckf(:,2).^2 + pos_err_ckf(:,3).^2);
hold on;
yl = [0, max([pos3d_ekf; pos3d_ukf; pos3d_ckf])];
patch([GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
      [yl(1), yl(1), yl(2)*1.1, yl(2)*1.1], ...
      [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
plot(t_vec, pos3d_ekf, '-', 'Color', c_ekf, 'LineWidth', 0.9);
plot(t_vec, pos3d_ukf, '--', 'Color', c_ukf, 'LineWidth', 0.9);
plot(t_vec, pos3d_ckf, '-.', 'Color', c_ckf, 'LineWidth', 0.9);
xlabel('Time (s)'); ylabel('3D Position Error (m)');
title('3D Position Error');
legend('GPS Outage', 'EKF(err-state)', 'UKF(total)', 'CKF(total)', 'Location', 'best');
grid on;

% --- Figure 5: Filter Std Dev Comparison ---
figure('Name', 'Filter Std Dev - TotalState', 'Position', [250,200,1100,750]);
pk_labels_ekf = {'phi_E (arcmin)', 'phi_N (arcmin)', 'phi_U (arcmin)', ...
                 'dvE (m/s)', 'dvN (m/s)', 'dvU (m/s)', ...
                 'dLat (m)', 'dLon (m)', 'dAlt (m)'};
% For EKF (error-state), scale as before
scale_pk_ekf = [180/pi*60, 180/pi*60, 180/pi*60, 1, 1, 1, Re, Re*clat, 1];
% For UKF/CKF (total-state), Pk diagonal is in physical units
% att: rad -> arcmin; vel: m/s; pos: already meters!
scale_pk_total = [180/pi*60, 180/pi*60, 180/pi*60, 1, 1, 1, 1, 1, 1];

for i = 1:9
    subplot(3,3,i);
    pk_idx = 15 + i;
    hold on;
    plot(xkpk_ekf(:,end), sqrt(abs(xkpk_ekf(:,pk_idx)))*scale_pk_ekf(i), '-', 'Color', c_ekf, 'LineWidth', 0.8);
    plot(xkpk_ukf(:,end), sqrt(abs(xkpk_ukf(:,pk_idx)))*scale_pk_total(i), '--', 'Color', c_ukf, 'LineWidth', 0.8);
    plot(xkpk_ckf(:,end), sqrt(abs(xkpk_ckf(:,pk_idx)))*scale_pk_total(i), '-.', 'Color', c_ckf, 'LineWidth', 0.8);
    ylabel(pk_labels_ekf{i}); grid on;
    if i <= 3, title(pk_labels_ekf{i}); end
    if i >= 7, xlabel('Time (s)'); end
    if i == 1, legend('EKF','UKF','CKF','Location','best'); end
end
try sgtitle('Filter Standard Deviation (sqrt of Pk diagonal)'); catch; end

fprintf('\nAll plots generated. Simulation complete!\n');
fprintf('Note: EKF uses error-state; UKF/CKF use total-state propagation.\n');
fprintf('      Differences are most visible during GPS outage and maneuvers.\n');

%% ======================== Helper: RMS function =======================
function r = rms(x)
    r = sqrt(mean(x.^2, 1));
end
