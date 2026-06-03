% =========================================================================
%  UAV INS/GPS Integrated Navigation - Total-State with VBKF-NG
%  EKF (error-state) vs UKF (total-state) vs CKF (total-state) vs VBKF-NG
% =========================================================================
%  This version adds VBKF-NG (Variational Bayesian KF with Normal-Gamma)
%  to the total-state formulation comparison:
%    - EKF: standard error-state (industry baseline)
%    - UKF/CKF: total-state with sigma/cubature point propagation
%    - VBKF-NG: total-state with numerical Jacobian + VB noise estimation
%
%  VBKF-NG approach:
%    Time update:  Nonlinear SINS propagation + numerical Jacobian P predict
%    Meas update:  VB iterations with Normal-Gamma prior for R estimation
%
%  State vector for UKF/CKF/VBKF-NG (15x1, total-state):
%    x = [pitch, roll, yaw, vE, vN, vU, pN_m, pE_m, alt_m,
%         ebx, eby, ebz, dbx, dby, dbz]'
%    Position uses LOCAL METERS to avoid ill-conditioned covariance matrix.
%
%  Requires: PSINS toolbox + sins_total_propagate.m + ukf_tu_total.m
%            + ckf_tu_total.m + vbkf_ng_predict.m + vbkf_ng_update.m
% =========================================================================

clear; clc; close all;
fprintf('============================================================\n');
fprintf('  UAV INS/GPS - EKF / UKF / CKF / VBKF-NG Comparison\n');
fprintf('  Total-State Formulation with VB Noise Estimation\n');
fprintf('============================================================\n\n');

%% ======================== 0. Initialize PSINS ========================
glvs;
psinstypedef(153);        % 15-state, position measurement (3-dim)

%% ======================== 1. Scenario Selection ======================
SCENARIO = 'mems';  % 'tactical' or 'mems'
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
        gyro_bias = 0.5;    acc_bias  = 500;
        gyro_arw  = 0.05;   acc_vrw   = 50;
        att_err_init = [0.5; 0.5; 2.0];
        vel_err_init = [0.2; 0.2; 0.5];
        pos_err_init = [5; 5; 10];
        gps_h_acc = 2.5;    gps_v_acc = 5.0;
    case 'mems'
        gyro_bias = 30;      acc_bias  = 5000;
        gyro_arw  = 0.5;    acc_vrw   = 200;
        att_err_init = [2.0; 2.0; 10.0];
        vel_err_init = [1.0; 1.0; 2.0];
        pos_err_init = [20; 20; 30];
        gps_h_acc = 5.0;    gps_v_acc = 8.0;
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
GPS_OUTAGE_START = 250;
GPS_OUTAGE_END   = 310;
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
pos0_err = avp0_err(7:9);

% Reference point for local meters conversion
ref_lat0 = pos0(1);
ref_lon0 = pos0(2);

% --- Common total-state initialization ---
pN_init = (pos0_err(1) - ref_lat0) * Re;
pE_init = (pos0_err(2) - ref_lon0) * Re * cos(ref_lat0);
alt_init = pos0_err(3);
x0_total = [att0_err; vn0_err; pN_init; pE_init; alt_init; zeros(6,1)];

P0_att = diag((att_err_init * pi/180).^2);
P0_vel = diag(vel_err_init.^2);
P0_pos = diag(pos_err_init.^2);
P0_eb  = diag(ones(3,1) * (gyro_bias*pi/180/3600)^2);
P0_db  = diag(ones(3,1) * (acc_bias*1e-6*9.8)^2);
P0_total = blkdiag(P0_att, P0_vel, P0_pos, P0_eb, P0_db);

q_gyro = (gyro_arw * pi/180/60)^2;
q_accel = (acc_vrw * 1e-6 * 9.8)^2;
Qk_total = blkdiag(q_gyro*nts*eye(3), q_accel*nts*eye(3), ...
                    1e-6*eye(3), 1e-18*eye(3), 1e-18*eye(3));

Rk_total = diag([gps_h_acc^2; gps_h_acc^2; gps_v_acc^2]);
Hk_total = [zeros(3,3), zeros(3,3), eye(3), zeros(3,3), zeros(3,3)];

% --- UKF: total-state formulation ---
kf_ukf = [];
kf_ukf.n = 15;  kf_ukf.m = 3;
kf_ukf.xk = x0_total;  kf_ukf.Pxk = P0_total;
kf_ukf.Qk = Qk_total;  kf_ukf.Rk = Rk_total;
kf_ukf.Hk = Hk_total;

% --- CKF: total-state formulation ---
kf_ckf = [];
kf_ckf.n = 15;  kf_ckf.m = 3;
kf_ckf.xk = x0_total;  kf_ckf.Pxk = P0_total;
kf_ckf.Qk = Qk_total;  kf_ckf.Rk = Rk_total;
kf_ckf.Hk = Hk_total;

% --- VBKF-NG: total-state with VB noise estimation ---
kf_vb = [];
kf_vb.n = 15;  kf_vb.m = 3;
kf_vb.xk = x0_total;  kf_vb.Pxk = P0_total;
kf_vb.Qk = Qk_total;  kf_vb.Rk = Rk_total;
kf_vb.Hk = Hk_total;
% VB Normal-Gamma parameters
% Initialize such that b0/a0 = nominal R diagonal (known noise)
kf_vb.vb_rho = 1 - 1e-2;          % forgetting factor (close to 1 = slow adapt)
kf_vb.vb_N   = 5;                  % VB iterations
vb_a0 = 100 * ones(3, 1);          % large a0 = high confidence in prior
kf_vb.vb_a = vb_a0;
kf_vb.vb_b = vb_a0 .* diag(Rk_total);  % b0/a0 = R_nominal
kf_vb.Rk_vb = Rk_total;            % initial estimated R

fprintf('   EKF:     error-state (15-dim, standard PSINS)\n');
fprintf('   UKF:     total-state (15-dim, sigma point propagation)\n');
fprintf('   CKF:     total-state (15-dim, cubature point propagation)\n');
fprintf('   VBKF-NG: total-state (15-dim, VB Normal-Gamma R estimation)\n\n');

%% ======================== 6. Main Navigation Loop ====================
fprintf('[4/7] Running navigation simulation...\n');

len = size(imu, 1);
gps_dt = 1;

nout = fix(len * ts_imu) + 10;
avp_ekf = zeros(nout, 10);
avp_ukf = zeros(nout, 10);
avp_ckf = zeros(nout, 10);
avp_vb  = zeros(nout, 10);
xkpk_ekf = zeros(nout, 31);
xkpk_ukf = zeros(nout, 31);
xkpk_ckf = zeros(nout, 31);
xkpk_vb  = zeros(nout, 31);
Rvb_hist = zeros(nout, 4);   % [R11, R22, R33, t] VB estimated R history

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
    wm_step = sum(wvm(:, 1:3), 1)';
    vm_step = sum(wvm(:, 4:6), 1)';

    para_prop.wm  = wm_step;
    para_prop.vm  = vm_step;
    para_prop.nts = nts;
    para_prop.lat0 = ref_lat0;
    kf_ukf = ukf_tu_total(kf_ukf, @sins_total_propagate, para_prop);

    %% --- CKF: total-state propagation through SINS ---
    kf_ckf = ckf_tu_total(kf_ckf, @sins_total_propagate, para_prop);

    %% --- VBKF-NG: total-state propagation (numerical Jacobian) ---
    kf_vb = vbkf_ng_predict(kf_vb, @sins_total_propagate, para_prop);

    %% --- GPS measurement update at 1Hz ---
    if mod(round(t*100), round(gps_dt*100)) == 0
        gps_available = (t < GPS_OUTAGE_START) || (t > GPS_OUTAGE_END);

        if gps_available
            % Simulate GPS measurement
            posGPS_rad = trj.avp(k1, 7:9)' + dpos_gps .* randn(3, 1);

            % Convert GPS to local meters
            gpsN_m = (posGPS_rad(1) - ref_lat0) * Re;
            gpsE_m = (posGPS_rad(2) - ref_lon0) * Re * cos(ref_lat0);
            gpsU_m = posGPS_rad(3);
            posGPS_m = [gpsN_m; gpsE_m; gpsU_m];

            %% EKF measurement update
            kf_ekf = kfupdate(kf_ekf, ins_ekf.pos - posGPS_rad, 'M');
            [kf_ekf, ins_ekf] = kffeedback(kf_ekf, ins_ekf, 1, 'avp');

            %% UKF measurement update
            kf_ukf.xkk_1 = kf_ukf.xk;
            kf_ukf.Pxkk_1 = kf_ukf.Pxk;
            zhat_ukf = kf_ukf.Hk * kf_ukf.xkk_1;
            innov_ukf = posGPS_m - zhat_ukf;
            Pxz_ukf = kf_ukf.Pxkk_1 * kf_ukf.Hk';
            Pzz_ukf = kf_ukf.Hk * Pxz_ukf + kf_ukf.Rk;
            Pzz_ukf = (Pzz_ukf + Pzz_ukf') / 2;
            Kk_ukf = Pxz_ukf / Pzz_ukf;
            kf_ukf.xk = kf_ukf.xkk_1 + Kk_ukf * innov_ukf;
            kf_ukf.xk(1:3) = mod(kf_ukf.xk(1:3) + pi, 2*pi) - pi;
            kf_ukf.Pxk = kf_ukf.Pxkk_1 - Kk_ukf * Pzz_ukf * Kk_ukf';
            kf_ukf.Pxk = (kf_ukf.Pxk + kf_ukf.Pxk') / 2;

            %% CKF measurement update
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

            %% VBKF-NG measurement update (VB Normal-Gamma iterations)
            kf_vb = vbkf_ng_update(kf_vb, posGPS_m);
        end  % end gps_available

        %% Store results
        avp_ekf(ki,:) = [ins_ekf.avp', t];

        ukf_lat = ref_lat0 + kf_ukf.xk(7) / Re;
        ukf_lon = ref_lon0 + kf_ukf.xk(8) / (Re * cos(ref_lat0));
        ukf_alt = kf_ukf.xk(9);
        avp_ukf(ki,:) = [kf_ukf.xk(1:3)', kf_ukf.xk(4:6)', ukf_lat, ukf_lon, ukf_alt, t];

        ckf_lat = ref_lat0 + kf_ckf.xk(7) / Re;
        ckf_lon = ref_lon0 + kf_ckf.xk(8) / (Re * cos(ref_lat0));
        ckf_alt = kf_ckf.xk(9);
        avp_ckf(ki,:) = [kf_ckf.xk(1:3)', kf_ckf.xk(4:6)', ckf_lat, ckf_lon, ckf_alt, t];

        vb_lat = ref_lat0 + kf_vb.xk(7) / Re;
        vb_lon = ref_lon0 + kf_vb.xk(8) / (Re * cos(ref_lat0));
        vb_alt = kf_vb.xk(9);
        avp_vb(ki,:) = [kf_vb.xk(1:3)', kf_vb.xk(4:6)', vb_lat, vb_lon, vb_alt, t];

        xkpk_ekf(ki,:) = [kf_ekf.xk; diag(kf_ekf.Pxk); t]';
        xkpk_ukf(ki,:) = [kf_ukf.xk; diag(kf_ukf.Pxk); t]';
        xkpk_ckf(ki,:) = [kf_ckf.xk; diag(kf_ckf.Pxk); t]';
        xkpk_vb(ki,:)  = [kf_vb.xk;  diag(kf_vb.Pxk);  t]';

        % Record VB estimated R
        Rvb_diag = diag(kf_vb.Rk_vb);
        Rvb_hist(ki,:) = [Rvb_diag', t];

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
avp_vb  = avp_vb(1:ki, :);
xkpk_ekf = xkpk_ekf(1:ki, :);
xkpk_ukf = xkpk_ukf(1:ki, :);
xkpk_ckf = xkpk_ckf(1:ki, :);
xkpk_vb  = xkpk_vb(1:ki, :);
Rvb_hist = Rvb_hist(1:ki, :);

fprintf('   Simulation completed in %.1f seconds\n\n', t_elapsed);

%% ======================== 7. Error Analysis ==========================
fprintf('[5/7] Computing navigation errors...\n');

avperr_ekf = avpcmp(avp_ekf, trj.avp);
avperr_ukf = avpcmp(avp_ukf, trj.avp);
avperr_ckf = avpcmp(avp_ckf, trj.avp);
avperr_vb  = avpcmp(avp_vb,  trj.avp);

t_vec = avperr_ekf(:, end);

att_err_ekf = avperr_ekf(:, 1:3) * 180/pi * 60;
att_err_ukf = avperr_ukf(:, 1:3) * 180/pi * 60;
att_err_ckf = avperr_ckf(:, 1:3) * 180/pi * 60;
att_err_vb  = avperr_vb(:, 1:3)  * 180/pi * 60;

vel_err_ekf = avperr_ekf(:, 4:6);
vel_err_ukf = avperr_ukf(:, 4:6);
vel_err_ckf = avperr_ckf(:, 4:6);
vel_err_vb  = avperr_vb(:, 4:6);

clat = cos(trj.avp0(7));
pos_err_ekf = avperr_ekf(:, 7:9);
pos_err_ukf = avperr_ukf(:, 7:9);
pos_err_ckf = avperr_ckf(:, 7:9);
pos_err_vb  = avperr_vb(:, 7:9);
pos_err_ekf(:,1:2) = [pos_err_ekf(:,1)*Re, pos_err_ekf(:,2)*Re*clat];
pos_err_ukf(:,1:2) = [pos_err_ukf(:,1)*Re, pos_err_ukf(:,2)*Re*clat];
pos_err_ckf(:,1:2) = [pos_err_ckf(:,1)*Re, pos_err_ckf(:,2)*Re*clat];
pos_err_vb(:,1:2)  = [pos_err_vb(:,1)*Re,  pos_err_vb(:,2)*Re*clat];

% RMS (skip first 60s)
idx_stable = t_vec > 60;
rms_att = [rms(att_err_ekf(idx_stable,:)); rms(att_err_ukf(idx_stable,:)); ...
           rms(att_err_ckf(idx_stable,:)); rms(att_err_vb(idx_stable,:))];
rms_vel = [rms(vel_err_ekf(idx_stable,:)); rms(vel_err_ukf(idx_stable,:)); ...
           rms(vel_err_ckf(idx_stable,:)); rms(vel_err_vb(idx_stable,:))];
rms_pos = [rms(pos_err_ekf(idx_stable,:)); rms(pos_err_ukf(idx_stable,:)); ...
           rms(pos_err_ckf(idx_stable,:)); rms(pos_err_vb(idx_stable,:))];

% GPS outage period RMS
idx_outage = (t_vec >= GPS_OUTAGE_START) & (t_vec <= GPS_OUTAGE_END);
rms_pos_out = [rms(pos_err_ekf(idx_outage,:)); rms(pos_err_ukf(idx_outage,:)); ...
               rms(pos_err_ckf(idx_outage,:)); rms(pos_err_vb(idx_outage,:))];

%% ======================== 8. Print Statistics =========================
fprintf('\n[6/7] Navigation accuracy comparison:\n');
fprintf('=========================================================================\n');
fprintf('  Model: EKF=error-state | UKF/CKF=total-state | VBKF-NG=total+VB\n');
fprintf('=========================================================================\n');
names = {'EKF', 'UKF', 'CKF', 'VBKF-NG'};
fprintf('  Overall RMS (after 60s):    EKF        UKF        CKF     VBKF-NG  Unit\n');
fprintf('-------------------------------------------------------------------------\n');
labels_att = {'Pitch error:', 'Roll error: ', 'Yaw error:  '};
labels_vel = {'VE error:   ', 'VN error:   ', 'VU error:   '};
labels_pos = {'Lat error:  ', 'Lon error:  ', 'Alt error:  '};
for i = 1:3
    fprintf('  %s  %8.3f  %8.3f  %8.3f  %8.3f   arcmin\n', labels_att{i}, rms_att(:,i));
end
for i = 1:3
    fprintf('  %s  %8.4f  %8.4f  %8.4f  %8.4f   m/s\n', labels_vel{i}, rms_vel(:,i));
end
for i = 1:3
    fprintf('  %s  %8.3f  %8.3f  %8.3f  %8.3f   m\n', labels_pos{i}, rms_pos(:,i));
end
fprintf('-------------------------------------------------------------------------\n');
fprintf('  GPS Outage (%d~%ds):\n', GPS_OUTAGE_START, GPS_OUTAGE_END);
for i = 1:3
    fprintf('  %s  %8.3f  %8.3f  %8.3f  %8.3f   m\n', labels_pos{i}, rms_pos_out(:,i));
end
fprintf('=========================================================================\n\n');

%% ======================== 9. Plot Results ============================
fprintf('[7/7] Generating comparison plots...\n');

% Color scheme (4 filters)
c_ekf = [0, 0.447, 0.741];        % blue
c_ukf = [0.850, 0.325, 0.098];    % red-orange
c_ckf = [0.466, 0.674, 0.188];    % green
c_vb  = [0.635, 0.078, 0.184];    % dark red / crimson

ls_ekf = '-';  ls_ukf = '--';  ls_ckf = '-.';  ls_vb = ':';

% --- Figure 1: Attitude Errors ---
figure('Name', 'Attitude Errors - VBKF', 'Position', [50,400,1100,650]);
attlabel = {'Pitch Error (arcmin)', 'Roll Error (arcmin)', 'Yaw Error (arcmin)'};
for i = 1:3
    subplot(3,1,i);
    hold on;
    yl = [min([att_err_ekf(:,i); att_err_ukf(:,i); att_err_ckf(:,i); att_err_vb(:,i)]), ...
          max([att_err_ekf(:,i); att_err_ukf(:,i); att_err_ckf(:,i); att_err_vb(:,i)])];
    patch([GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
          [yl(1)*1.1, yl(1)*1.1, yl(2)*1.1, yl(2)*1.1], ...
          [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
    plot(t_vec, att_err_ekf(:,i), ls_ekf, 'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, att_err_ukf(:,i), ls_ukf, 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, att_err_ckf(:,i), ls_ckf, 'Color', c_ckf, 'LineWidth', 0.9);
    plot(t_vec, att_err_vb(:,i),  ls_vb,  'Color', c_vb,  'LineWidth', 1.2);
    ylabel(attlabel{i}); grid on;
    legend('GPS Outage', 'EKF', 'UKF', 'CKF', 'VBKF-NG', 'Location', 'best');
    if i == 1, title('Attitude Estimation Errors'); end
    if i == 3, xlabel('Time (s)'); end
end

% --- Figure 2: Velocity Errors ---
figure('Name', 'Velocity Errors - VBKF', 'Position', [100,350,1100,650]);
vellabel = {'East Vel Error (m/s)', 'North Vel Error (m/s)', 'Up Vel Error (m/s)'};
for i = 1:3
    subplot(3,1,i);
    hold on;
    yl = [min([vel_err_ekf(:,i); vel_err_ukf(:,i); vel_err_ckf(:,i); vel_err_vb(:,i)]), ...
          max([vel_err_ekf(:,i); vel_err_ukf(:,i); vel_err_ckf(:,i); vel_err_vb(:,i)])];
    patch([GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
          [yl(1)*1.1, yl(1)*1.1, yl(2)*1.1, yl(2)*1.1], ...
          [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
    plot(t_vec, vel_err_ekf(:,i), ls_ekf, 'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, vel_err_ukf(:,i), ls_ukf, 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, vel_err_ckf(:,i), ls_ckf, 'Color', c_ckf, 'LineWidth', 0.9);
    plot(t_vec, vel_err_vb(:,i),  ls_vb,  'Color', c_vb,  'LineWidth', 1.2);
    ylabel(vellabel{i}); grid on;
    legend('GPS Outage', 'EKF', 'UKF', 'CKF', 'VBKF-NG', 'Location', 'best');
    if i == 1, title('Velocity Estimation Errors'); end
    if i == 3, xlabel('Time (s)'); end
end

% --- Figure 3: Position Errors ---
figure('Name', 'Position Errors - VBKF', 'Position', [150,300,1100,650]);
poslabel = {'Lat Error (m)', 'Lon Error (m)', 'Alt Error (m)'};
for i = 1:3
    subplot(3,1,i);
    hold on;
    yl = [min([pos_err_ekf(:,i); pos_err_ukf(:,i); pos_err_ckf(:,i); pos_err_vb(:,i)]), ...
          max([pos_err_ekf(:,i); pos_err_ukf(:,i); pos_err_ckf(:,i); pos_err_vb(:,i)])];
    patch([GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
          [yl(1)*1.1, yl(1)*1.1, yl(2)*1.1, yl(2)*1.1], ...
          [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
    plot(t_vec, pos_err_ekf(:,i), ls_ekf, 'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, pos_err_ukf(:,i), ls_ukf, 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, pos_err_ckf(:,i), ls_ckf, 'Color', c_ckf, 'LineWidth', 0.9);
    plot(t_vec, pos_err_vb(:,i),  ls_vb,  'Color', c_vb,  'LineWidth', 1.2);
    ylabel(poslabel{i}); grid on;
    legend('GPS Outage', 'EKF', 'UKF', 'CKF', 'VBKF-NG', 'Location', 'best');
    if i == 1, title('Position Estimation Errors'); end
    if i == 3, xlabel('Time (s)'); end
end

% --- Figure 4: 3D Position Error + Trajectory ---
figure('Name', '3D Position Error - VBKF', 'Position', [200,250,1100,500]);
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
pos3d_ekf = sqrt(sum(pos_err_ekf.^2, 2));
pos3d_ukf = sqrt(sum(pos_err_ukf.^2, 2));
pos3d_ckf = sqrt(sum(pos_err_ckf.^2, 2));
pos3d_vb  = sqrt(sum(pos_err_vb.^2, 2));
hold on;
yl = [0, max([pos3d_ekf; pos3d_ukf; pos3d_ckf; pos3d_vb])];
patch([GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END, GPS_OUTAGE_START], ...
      [yl(1), yl(1), yl(2)*1.1, yl(2)*1.1], ...
      [1 0.9 0.9], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
plot(t_vec, pos3d_ekf, ls_ekf, 'Color', c_ekf, 'LineWidth', 0.9);
plot(t_vec, pos3d_ukf, ls_ukf, 'Color', c_ukf, 'LineWidth', 0.9);
plot(t_vec, pos3d_ckf, ls_ckf, 'Color', c_ckf, 'LineWidth', 0.9);
plot(t_vec, pos3d_vb,  ls_vb,  'Color', c_vb,  'LineWidth', 1.2);
xlabel('Time (s)'); ylabel('3D Position Error (m)');
title('3D Position Error Comparison');
legend('GPS Outage', 'EKF', 'UKF', 'CKF', 'VBKF-NG', 'Location', 'best');
grid on;

% --- Figure 5: VBKF-NG Estimated R ---
figure('Name', 'VB Estimated R', 'Position', [250,200,900,500]);
R_true = [gps_h_acc^2; gps_h_acc^2; gps_v_acc^2];
R_labels = {'R_{North} (m^2)', 'R_{East} (m^2)', 'R_{Up} (m^2)'};
for i = 1:3
    subplot(3,1,i);
    hold on;
    plot(Rvb_hist(:,4), Rvb_hist(:,i), '-', 'Color', c_vb, 'LineWidth', 1.2);
    yline(R_true(i), 'k--', 'LineWidth', 1.0);
    ylabel(R_labels{i}); grid on;
    legend('VB Estimated', 'True Value', 'Location', 'best');
    if i == 1, title('VBKF-NG: Measurement Noise Covariance R Estimation'); end
    if i == 3, xlabel('Time (s)'); end
end

% --- Figure 6: Filter Std Dev Comparison ---
figure('Name', 'Filter Std Dev - VBKF', 'Position', [300,150,1200,750]);
pk_labels = {'phi_E (arcmin)', 'phi_N (arcmin)', 'phi_U (arcmin)', ...
             'dvE (m/s)', 'dvN (m/s)', 'dvU (m/s)', ...
             'dLat (m)', 'dLon (m)', 'dAlt (m)'};
scale_pk_ekf = [180/pi*60, 180/pi*60, 180/pi*60, 1, 1, 1, Re, Re*clat, 1];
scale_pk_total = [180/pi*60, 180/pi*60, 180/pi*60, 1, 1, 1, 1, 1, 1];

for i = 1:9
    subplot(3,3,i);
    pk_idx = 15 + i;
    hold on;
    plot(xkpk_ekf(:,end), sqrt(abs(xkpk_ekf(:,pk_idx)))*scale_pk_ekf(i), ls_ekf, 'Color', c_ekf, 'LineWidth', 0.8);
    plot(xkpk_ukf(:,end), sqrt(abs(xkpk_ukf(:,pk_idx)))*scale_pk_total(i), ls_ukf, 'Color', c_ukf, 'LineWidth', 0.8);
    plot(xkpk_ckf(:,end), sqrt(abs(xkpk_ckf(:,pk_idx)))*scale_pk_total(i), ls_ckf, 'Color', c_ckf, 'LineWidth', 0.8);
    plot(xkpk_vb(:,end),  sqrt(abs(xkpk_vb(:,pk_idx)))*scale_pk_total(i), ls_vb, 'Color', c_vb, 'LineWidth', 1.0);
    ylabel(pk_labels{i}); grid on;
    if i <= 3, title(pk_labels{i}); end
    if i >= 7, xlabel('Time (s)'); end
    if i == 1, legend('EKF','UKF','CKF','VB','Location','best'); end
end
try sgtitle('Filter Standard Deviation (sqrt of Pk diagonal)'); catch; end

fprintf('\nAll plots generated. Simulation complete!\n');
fprintf('Filters: EKF(error-state), UKF/CKF(total-state), VBKF-NG(total+VB)\n');
fprintf('VBKF-NG uses Normal-Gamma VB to estimate measurement noise R online.\n');

%% ======================== Helper: RMS function =======================
function r = rms(x)
    r = sqrt(mean(x.^2, 1));
end
