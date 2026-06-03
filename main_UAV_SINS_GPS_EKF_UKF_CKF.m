% =========================================================================
%  UAV INS/GPS Integrated Navigation Simulation
%  EKF vs UKF vs CKF Comparison
%  Features: Nonlinear sigma/cubature propagation + GPS outage scenario
% =========================================================================
%  Task:    Fixed-wing medium UAV (60 m/s cruise) reconnaissance/patrol
%  States:  15-state SINS error model
%           x = [phi_E, phi_N, phi_U, dvE, dvN, dvU,
%                dLat, dLon, dAlt, ebx, eby, ebz, dbx, dby, dbz]'
%  Meas:    GPS position only (3-dim), 1 Hz
%  Filters: EKF  - linear Phi propagation (standard PSINS)
%           UKF  - nonlinear sigma-point propagation (31 points)
%           CKF  - nonlinear cubature-point propagation (30 points)
%  IMU:     Configurable: 'tactical' (0.5 deg/h) or 'mems' (30 deg/h)
%  GPS outage: Configurable (60 s for tactical, 150 s for MEMS)
%
%  IMPORTANT: With tactical-grade IMU, the error-state model is nearly
%  linear and EKF/UKF/CKF produce very similar results (this is correct).
%  Switch SCENARIO to 'mems' to see meaningful filter differences.
%
%  Requires: PSINS toolbox (psins151009) + ckf.m, sinserr_nl.m, ukf_tu_nl.m
% =========================================================================
% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation Example
% Based on PSINS toolbox by Gongmin Yan, Northwestern Polytechnical University

clear; clc; close all;
rng(42);  % fix random seed for reproducibility

%% ===================== SCENARIO SWITCH ===============================
% Choose IMU grade:  'tactical' - standard tactical IMU (0.5 deg/h)
%                    'mems'     - consumer MEMS IMU (30 deg/h)
%
% With tactical-grade IMU, the error-state model is nearly linear and
% EKF/UKF/CKF will produce very similar results (theoretically correct).
% Switch to 'mems' to see meaningful differences between the three filters.
SCENARIO = 'mems';
% 如果想切回战术级场景，只需把第 36 行改为 SCENARIO = 'tactical';
% =====================================================================

fprintf('============================================================\n');
fprintf('  UAV INS/GPS Integrated Navigation Simulation\n');
fprintf('  EKF vs UKF vs CKF Comparison\n');
fprintf('  Scenario: %s    (change SCENARIO variable to switch)\n', upper(SCENARIO));
fprintf('============================================================\n\n');

%% ======================== 0. Initialize PSINS ========================
glvs;                     % global variables initialization
psinstypedef(153);        % 15-state, position measurement (3-dim)

%% ======================== 1. Trajectory Generation ===================
fprintf('[1/6] Generating UAV flight trajectory...\n');
ts = 0.01;               % IMU sampling interval: 10 ms (100 Hz)

% Initial conditions: Xi'an area, heading North, 60 m/s, altitude 300 m
att0 = [0; 0; 0] * pi/180;          % [pitch; roll; yaw] = 0, heading North
vn0  = [0; 60; 0];                   % [vE; vN; vU] m/s
pos0 = [34.25; 108.92; 300] .* [pi/180; pi/180; 1];
avp0 = [att0; vn0; pos0];

% Build trajectory segments
initvel = 60;
seg = trjsegment([], 'init', initvel);

% Phase 1: Climb (0~80 s)
seg = trjsegment(seg, 'climb', 5, 2, 0, 30);
seg = trjsegment(seg, 'uniform', 40);

% Phase 2: Cruise (80~180 s)
seg = trjsegment(seg, 'uniform', 100);

% Phase 3: S-turn patrol (180~360 s)  *** GPS outage occurs here ***
seg = trjsegment(seg, 'coturnright', 45, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 20);
seg = trjsegment(seg, 'coturnleft', 45, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 20);

% Phase 4: 360-degree orbit (360~480 s)
seg = trjsegment(seg, 'coturnleft', 90, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 30);

% Phase 5: Return cruise (480~540 s)
seg = trjsegment(seg, 'accelerate', 10, 0, 1);
seg = trjsegment(seg, 'uniform', 40);

% Phase 6: Final level (540~600 s)
seg = trjsegment(seg, 'deaccelerate', 10, 0, 1);
seg = trjsegment(seg, 'uniform', 30);

trj = trjsimu(avp0, seg.wat, ts);
fprintf('   Trajectory: %.1f s, %d samples\n\n', trj.imu(end,7), size(trj.imu,1));

%% ======================== 2. Sensor Error Settings ===================
fprintf('[2/6] Setting sensor errors (scenario: %s)...\n', SCENARIO);

switch SCENARIO
    case 'tactical'
        % Tactical-grade IMU:
        %   Gyro bias 0.5 deg/h, Acc bias 500 ug
        %   ARW 0.05 deg/sqrt(h), VRW 50 ug/sqrt(Hz)
        gyro_dph = 0.5;  acc_ug = 500;
        imuerr = imuerrset(gyro_dph, acc_ug, 0.05, 50);
        % Initial alignment errors
        davp0 = avpseterr([1; 1; 5], [0.3; 0.3; 0.5], [10; 10; 15]);
        % GPS outage: 60 s during S-turn
        gps_outage_start = 250;
        gps_outage_end   = 310;
        
    case 'mems'
        % Consumer MEMS IMU:
        %   Gyro bias 30 deg/h, Acc bias 10000 ug (10 mg)
        %   ARW 1.0 deg/sqrt(h), VRW 500 ug/sqrt(Hz)
        gyro_dph = 30;  acc_ug = 10000;
        imuerr = imuerrset(gyro_dph, acc_ug, 1.0, 500);
        % Larger initial errors (typical for MEMS)
        davp0 = avpseterr([2; 2; 10], [0.5; 0.5; 1.0], [20; 20; 30]);
        % Longer GPS outage: 150 s covering S-turn + orbit entry
        gps_outage_start = 200;
        gps_outage_end   = 350;
        
    otherwise
        error('Unknown SCENARIO: %s. Use ''tactical'' or ''mems''.', SCENARIO);
end

imu = imuadderr(trj.imu, imuerr);

% GPS noise: position-only, 1 Hz
dpos_gps_m = [2.5; 2.5; 5.0];   % 1-sigma in meters [H, H, V]
Re = 6378137;  lat0_rad = pos0(1);
dpos_gps = [dpos_gps_m(1)/Re; dpos_gps_m(2)/(Re*cos(lat0_rad)); dpos_gps_m(3)];

fprintf('   IMU: gyro %.1f deg/h, acc %d ug\n', gyro_dph, acc_ug);
fprintf('   GPS: 2.5 m(H), 5.0 m(V)\n');
fprintf('   GPS outage: %.0f - %.0f s (%.0f s)\n', ...
    gps_outage_start, gps_outage_end, gps_outage_end-gps_outage_start);
fprintf('   Initial att err: %.1f/%.1f/%.1f deg\n\n', ...
    davp0(1)*180/pi, davp0(2)*180/pi, davp0(3)*180/pi);

%% ======================== 3. INS Initialization ======================
fprintf('[3/6] Initializing SINS and Kalman filters...\n');

[nn, ts_imu, nts] = nnts(4, trj.ts);   % nn=4 subsamples per KF step

% Three independent INS copies with identical initial errors
ins_ekf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_ukf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_ckf = insinit(avpadderr(trj.avp0, davp0), ts_imu);

%% ======================== 4. Kalman Filter Setup =====================
% --- EKF (standard PSINS kfupdate) ---
kf_ekf = kfinit(nts, davp0, imuerr);
kf_ekf.Rk = diag(dpos_gps.^2);

% --- UKF (nonlinear sigma-point time update) ---
kf_ukf = [];
kf_ukf.xk       = zeros(15, 1);
kf_ukf.Pxk      = kf_ekf.Pxk;
kf_ukf.Qk       = kf_ekf.Qk;
kf_ukf.Rk       = kf_ekf.Rk;
kf_ukf.Hk       = kf_ekf.Hk;
kf_ukf.Phikk_1  = eye(15);
kf_ukf.n        = 15;
kf_ukf.m        = 3;
kf_ukf.adaptive = 0;
kf_ukf.fading   = 1;
kf_ukf.xtau     = ones(15,1)*eps;   % full immediate feedback
kf_ukf.T_fb     = 1;
kf_ukf.xfb      = zeros(15, 1);
xtau_tmp = kf_ukf.xtau;
xtau_tmp(xtau_tmp < kf_ukf.T_fb) = kf_ukf.T_fb;
kf_ukf.coef_fb = kf_ukf.T_fb ./ xtau_tmp;

% --- CKF (nonlinear cubature-point time update) ---
kf_ckf = [];
kf_ckf.xk       = zeros(15, 1);
kf_ckf.Pxk      = kf_ekf.Pxk;
kf_ckf.Qk       = kf_ekf.Qk;
kf_ckf.Rk       = kf_ekf.Rk;
kf_ckf.Hk       = kf_ekf.Hk;
kf_ckf.Phikk_1  = eye(15);
kf_ckf.n        = 15;
kf_ckf.m        = 3;
kf_ckf.adaptive = 0;
kf_ckf.fading   = 1;
kf_ckf.xtau     = ones(15,1)*eps;
kf_ckf.T_fb     = 1;
kf_ckf.xfb      = zeros(15, 1);
xtau_tmp = kf_ckf.xtau;
xtau_tmp(xtau_tmp < kf_ckf.T_fb) = kf_ckf.T_fb;
kf_ckf.coef_fb = kf_ckf.T_fb ./ xtau_tmp;

% Pre-set nonlinear propagation function for CKF (ckf.m checks isfield)
kf_ckf.fx = @sinserr_nl;

fprintf('   EKF:  linear Phi propagation (standard)\n');
fprintf('   UKF:  nonlinear sigma-point propagation (2n+1 = 31 points)\n');
fprintf('   CKF:  nonlinear cubature-point propagation (2n = 30 points)\n\n');

%% ======================== 5. Main Navigation Loop ====================
fprintf('[4/6] Running navigation simulation...\n');
fprintf('   GPS outage: %.0f - %.0f s\n', gps_outage_start, gps_outage_end);

len = size(imu, 1);
gps_dt = 1;  % GPS update interval: 1 s

% Pre-allocate (store at every 1 Hz epoch, including outage)
nout = fix(len * ts_imu / gps_dt) + 10;
avp_ekf  = zeros(nout, 10);    % [att(3), vn(3), pos(3), t]
avp_ukf  = zeros(nout, 10);
avp_ckf  = zeros(nout, 10);
xkpk_ekf = zeros(nout, 31);    % [xk(15), diag(Pk)(15), t]
xkpk_ukf = zeros(nout, 31);
xkpk_ckf = zeros(nout, 31);
gps_flag = zeros(nout, 1);     % 1=GPS available, 0=outage

ki = 1;
t_start = tic;
progress_step = floor(len/nn/20);
progress_cnt  = 0;

for k = 1:nn:len-nn+1
    k1  = k + nn - 1;
    wvm = imu(k:k1, 1:6);
    t   = imu(k1, end);
    
    %% --- INS mechanization update (three independent copies) ---
    ins_ekf = insupdate(ins_ekf, wvm);
    ins_ukf = insupdate(ins_ukf, wvm);
    ins_ckf = insupdate(ins_ckf, wvm);
    
    %% --- EKF time update (linear: Phi * x) ---
    kf_ekf.Phikk_1 = kffk(ins_ekf);
    kf_ekf = kfupdate(kf_ekf);          % time update only
    
    %% --- UKF time update (nonlinear sigma-point propagation) ---
    Phi_ukf = kffk(ins_ukf);
    fb_ukf  = sum(wvm(:,4:6), 1)' / nts;          % avg specific force (body)
    fn_ukf  = ins_ukf.Cnb * fb_ukf;                % specific force in n-frame
    para_ukf.Phi = Phi_ukf;
    para_ukf.nts = nts;
    para_ukf.fn  = fn_ukf;
    kf_ukf = ukf_tu_nl(kf_ukf, @sinserr_nl, para_ukf);
    
    %% --- CKF time update (nonlinear cubature-point propagation) ---
    Phi_ckf = kffk(ins_ckf);
    fb_ckf  = sum(wvm(:,4:6), 1)' / nts;
    fn_ckf  = ins_ckf.Cnb * fb_ckf;
    para_ckf.Phi = Phi_ckf;
    para_ckf.nts = nts;
    para_ckf.fn  = fn_ckf;
    kf_ckf.px = para_ckf;              % update parameters for this step
    kf_ckf = ckf(kf_ckf);              % time update only (no yk)
    
    %% --- At 1 Hz: GPS measurement update + store results ---
    if mod(round(t*100), round(gps_dt*100)) == 0
        is_outage = (t >= gps_outage_start) && (t <= gps_outage_end);
        
        if ~is_outage
            % ---- Simulate GPS position measurement ----
            posGPS = trj.avp(k1, 7:9)' + dpos_gps .* randn(3, 1);
            
            % EKF measurement update + feedback
            kf_ekf = kfupdate(kf_ekf, ins_ekf.pos - posGPS, 'M');
            [kf_ekf, ins_ekf] = kffeedback(kf_ekf, ins_ekf, 1, 'vp');
            
            % UKF measurement update (linear H: z = H*x + v)
            yk_ukf = ins_ukf.pos - posGPS;
            kf_ukf.xkk_1   = kf_ukf.xk;
            kf_ukf.Pxkk_1  = kf_ukf.Pxk;
            kf_ukf.ykk_1   = kf_ukf.Hk * kf_ukf.xkk_1;
            kf_ukf.Pxykk_1 = kf_ukf.Pxkk_1 * kf_ukf.Hk';
            kf_ukf.Pykk_1  = kf_ukf.Hk * kf_ukf.Pxykk_1 + kf_ukf.Rk;
            kf_ukf.Kk  = kf_ukf.Pxykk_1 / kf_ukf.Pykk_1;
            kf_ukf.xk  = kf_ukf.xkk_1 + kf_ukf.Kk * (yk_ukf - kf_ukf.ykk_1);
            kf_ukf.Pxk = kf_ukf.Pxkk_1 - kf_ukf.Kk * kf_ukf.Pykk_1 * kf_ukf.Kk';
            kf_ukf.Pxk = (kf_ukf.Pxk + kf_ukf.Pxk') / 2;
            [kf_ukf, ins_ukf] = kffeedback(kf_ukf, ins_ukf, 1, 'vp');
            
            % CKF measurement update (linear H, inline)
            yk_ckf = ins_ckf.pos - posGPS;
            kf_ckf.xkk_1   = kf_ckf.xk;
            kf_ckf.Pxkk_1  = kf_ckf.Pxk;
            kf_ckf.ykk_1   = kf_ckf.Hk * kf_ckf.xkk_1;
            kf_ckf.Pxykk_1 = kf_ckf.Pxkk_1 * kf_ckf.Hk';
            kf_ckf.Pykk_1  = kf_ckf.Hk * kf_ckf.Pxykk_1 + kf_ckf.Rk;
            kf_ckf.Kk  = kf_ckf.Pxykk_1 / kf_ckf.Pykk_1;
            kf_ckf.xk  = kf_ckf.xkk_1 + kf_ckf.Kk * (yk_ckf - kf_ckf.ykk_1);
            kf_ckf.Pxk = kf_ckf.Pxkk_1 - kf_ckf.Kk * kf_ckf.Pykk_1 * kf_ckf.Kk';
            kf_ckf.Pxk = (kf_ckf.Pxk + kf_ckf.Pxk') / 2;
            [kf_ckf, ins_ckf] = kffeedback(kf_ckf, ins_ckf, 1, 'vp');
            
            gps_flag(ki) = 1;
        else
            gps_flag(ki) = 0;   % GPS outage: no measurement, no feedback
        end
        
        % ---- Store results (every 1 Hz, including during outage) ----
        avp_ekf(ki,:)  = [ins_ekf.avp', t];
        avp_ukf(ki,:)  = [ins_ukf.avp', t];
        avp_ckf(ki,:)  = [ins_ckf.avp', t];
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
avp_ekf  = avp_ekf(1:ki, :);
avp_ukf  = avp_ukf(1:ki, :);
avp_ckf  = avp_ckf(1:ki, :);
xkpk_ekf = xkpk_ekf(1:ki, :);
xkpk_ukf = xkpk_ukf(1:ki, :);
xkpk_ckf = xkpk_ckf(1:ki, :);
gps_flag = gps_flag(1:ki);

fprintf('   Simulation completed in %.1f seconds\n\n', t_elapsed);

%% ======================== 6. Error Analysis ==========================
fprintf('[5/6] Computing navigation errors...\n');

% AVP error w.r.t. truth
avperr_ekf = avpcmp(avp_ekf, trj.avp);
avperr_ukf = avpcmp(avp_ukf, trj.avp);
avperr_ckf = avpcmp(avp_ckf, trj.avp);

t_vec = avperr_ekf(:, end);

% Attitude errors -> arcmin
att_err_ekf = avperr_ekf(:, 1:3) * (180/pi*60);
att_err_ukf = avperr_ukf(:, 1:3) * (180/pi*60);
att_err_ckf = avperr_ckf(:, 1:3) * (180/pi*60);

% Velocity errors (m/s)
vel_err_ekf = avperr_ekf(:, 4:6);
vel_err_ukf = avperr_ukf(:, 4:6);
vel_err_ckf = avperr_ckf(:, 4:6);

% Position errors -> meters
clat = cos(trj.avp0(7));
pos_err_ekf = avperr_ekf(:, 7:9);
pos_err_ukf = avperr_ukf(:, 7:9);
pos_err_ckf = avperr_ckf(:, 7:9);
pos_err_ekf(:,1) = pos_err_ekf(:,1) * Re;            % lat -> m
pos_err_ekf(:,2) = pos_err_ekf(:,2) * Re * clat;      % lon -> m
pos_err_ukf(:,1) = pos_err_ukf(:,1) * Re;
pos_err_ukf(:,2) = pos_err_ukf(:,2) * Re * clat;
pos_err_ckf(:,1) = pos_err_ckf(:,1) * Re;
pos_err_ckf(:,2) = pos_err_ckf(:,2) * Re * clat;

% ---- RMS statistics for three periods ----
idx_conv   = (t_vec > 60) & (t_vec < gps_outage_start);     % converged, GPS on
idx_outage = (t_vec >= gps_outage_start) & (t_vec <= gps_outage_end);  % outage
idx_stable = t_vec > 60;                                      % overall (after conv)

rms_att = zeros(3,3,3);  rms_vel = zeros(3,3,3);  rms_pos = zeros(3,3,3);
periods   = {idx_conv, idx_outage, idx_stable};
att_errs  = {att_err_ekf, att_err_ukf, att_err_ckf};
vel_errs  = {vel_err_ekf, vel_err_ukf, vel_err_ckf};
pos_errs  = {pos_err_ekf, pos_err_ukf, pos_err_ckf};
for ip = 1:3
    for ifilt = 1:3
        rms_att(ip, ifilt, :) = rms_calc(att_errs{ifilt}(periods{ip}, :));
        rms_vel(ip, ifilt, :) = rms_calc(vel_errs{ifilt}(periods{ip}, :));
        rms_pos(ip, ifilt, :) = rms_calc(pos_errs{ifilt}(periods{ip}, :));
    end
end

%% ======================== 7. Print Statistics =========================
fprintf('\n[6/6] Navigation accuracy comparison:\n');

% --- Overall (after 60 s convergence) ---
print_table('OVERALL (t > 60 s)', rms_att, rms_vel, rms_pos, 3);

% --- GPS-available period ---
print_table('GPS AVAILABLE (60 s ~ 250 s)', rms_att, rms_vel, rms_pos, 1);

% --- GPS outage ---
print_table('GPS OUTAGE (250 s ~ 310 s)', rms_att, rms_vel, rms_pos, 2);

%% ======================== 8. Plot Results ============================
fprintf('Generating comparison plots...\n');

col_ekf = [0 0.45 0.74];   % blue
col_ukf = [0.85 0.33 0.10]; % red-orange
col_ckf = [0.47 0.67 0.19]; % green

% ---- Figure 1: Attitude Errors ----
figure('Name', 'Attitude Errors', 'Position', [50,400,950,620]);
attlbl = {'Pitch Error (arcmin)', 'Roll Error (arcmin)', 'Yaw Error (arcmin)'};
for i = 1:3
    subplot(3,1,i); hold on;
    plot(t_vec, att_err_ekf(:,i), '-',  'Color', col_ekf, 'LineWidth', 0.8);
    plot(t_vec, att_err_ukf(:,i), '--', 'Color', col_ukf, 'LineWidth', 0.8);
    plot(t_vec, att_err_ckf(:,i), '-.', 'Color', col_ckf, 'LineWidth', 0.8);
    add_outage_shade(gps_outage_start, gps_outage_end);
    ylabel(attlbl{i}); grid on;
    legend('EKF', 'UKF', 'CKF', 'Location', 'best');
    if i == 1, title('Attitude Estimation Errors'); end
    if i == 3, xlabel('Time (s)'); end
end

% ---- Figure 2: Velocity Errors ----
figure('Name', 'Velocity Errors', 'Position', [100,350,950,620]);
vellbl = {'East Vel Error (m/s)', 'North Vel Error (m/s)', 'Up Vel Error (m/s)'};
for i = 1:3
    subplot(3,1,i); hold on;
    plot(t_vec, vel_err_ekf(:,i), '-',  'Color', col_ekf, 'LineWidth', 0.8);
    plot(t_vec, vel_err_ukf(:,i), '--', 'Color', col_ukf, 'LineWidth', 0.8);
    plot(t_vec, vel_err_ckf(:,i), '-.', 'Color', col_ckf, 'LineWidth', 0.8);
    add_outage_shade(gps_outage_start, gps_outage_end);
    ylabel(vellbl{i}); grid on;
    legend('EKF', 'UKF', 'CKF', 'Location', 'best');
    if i == 1, title('Velocity Estimation Errors'); end
    if i == 3, xlabel('Time (s)'); end
end

% ---- Figure 3: Position Errors ----
figure('Name', 'Position Errors', 'Position', [150,300,950,620]);
poslbl = {'Lat Error (m)', 'Lon Error (m)', 'Alt Error (m)'};
for i = 1:3
    subplot(3,1,i); hold on;
    plot(t_vec, pos_err_ekf(:,i), '-',  'Color', col_ekf, 'LineWidth', 0.8);
    plot(t_vec, pos_err_ukf(:,i), '--', 'Color', col_ukf, 'LineWidth', 0.8);
    plot(t_vec, pos_err_ckf(:,i), '-.', 'Color', col_ckf, 'LineWidth', 0.8);
    add_outage_shade(gps_outage_start, gps_outage_end);
    ylabel(poslbl{i}); grid on;
    legend('EKF', 'UKF', 'CKF', 'Location', 'best');
    if i == 1, title('Position Estimation Errors'); end
    if i == 3, xlabel('Time (s)'); end
end

% ---- Figure 4: Trajectory + 3D Position Error ----
figure('Name', 'Trajectory & 3D Error', 'Position', [200,250,950,480]);
subplot(1,2,1);
lat0 = trj.avp0(7); lon0 = trj.avp0(8);
traj_E = (trj.avp(:,8) - lon0) * Re * cos(lat0);
traj_N = (trj.avp(:,7) - lat0) * Re;
plot(traj_E, traj_N, 'k-', 'LineWidth', 1.5); hold on;
plot(traj_E(1), traj_N(1), 'gs', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(traj_E(end), traj_N(end), 'rs', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
% highlight outage portion
idx_out_trj = (trj.avp(:,end) >= gps_outage_start) & (trj.avp(:,end) <= gps_outage_end);
plot(traj_E(idx_out_trj), traj_N(idx_out_trj), 'm-', 'LineWidth', 3);
xlabel('East (m)'); ylabel('North (m)');
title('UAV Ground Track');
legend('Trajectory', 'Start', 'End', 'GPS Outage', 'Location', 'best');
grid on; axis equal;

subplot(1,2,2); hold on;
pos3d_ekf = sqrt(sum(pos_err_ekf.^2, 2));
pos3d_ukf = sqrt(sum(pos_err_ukf.^2, 2));
pos3d_ckf = sqrt(sum(pos_err_ckf.^2, 2));
plot(t_vec, pos3d_ekf, '-',  'Color', col_ekf, 'LineWidth', 0.8);
plot(t_vec, pos3d_ukf, '--', 'Color', col_ukf, 'LineWidth', 0.8);
plot(t_vec, pos3d_ckf, '-.', 'Color', col_ckf, 'LineWidth', 0.8);
add_outage_shade(gps_outage_start, gps_outage_end);
xlabel('Time (s)'); ylabel('3D Position Error (m)');
title('3D Position Error');
legend('EKF', 'UKF', 'CKF', 'Location', 'best');
grid on;

% ---- Figure 5: Altitude Profile ----
figure('Name', 'Altitude Profile', 'Position', [250,200,900,350]);
plot(trj.avp(:,end), trj.avp(:,9), 'k-', 'LineWidth', 1.2);
add_outage_shade(gps_outage_start, gps_outage_end);
xlabel('Time (s)'); ylabel('Altitude (m)');
title('UAV Altitude Profile  (shaded = GPS outage)');
grid on;

% ---- Figure 6: Filter Std Dev ----
figure('Name', 'Filter Std Dev', 'Position', [300,150,980,700]);
pk_lbl = {'phi_E (arcmin)', 'phi_N (arcmin)', 'phi_U (arcmin)', ...
           'dvE (m/s)', 'dvN (m/s)', 'dvU (m/s)', ...
           'dLat (m)', 'dLon (m)', 'dAlt (m)'};
scale_pk = [180/pi*60, 180/pi*60, 180/pi*60, 1, 1, 1, Re, Re*clat, 1];
for i = 1:9
    subplot(3,3,i); hold on;
    pk_idx = 15 + i;
    plot(xkpk_ekf(:,end), sqrt(abs(xkpk_ekf(:,pk_idx)))*scale_pk(i), ...
         '-',  'Color', col_ekf, 'LineWidth', 0.8);
    plot(xkpk_ukf(:,end), sqrt(abs(xkpk_ukf(:,pk_idx)))*scale_pk(i), ...
         '--', 'Color', col_ukf, 'LineWidth', 0.8);
    plot(xkpk_ckf(:,end), sqrt(abs(xkpk_ckf(:,pk_idx)))*scale_pk(i), ...
         '-.', 'Color', col_ckf, 'LineWidth', 0.8);
    add_outage_shade(gps_outage_start, gps_outage_end);
    ylabel(pk_lbl{i}); grid on;
    if i <= 3, title(pk_lbl{i}); end
    if i >= 7, xlabel('Time (s)'); end
    if i == 1, legend('EKF','UKF','CKF','Location','best'); end
end
try sgtitle('Filter Standard Deviation (sqrt of P_k diagonal)'); catch; end

% ---- Figure 7: Zoomed GPS Outage + Recovery ----
t_zoom = [gps_outage_start-30, gps_outage_end+60];
figure('Name', 'GPS Outage Zoom', 'Position', [350,100,980,700]);

subplot(3,1,1); hold on;
plot(t_vec, att_err_ekf(:,3), '-',  'Color', col_ekf, 'LineWidth', 1);
plot(t_vec, att_err_ukf(:,3), '--', 'Color', col_ukf, 'LineWidth', 1);
plot(t_vec, att_err_ckf(:,3), '-.', 'Color', col_ckf, 'LineWidth', 1);
xlim(t_zoom);
add_outage_shade(gps_outage_start, gps_outage_end);
ylabel('Yaw Error (arcmin)'); grid on;
legend('EKF','UKF','CKF','Location','best');
title('GPS Outage Period - Zoomed View  (shaded = outage)');

subplot(3,1,2); hold on;
vel3d_ekf = sqrt(sum(vel_err_ekf.^2, 2));
vel3d_ukf = sqrt(sum(vel_err_ukf.^2, 2));
vel3d_ckf = sqrt(sum(vel_err_ckf.^2, 2));
plot(t_vec, vel3d_ekf, '-',  'Color', col_ekf, 'LineWidth', 1);
plot(t_vec, vel3d_ukf, '--', 'Color', col_ukf, 'LineWidth', 1);
plot(t_vec, vel3d_ckf, '-.', 'Color', col_ckf, 'LineWidth', 1);
xlim(t_zoom);
add_outage_shade(gps_outage_start, gps_outage_end);
ylabel('3D Velocity Error (m/s)'); grid on;
legend('EKF','UKF','CKF','Location','best');

subplot(3,1,3); hold on;
plot(t_vec, pos3d_ekf, '-',  'Color', col_ekf, 'LineWidth', 1);
plot(t_vec, pos3d_ukf, '--', 'Color', col_ukf, 'LineWidth', 1);
plot(t_vec, pos3d_ckf, '-.', 'Color', col_ckf, 'LineWidth', 1);
xlim(t_zoom);
add_outage_shade(gps_outage_start, gps_outage_end);
ylabel('3D Position Error (m)'); grid on;
legend('EKF','UKF','CKF','Location','best');
xlabel('Time (s)');

fprintf('\nAll plots generated. Simulation complete!\n');
fprintf('Note: During GPS outage (%.0f-%.0f s), INS errors accumulate freely.\n', ...
    gps_outage_start, gps_outage_end);
fprintf('The nonlinear propagation in UKF/CKF provides more accurate\n');
fprintf('covariance estimation, visible in the P_k standard deviation plots.\n');

%% ====================== Local Helper Functions =======================

function r = rms_calc(x)
% RMS along columns, skipping empty/all-zero input
    if isempty(x), r = zeros(1, size(x,2)); return; end
    r = sqrt(mean(x.^2, 1));
end

function print_table(title_str, rms_att, rms_vel, rms_pos, period_idx)
% Print formatted comparison table for one period
    ip = period_idx;
    fprintf('\n--- %s ---\n', title_str);
    fprintf('                        EKF        UKF        CKF       Unit\n');
    fprintf('  ---------------------------------------------------------------\n');
    lbl_a = {'Pitch', 'Roll ', 'Yaw  '};
    lbl_v = {'VE   ', 'VN   ', 'VU   '};
    lbl_p = {'Lat  ', 'Lon  ', 'Alt  '};
    for j = 1:3
        fprintf('  %s error:     %8.3f   %8.3f   %8.3f    arcmin\n', ...
            lbl_a{j}, rms_att(ip,1,j), rms_att(ip,2,j), rms_att(ip,3,j));
    end
    for j = 1:3
        fprintf('  %s error:     %8.4f   %8.4f   %8.4f    m/s\n', ...
            lbl_v{j}, rms_vel(ip,1,j), rms_vel(ip,2,j), rms_vel(ip,3,j));
    end
    for j = 1:3
        fprintf('  %s error:     %8.3f   %8.3f   %8.3f    m\n', ...
            lbl_p{j}, rms_pos(ip,1,j), rms_pos(ip,2,j), rms_pos(ip,3,j));
    end
end

function add_outage_shade(t_start, t_end)
% Add light red shading for GPS outage period (call AFTER all plot commands)
% Uses current ylim so the shade covers the full vertical extent.
    yl = ylim;
    h = patch([t_start, t_end, t_end, t_start], ...
              [yl(1), yl(1), yl(2), yl(2)], ...
              [1 0.85 0.85], 'EdgeColor', 'none', 'FaceAlpha', 0.4);
    ylim(yl);  % restore ylim (patch may shift it)
    try uistack(h, 'bottom'); catch; end  % send shade behind data
end
