% =========================================================================
%  UAV INS/GPS Integrated Navigation - 6-Filter Comparison
%  EKF vs UKF vs CKF vs VBKF-NG vs VBAKF-NG vs VBAKF-NG-DCS
% =========================================================================
%  GPS anomaly scenarios (5 types):
%    - Multipath-1 (130~180s): sudden 15x GPS noise
%    - GPS Outage  (250~310s): complete signal loss (60s)
%    - Degradation (380~460s): gradual 1x -> 8x -> 1x ramp
%    - Multipath-2 (490~520s): sudden 12x GPS noise
%    - Pulse Outliers (315~340s): isolated 100x spikes (every 5s)
%
%  Filters:
%    1. EKF:          standard error-state (PSINS kfupdate)
%    2. UKF:          error-state, fading memory factor (lambda=1.005)
%    3. CKF:          error-state, conservative Q (1.02x inflation)
%    4. VBKF-NG:      VB Normal-Gamma online R estimation
%    5. VBAKF-NG:     VB-NG R + NIS-adaptive Q (channel-specific, asymmetric)
%    6. VBAKF-NG-DCS: VBAKF-NG + DCS robust kernel (per-measurement outlier rejection)
%
%  Requires: PSINS toolbox + ckf.m + vbkf_ng_update.m
%            + vbakf_ng_update.m + vbakf_ng_dcs_update.m
% =========================================================================

clear; clc; close all;
rng(42);  % fixed seed for reproducible results
fprintf('============================================================\n');
fprintf('  UAV INS/GPS - 6-Filter Comparison\n');
fprintf('  EKF vs UKF vs CKF vs VBKF-NG vs VBAKF-NG vs VBAKF-NG-DCS\n');
fprintf('============================================================\n\n');

%% ======================== 0. Initialize PSINS ========================
glvs;
psinstypedef(153);

%% ======================== 1. Trajectory Generation ===================
fprintf('[1/8] Generating UAV flight trajectory...\n');
ts = 0.01;

att0 = [0; 0; 0] * pi/180;
vn0  = [0; 60; 0];
pos0 = [34.25; 108.92; 300] .* [pi/180; pi/180; 1];
avp0 = [att0; vn0; pos0];

initvel = 60;
seg = trjsegment([], 'init', initvel);
seg = trjsegment(seg, 'climb', 5, 2, 0, 30);
seg = trjsegment(seg, 'uniform', 40);
seg = trjsegment(seg, 'uniform', 100);
seg = trjsegment(seg, 'coturnright', 45, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 20);
seg = trjsegment(seg, 'coturnleft', 45, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 20);
seg = trjsegment(seg, 'coturnleft', 90, 4, 0, 3);
seg = trjsegment(seg, 'uniform', 30);
seg = trjsegment(seg, 'accelerate', 10, 0, 1);
seg = trjsegment(seg, 'uniform', 40);
seg = trjsegment(seg, 'deaccelerate', 10, 0, 1);
seg = trjsegment(seg, 'uniform', 30);
trj = trjsimu(avp0, seg.wat, ts);
fprintf('   Trajectory: %.1f s, %d samples\n\n', trj.imu(end,7), size(trj.imu,1));

%% ======================== 2. Sensor Error Settings ===================
fprintf('[2/8] Setting sensor errors (MEMS-grade IMU)...\n');

gyro_bias = 30;      acc_bias  = 5000;
gyro_arw  = 0.5;     acc_vrw   = 200;
att_err_init = [2.0; 2.0; 10.0];
vel_err_init = [1.0; 1.0; 2.0];
pos_err_init = [20; 20; 30];
gps_h_acc = 5.0;     gps_v_acc = 8.0;

imuerr = imuerrset(gyro_bias, acc_bias, gyro_arw, acc_vrw);
imu = imuadderr(trj.imu, imuerr);

dpos_gps_m = [gps_h_acc; gps_h_acc; gps_v_acc];
Re = 6378137; lat0_rad = pos0(1);
dpos_gps = [dpos_gps_m(1)/Re; dpos_gps_m(2)/(Re*cos(lat0_rad)); dpos_gps_m(3)];
davp0 = avpseterr(att_err_init, vel_err_init, pos_err_init);

fprintf('   Gyro bias: %.1f deg/h, Acc bias: %d ug\n', gyro_bias, acc_bias);
fprintf('   Initial att err: %.1f/%.1f/%.1f deg\n', att_err_init);
fprintf('   GPS accuracy: %.1fm(H), %.1fm(V)\n\n', gps_h_acc, gps_v_acc);

%% ======================== 3. GPS Anomaly Definition ==================
fprintf('[3/8] Defining GPS anomaly scenarios (5 types)...\n');

GPS_OUTAGE_START = 250;   GPS_OUTAGE_END = 310;
GPS_MULTI_START  = 130;   GPS_MULTI_END  = 180;
GPS_DEGRAD_START = 380;   GPS_DEGRAD_END = 460;
GPS_MULTI2_START = 490;   GPS_MULTI2_END = 520;
GPS_PULSE_START  = 315;   GPS_PULSE_END  = 340;
GPS_PULSE_SCALE  = 100;   % 100x noise for pulse outliers
GPS_PULSE_PERIOD = 5;     % outlier every 5 seconds within pulse window

fprintf('   Multipath-1:     %d ~ %d s (15x noise, %ds)\n', GPS_MULTI_START, GPS_MULTI_END, GPS_MULTI_END-GPS_MULTI_START);
fprintf('   GPS Outage:      %d ~ %d s (complete, %ds)\n', GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END-GPS_OUTAGE_START);
fprintf('   Degradation:     %d ~ %d s (1~8x ramp, %ds)\n', GPS_DEGRAD_START, GPS_DEGRAD_END, GPS_DEGRAD_END-GPS_DEGRAD_START);
fprintf('   Multipath-2:     %d ~ %d s (12x noise, %ds)\n', GPS_MULTI2_START, GPS_MULTI2_END, GPS_MULTI2_END-GPS_MULTI2_START);
fprintf('   Pulse Outliers:  %d ~ %d s (%dx spikes every %ds)\n\n', GPS_PULSE_START, GPS_PULSE_END, GPS_PULSE_SCALE, GPS_PULSE_PERIOD);

%% ======================== 4. INS & Filter Initialization =============
fprintf('[4/8] Initializing SINS and 6 Kalman filters...\n');

[nn, ts_imu, nts] = nnts(4, trj.ts);

% --- 6 independent INS copies ---
ins_ekf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_ukf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_ckf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_vb  = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_vba = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_dcs = insinit(avpadderr(trj.avp0, davp0), ts_imu);

% --- EKF ---
kf_ekf = kfinit(nts, davp0, imuerr);
kf_ekf.Rk = diag(dpos_gps.^2);

% --- UKF ---
kf_ukf = [];
kf_ukf.xk = zeros(15,1); kf_ukf.Pxk = kf_ekf.Pxk;
kf_ukf.Qk = kf_ekf.Qk;  kf_ukf.Rk = kf_ekf.Rk;
kf_ukf.Hk = kf_ekf.Hk;   kf_ukf.Phikk_1 = eye(15);
kf_ukf.n = 15; kf_ukf.m = 3;
kf_ukf.adaptive = 0; kf_ukf.fading = 1;
kf_ukf.lambda_f = 1.00005;
kf_ukf.xtau = ones(15,1)*eps; kf_ukf.T_fb = 1;
kf_ukf.xfb = zeros(15,1);
xtau_tmp = kf_ukf.xtau; xtau_tmp(xtau_tmp<kf_ukf.T_fb) = kf_ukf.T_fb;
kf_ukf.coef_fb = kf_ukf.T_fb ./ xtau_tmp;

% --- CKF ---
kf_ckf = [];
kf_ckf.xk = zeros(15,1); kf_ckf.Pxk = kf_ekf.Pxk;
kf_ckf.Qk = kf_ekf.Qk;  kf_ckf.Qk_inflated = kf_ekf.Qk * 1.02;
kf_ckf.Rk = kf_ekf.Rk;   kf_ckf.Hk = kf_ekf.Hk;
kf_ckf.Phikk_1 = eye(15);
kf_ckf.n = 15; kf_ckf.m = 3;
kf_ckf.adaptive = 0; kf_ckf.fading = 1;
kf_ckf.xtau = ones(15,1)*eps; kf_ckf.T_fb = 1;
kf_ckf.xfb = zeros(15,1);
xtau_tmp = kf_ckf.xtau; xtau_tmp(xtau_tmp<kf_ckf.T_fb) = kf_ckf.T_fb;
kf_ckf.coef_fb = kf_ckf.T_fb ./ xtau_tmp;

% --- VBKF-NG ---
kf_vb = [];
kf_vb.xk = zeros(15,1); kf_vb.Pxk = kf_ekf.Pxk;
kf_vb.Qk = kf_ekf.Qk;  kf_vb.Rk = kf_ekf.Rk;
kf_vb.Hk = kf_ekf.Hk;   kf_vb.Phikk_1 = eye(15);
kf_vb.n = 15; kf_vb.m = 3;
kf_vb.adaptive = 0; kf_vb.fading = 1;
kf_vb.xtau = ones(15,1)*eps; kf_vb.T_fb = 1;
kf_vb.xfb = zeros(15,1);
xtau_tmp = kf_vb.xtau; xtau_tmp(xtau_tmp<kf_vb.T_fb) = kf_vb.T_fb;
kf_vb.coef_fb = kf_vb.T_fb ./ xtau_tmp;
kf_vb.vb_rho = 1 - 5e-2;
kf_vb.vb_N = 5;
vb_a0 = 50 * ones(3,1);
kf_vb.vb_a0 = vb_a0; kf_vb.vb_a = vb_a0;
kf_vb.vb_b = vb_a0 .* diag(kf_vb.Rk);

% --- VBAKF-NG ---
kf_vba = [];
kf_vba.xk = zeros(15,1); kf_vba.Pxk = kf_ekf.Pxk;
kf_vba.Qk = kf_ekf.Qk;  kf_vba.Qk_base = kf_ekf.Qk;
kf_vba.Rk = kf_ekf.Rk;   kf_vba.Hk = kf_ekf.Hk;
kf_vba.Phikk_1 = eye(15);
kf_vba.n = 15; kf_vba.m = 3;
kf_vba.adaptive = 0; kf_vba.fading = 1;
kf_vba.xtau = ones(15,1)*eps; kf_vba.T_fb = 1;
kf_vba.xfb = zeros(15,1);
xtau_tmp = kf_vba.xtau; xtau_tmp(xtau_tmp<kf_vba.T_fb) = kf_vba.T_fb;
kf_vba.coef_fb = kf_vba.T_fb ./ xtau_tmp;
kf_vba.vb_rho_a = 1 - 6e-2;
kf_vba.vb_N_a = 10;
vba_a0 = 25 * ones(3,1);
kf_vba.vb_a0 = vba_a0; kf_vba.vb_a = vba_a0;
kf_vba.vb_b = vba_a0 .* diag(kf_vba.Rk);
kf_vba.vb_rho_recovery = 0.85;
kf_vba.vb_b0 = vba_a0 .* diag(kf_vba.Rk);
kf_vba.q_scale = 1.0;
kf_vba.q_alpha = 0.30;
kf_vba.q_alpha_down = 0.70;
kf_vba.q_idx = 7:9;
kf_vba.nis_win = ones(5,1) * 3.0;
kf_vba.nis_winlen = 5;
kf_vba.R_min = 0.01 * diag(kf_vba.Rk);
kf_vba.chi2_thresh = 16.27;
kf_vba.q_cap = 15.0;
kf_vba.vb_N_min = 3;
kf_vba.vb_tol = 1e-4;
kf_vba.vb_iter = 0;

% --- VBAKF-NG-DCS: same base as VBAKF-NG + DCS parameters ---
kf_dcs = [];
kf_dcs.xk = zeros(15,1); kf_dcs.Pxk = kf_ekf.Pxk;
kf_dcs.Qk = kf_ekf.Qk;  kf_dcs.Qk_base = kf_ekf.Qk;
kf_dcs.Rk = kf_ekf.Rk;   kf_dcs.Hk = kf_ekf.Hk;
kf_dcs.Phikk_1 = eye(15);
kf_dcs.n = 15; kf_dcs.m = 3;
kf_dcs.adaptive = 0; kf_dcs.fading = 1;
kf_dcs.xtau = ones(15,1)*eps; kf_dcs.T_fb = 1;
kf_dcs.xfb = zeros(15,1);
xtau_tmp = kf_dcs.xtau; xtau_tmp(xtau_tmp<kf_dcs.T_fb) = kf_dcs.T_fb;
kf_dcs.coef_fb = kf_dcs.T_fb ./ xtau_tmp;
% VB R parameters (identical to VBAKF-NG)
kf_dcs.vb_rho_a = 1 - 6e-2;
kf_dcs.vb_N_a = 10;
kf_dcs.vb_a0 = vba_a0; kf_dcs.vb_a = vba_a0;
kf_dcs.vb_b = vba_a0 .* diag(kf_dcs.Rk);
kf_dcs.vb_rho_recovery = 0.85;
kf_dcs.vb_b0 = vba_a0 .* diag(kf_dcs.Rk);
% Adaptive Q parameters (identical to VBAKF-NG)
kf_dcs.q_scale = 1.0;
kf_dcs.q_alpha = 0.30;
kf_dcs.q_alpha_down = 0.70;
kf_dcs.q_idx = 7:9;
kf_dcs.nis_win = ones(5,1) * 3.0;
kf_dcs.nis_winlen = 5;
kf_dcs.R_min = 0.01 * diag(kf_dcs.Rk);
kf_dcs.chi2_thresh = 16.27;
kf_dcs.q_cap = 15.0;
% Adaptive VB iteration
kf_dcs.vb_N_min = 3;
kf_dcs.vb_tol = 1e-4;
kf_dcs.vb_iter = 0;
% DCS kernel parameters (NEW)
kf_dcs.dcs_theta   = 2.35;    % optimal tuning parameter (95% RE on N(0,1))
kf_dcs.dcs_psi_min = 0.01;    % weight floor (max 100x R inflation)
kf_dcs.dcs_weights = ones(3,1); % diagnostic output

fprintf('   EKF:          error-state, standard PSINS\n');
fprintf('   UKF:          error-state, fading memory (lambda=%.3f)\n', kf_ukf.lambda_f);
fprintf('   CKF:          error-state, conservative Q (1.02x)\n');
fprintf('   VBKF-NG:      VB Normal-Gamma R (rho=%.2f, N=%d)\n', kf_vb.vb_rho, kf_vb.vb_N);
fprintf('   VBAKF-NG:     VB-NG R + adaptive Q (rho=%.2f/%.2f, N=%d)\n', kf_vba.vb_rho_a, kf_vba.vb_rho_recovery, kf_vba.vb_N_a);
fprintf('   VBAKF-NG-DCS: + DCS robust kernel (theta=%.2f)\n\n', kf_dcs.dcs_theta);

%% ======================== 5. Main Navigation Loop ====================
fprintf('[5/8] Running navigation simulation...\n');

len = length(imu);
gps_dt = 1;

nout = fix(len * ts_imu) + 10;
avp_ekf = zeros(nout,10); avp_ukf = zeros(nout,10); avp_ckf = zeros(nout,10);
avp_vb  = zeros(nout,10); avp_vba = zeros(nout,10); avp_dcs = zeros(nout,10);

xkpk_ekf = zeros(nout,31); xkpk_ukf = zeros(nout,31); xkpk_ckf = zeros(nout,31);
xkpk_vb  = zeros(nout,31); xkpk_vba = zeros(nout,31); xkpk_dcs = zeros(nout,31);

R_adapt_vb  = zeros(nout,3);
R_adapt_vba = zeros(nout,3);
R_adapt_dcs = zeros(nout,3);
Q_scale_vba = zeros(nout,1);
Q_scale_dcs = zeros(nout,1);
VB_iter_vba = zeros(nout,1);
VB_iter_dcs = zeros(nout,1);
DCS_psi_log = zeros(nout,3);     % DCS weights diagnostic
pulse_flag  = zeros(nout,1);     % mark pulse outlier epochs

ki = 1;
t_start = tic;
progress_step = floor(len/nn/20);
progress_cnt = 0;

for k = 1:nn:len-nn+1
    k1 = k + nn - 1;
    wvm = imu(k:k1, 1:6);
    t = imu(k1, end);
    
    %% INS mechanization update (6 independent copies)
    ins_ekf = insupdate(ins_ekf, wvm);
    ins_ukf = insupdate(ins_ukf, wvm);
    ins_ckf = insupdate(ins_ckf, wvm);
    ins_vb  = insupdate(ins_vb, wvm);
    ins_vba = insupdate(ins_vba, wvm);
    ins_dcs = insupdate(ins_dcs, wvm);
    
    %% Time updates (all error-state)
    kf_ekf.Phikk_1 = kffk(ins_ekf);
    kf_ekf = kfupdate(kf_ekf);
    
    kf_ukf.Phikk_1 = kffk(ins_ukf);
    kf_ukf.xkk_1 = kf_ukf.Phikk_1 * kf_ukf.xk;
    kf_ukf.Pxkk_1 = kf_ukf.lambda_f * (kf_ukf.Phikk_1 * kf_ukf.Pxk * kf_ukf.Phikk_1') + kf_ukf.Qk;
    kf_ukf.xk = kf_ukf.xkk_1; kf_ukf.Pxk = kf_ukf.Pxkk_1;
    
    kf_ckf.Phikk_1 = kffk(ins_ckf);
    kf_ckf.xkk_1 = kf_ckf.Phikk_1 * kf_ckf.xk;
    kf_ckf.Pxkk_1 = kf_ckf.Phikk_1 * kf_ckf.Pxk * kf_ckf.Phikk_1' + kf_ckf.Qk_inflated;
    kf_ckf.xk = kf_ckf.xkk_1; kf_ckf.Pxk = kf_ckf.Pxkk_1;
    
    kf_vb.Phikk_1 = kffk(ins_vb);
    kf_vb.xkk_1 = kf_vb.Phikk_1 * kf_vb.xk;
    kf_vb.Pxkk_1 = kf_vb.Phikk_1 * kf_vb.Pxk * kf_vb.Phikk_1' + kf_vb.Qk;
    kf_vb.xk = kf_vb.xkk_1; kf_vb.Pxk = kf_vb.Pxkk_1;
    
    kf_vba.Phikk_1 = kffk(ins_vba);
    kf_vba.xkk_1 = kf_vba.Phikk_1 * kf_vba.xk;
    kf_vba.Pxkk_1 = kf_vba.Phikk_1 * kf_vba.Pxk * kf_vba.Phikk_1' + kf_vba.Qk_base;
    kf_vba.xk = kf_vba.xkk_1; kf_vba.Pxk = kf_vba.Pxkk_1;
    
    kf_dcs.Phikk_1 = kffk(ins_dcs);
    kf_dcs.xkk_1 = kf_dcs.Phikk_1 * kf_dcs.xk;
    kf_dcs.Pxkk_1 = kf_dcs.Phikk_1 * kf_dcs.Pxk * kf_dcs.Phikk_1' + kf_dcs.Qk_base;
    kf_dcs.xk = kf_dcs.xkk_1; kf_dcs.Pxk = kf_dcs.Pxkk_1;
    
    %% GPS measurement update at 1Hz
    if mod(round(t*100), round(gps_dt*100)) == 0
        
        % ----- Determine GPS noise (COMMON for all filters) -----
        noise_scale = 1.0;
        gps_available = true;
        is_pulse = false;
        
        if (t >= GPS_OUTAGE_START) && (t <= GPS_OUTAGE_END)
            gps_available = false;
        elseif (t >= GPS_MULTI_START) && (t <= GPS_MULTI_END)
            noise_scale = 15.0;
        elseif (t >= GPS_MULTI2_START) && (t <= GPS_MULTI2_END)
            noise_scale = 12.0;
        elseif (t >= GPS_DEGRAD_START) && (t <= GPS_DEGRAD_END)
            t_mid = (GPS_DEGRAD_START + GPS_DEGRAD_END) / 2;
            if t <= t_mid
                frac = (t - GPS_DEGRAD_START) / (t_mid - GPS_DEGRAD_START);
            else
                frac = 1 - (t - t_mid) / (GPS_DEGRAD_END - t_mid);
            end
            noise_scale = 1 + 7 * frac;
        elseif (t >= GPS_PULSE_START) && (t <= GPS_PULSE_END)
            % Deterministic pulse outliers: every GPS_PULSE_PERIOD seconds
            t_in = round(t - GPS_PULSE_START);
            if mod(t_in, GPS_PULSE_PERIOD) == 0
                noise_scale = GPS_PULSE_SCALE;
                is_pulse = true;
            end
        end
        
        if gps_available
            posGPS = trj.avp(k1, 7:9)' + noise_scale * dpos_gps .* randn(3,1);
            
            %% EKF
            kf_ekf = kfupdate(kf_ekf, ins_ekf.pos - posGPS, 'M');
            [kf_ekf, ins_ekf] = kffeedback(kf_ekf, ins_ekf, 1, 'avp');
            
            %% UKF
            yk_ukf = ins_ukf.pos - posGPS;
            kf_ukf.xkk_1 = kf_ukf.xk; kf_ukf.Pxkk_1 = kf_ukf.Pxk;
            kf_ukf.ykk_1 = kf_ukf.Hk * kf_ukf.xkk_1;
            kf_ukf.Pxykk_1 = kf_ukf.Pxkk_1 * kf_ukf.Hk';
            kf_ukf.Pykk_1 = kf_ukf.Hk * kf_ukf.Pxykk_1 + kf_ukf.Rk;
            kf_ukf.Kk = kf_ukf.Pxykk_1 / kf_ukf.Pykk_1;
            kf_ukf.xk = kf_ukf.xkk_1 + kf_ukf.Kk * (yk_ukf - kf_ukf.ykk_1);
            kf_ukf.Pxk = kf_ukf.Pxkk_1 - kf_ukf.Kk * kf_ukf.Pykk_1 * kf_ukf.Kk';
            kf_ukf.Pxk = (kf_ukf.Pxk + kf_ukf.Pxk') / 2;
            [kf_ukf, ins_ukf] = kffeedback(kf_ukf, ins_ukf, 1, 'avp');
            
            %% CKF
            yk_ckf = ins_ckf.pos - posGPS;
            kf_ckf.xkk_1 = kf_ckf.xk; kf_ckf.Pxkk_1 = kf_ckf.Pxk;
            kf_ckf.ykk_1 = kf_ckf.Hk * kf_ckf.xkk_1;
            kf_ckf.Pxykk_1 = kf_ckf.Pxkk_1 * kf_ckf.Hk';
            kf_ckf.Pykk_1 = kf_ckf.Hk * kf_ckf.Pxykk_1 + kf_ckf.Rk;
            kf_ckf.Kk = kf_ckf.Pxykk_1 / kf_ckf.Pykk_1;
            kf_ckf.xk = kf_ckf.xkk_1 + kf_ckf.Kk * (yk_ckf - kf_ckf.ykk_1);
            kf_ckf.Pxk = kf_ckf.Pxkk_1 - kf_ckf.Kk * kf_ckf.Pykk_1 * kf_ckf.Kk';
            kf_ckf.Pxk = (kf_ckf.Pxk + kf_ckf.Pxk') / 2;
            [kf_ckf, ins_ckf] = kffeedback(kf_ckf, ins_ckf, 1, 'avp');
            
            %% VBKF-NG
            yk_vb = ins_vb.pos - posGPS;
            kf_vb.xkk_1 = kf_vb.xk; kf_vb.Pxkk_1 = kf_vb.Pxk;
            kf_vb = vbkf_ng_update(kf_vb, yk_vb);
            [kf_vb, ins_vb] = kffeedback(kf_vb, ins_vb, 1, 'avp');
            
            %% VBAKF-NG
            yk_vba = ins_vba.pos - posGPS;
            kf_vba.xkk_1 = kf_vba.xk; kf_vba.Pxkk_1 = kf_vba.Pxk;
            kf_vba = vbakf_ng_update(kf_vba, yk_vba);
            [kf_vba, ins_vba] = kffeedback(kf_vba, ins_vba, 1, 'avp');
            
            %% VBAKF-NG-DCS
            yk_dcs = ins_dcs.pos - posGPS;
            kf_dcs.xkk_1 = kf_dcs.xk; kf_dcs.Pxkk_1 = kf_dcs.Pxk;
            kf_dcs = vbakf_ng_dcs_update(kf_dcs, yk_dcs);
            [kf_dcs, ins_dcs] = kffeedback(kf_dcs, ins_dcs, 1, 'avp');
        else
            % GPS outage: decay Q scale toward nominal (VBAKF-NG and DCS)
            kf_vba.q_scale = (1 - kf_vba.q_alpha_down) * kf_vba.q_scale + kf_vba.q_alpha_down * 1.0;
            kf_vba.q_scale = max(kf_vba.q_scale, 1.0);
            kf_dcs.q_scale = (1 - kf_dcs.q_alpha_down) * kf_dcs.q_scale + kf_dcs.q_alpha_down * 1.0;
            kf_dcs.q_scale = max(kf_dcs.q_scale, 1.0);
        end
        
        %% Store results
        avp_ekf(ki,:) = [ins_ekf.avp', t]; avp_ukf(ki,:) = [ins_ukf.avp', t];
        avp_ckf(ki,:) = [ins_ckf.avp', t]; avp_vb(ki,:)  = [ins_vb.avp', t];
        avp_vba(ki,:) = [ins_vba.avp', t]; avp_dcs(ki,:) = [ins_dcs.avp', t];
        
        xkpk_ekf(ki,:) = [kf_ekf.xk; diag(kf_ekf.Pxk); t]';
        xkpk_ukf(ki,:) = [kf_ukf.xk; diag(kf_ukf.Pxk); t]';
        xkpk_ckf(ki,:) = [kf_ckf.xk; diag(kf_ckf.Pxk); t]';
        xkpk_vb(ki,:)  = [kf_vb.xk; diag(kf_vb.Pxk); t]';
        xkpk_vba(ki,:) = [kf_vba.xk; diag(kf_vba.Pxk); t]';
        xkpk_dcs(ki,:) = [kf_dcs.xk; diag(kf_dcs.Pxk); t]';
        
        R_adapt_vb(ki,:)  = diag(kf_vb.Rk)';
        R_adapt_vba(ki,:) = diag(kf_vba.Rk)';
        R_adapt_dcs(ki,:) = diag(kf_dcs.Rk)';
        Q_scale_vba(ki,:) = kf_vba.q_scale;
        Q_scale_dcs(ki,:) = kf_dcs.q_scale;
        VB_iter_vba(ki,:) = kf_vba.vb_iter;
        VB_iter_dcs(ki,:) = kf_dcs.vb_iter;
        DCS_psi_log(ki,:) = kf_dcs.dcs_weights';
        pulse_flag(ki)    = is_pulse;
        
        ki = ki + 1;
    end
    
    progress_cnt = progress_cnt + 1;
    if mod(progress_cnt, progress_step) == 0
        fprintf('   Progress: %.0f%%\n', progress_cnt/(len/nn)*100);
    end
end

t_elapsed = toc(t_start);
ki = ki - 1;
avp_ekf = avp_ekf(1:ki,:); avp_ukf = avp_ukf(1:ki,:); avp_ckf = avp_ckf(1:ki,:);
avp_vb  = avp_vb(1:ki,:);  avp_vba = avp_vba(1:ki,:); avp_dcs = avp_dcs(1:ki,:);
xkpk_ekf = xkpk_ekf(1:ki,:); xkpk_ukf = xkpk_ukf(1:ki,:); xkpk_ckf = xkpk_ckf(1:ki,:);
xkpk_vb  = xkpk_vb(1:ki,:);  xkpk_vba = xkpk_vba(1:ki,:); xkpk_dcs = xkpk_dcs(1:ki,:);
R_adapt_vb  = R_adapt_vb(1:ki,:);  R_adapt_vba = R_adapt_vba(1:ki,:);
R_adapt_dcs = R_adapt_dcs(1:ki,:);
Q_scale_vba = Q_scale_vba(1:ki,:); Q_scale_dcs = Q_scale_dcs(1:ki,:);
VB_iter_vba = VB_iter_vba(1:ki,:); VB_iter_dcs = VB_iter_dcs(1:ki,:);
DCS_psi_log = DCS_psi_log(1:ki,:); pulse_flag  = pulse_flag(1:ki);

fprintf('   Simulation completed in %.1f seconds\n', t_elapsed);
fprintf('   VBAKF-NG     VB iterations: mean=%.1f\n', mean(VB_iter_vba(VB_iter_vba>0)));
fprintf('   VBAKF-NG-DCS VB iterations: mean=%.1f\n\n', mean(VB_iter_dcs(VB_iter_dcs>0)));

%% ======================== 6. Error Analysis ==========================
fprintf('[6/8] Computing navigation errors...\n');

avperr_ekf = avpcmp(avp_ekf, trj.avp); avperr_ukf = avpcmp(avp_ukf, trj.avp);
avperr_ckf = avpcmp(avp_ckf, trj.avp); avperr_vb  = avpcmp(avp_vb, trj.avp);
avperr_vba = avpcmp(avp_vba, trj.avp); avperr_dcs = avpcmp(avp_dcs, trj.avp);

t_vec = avperr_ekf(:, end);

att_err_ekf = avperr_ekf(:,1:3)*180/pi*60; att_err_ukf = avperr_ukf(:,1:3)*180/pi*60;
att_err_ckf = avperr_ckf(:,1:3)*180/pi*60; att_err_vb  = avperr_vb(:,1:3)*180/pi*60;
att_err_vba = avperr_vba(:,1:3)*180/pi*60; att_err_dcs = avperr_dcs(:,1:3)*180/pi*60;

vel_err_ekf = avperr_ekf(:,4:6); vel_err_ukf = avperr_ukf(:,4:6);
vel_err_ckf = avperr_ckf(:,4:6); vel_err_vb  = avperr_vb(:,4:6);
vel_err_vba = avperr_vba(:,4:6); vel_err_dcs = avperr_dcs(:,4:6);

Re = 6378137; clat = cos(trj.avp0(7));
pos_err_ekf = avperr_ekf(:,7:9); pos_err_ukf = avperr_ukf(:,7:9);
pos_err_ckf = avperr_ckf(:,7:9); pos_err_vb  = avperr_vb(:,7:9);
pos_err_vba = avperr_vba(:,7:9); pos_err_dcs = avperr_dcs(:,7:9);

pos_err_ekf(:,1) = pos_err_ekf(:,1)*Re;  pos_err_ekf(:,2) = pos_err_ekf(:,2)*Re*clat;
pos_err_ukf(:,1) = pos_err_ukf(:,1)*Re;  pos_err_ukf(:,2) = pos_err_ukf(:,2)*Re*clat;
pos_err_ckf(:,1) = pos_err_ckf(:,1)*Re;  pos_err_ckf(:,2) = pos_err_ckf(:,2)*Re*clat;
pos_err_vb(:,1)  = pos_err_vb(:,1)*Re;   pos_err_vb(:,2)  = pos_err_vb(:,2)*Re*clat;
pos_err_vba(:,1) = pos_err_vba(:,1)*Re;  pos_err_vba(:,2) = pos_err_vba(:,2)*Re*clat;
pos_err_dcs(:,1) = pos_err_dcs(:,1)*Re;  pos_err_dcs(:,2) = pos_err_dcs(:,2)*Re*clat;

%% ======================== 7. Statistics ==============================
fprintf('[7/8] Computing RMS statistics...\n');

idx_stable = t_vec > 60;
rms_att_ekf = rms(att_err_ekf(idx_stable,:)); rms_vel_ekf = rms(vel_err_ekf(idx_stable,:)); rms_pos_ekf = rms(pos_err_ekf(idx_stable,:));
rms_att_ukf = rms(att_err_ukf(idx_stable,:)); rms_vel_ukf = rms(vel_err_ukf(idx_stable,:)); rms_pos_ukf = rms(pos_err_ukf(idx_stable,:));
rms_att_ckf = rms(att_err_ckf(idx_stable,:)); rms_vel_ckf = rms(vel_err_ckf(idx_stable,:)); rms_pos_ckf = rms(pos_err_ckf(idx_stable,:));
rms_att_vb  = rms(att_err_vb(idx_stable,:));  rms_vel_vb  = rms(vel_err_vb(idx_stable,:));  rms_pos_vb  = rms(pos_err_vb(idx_stable,:));
rms_att_vba = rms(att_err_vba(idx_stable,:)); rms_vel_vba = rms(vel_err_vba(idx_stable,:)); rms_pos_vba = rms(pos_err_vba(idx_stable,:));
rms_att_dcs = rms(att_err_dcs(idx_stable,:)); rms_vel_dcs = rms(vel_err_dcs(idx_stable,:)); rms_pos_dcs = rms(pos_err_dcs(idx_stable,:));

% Anomaly period RMS
idx_out = (t_vec >= GPS_OUTAGE_START) & (t_vec <= GPS_OUTAGE_END);
idx_m1  = (t_vec >= GPS_MULTI_START) & (t_vec <= GPS_MULTI_END);
idx_m2  = (t_vec >= GPS_MULTI2_START) & (t_vec <= GPS_MULTI2_END);
idx_deg = (t_vec >= GPS_DEGRAD_START) & (t_vec <= GPS_DEGRAD_END);
idx_pls = (t_vec >= GPS_PULSE_START) & (t_vec <= GPS_PULSE_END);

fprintf('\n======================== Navigation Accuracy Comparison ========================\n');
fprintf('  6-Filter: EKF | UKF | CKF | VBKF-NG | VBAKF-NG | VBAKF-NG-DCS\n');
fprintf('================================================================================\n');
fprintf('  Overall (>60s):    EKF       UKF       CKF     VBKF-NG  VBAKF-NG  DCS      Unit\n');
fprintf('--------------------------------------------------------------------------------\n');
fprintf('  Pitch error:  %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  arcmin\n', rms_att_ekf(1), rms_att_ukf(1), rms_att_ckf(1), rms_att_vb(1), rms_att_vba(1), rms_att_dcs(1));
fprintf('  Roll error:   %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  arcmin\n', rms_att_ekf(2), rms_att_ukf(2), rms_att_ckf(2), rms_att_vb(2), rms_att_vba(2), rms_att_dcs(2));
fprintf('  Yaw error:    %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  arcmin\n', rms_att_ekf(3), rms_att_ukf(3), rms_att_ckf(3), rms_att_vb(3), rms_att_vba(3), rms_att_dcs(3));
fprintf('  VE error:     %8.4f %8.4f %8.4f %8.4f %8.4f %8.4f  m/s\n',    rms_vel_ekf(1), rms_vel_ukf(1), rms_vel_ckf(1), rms_vel_vb(1), rms_vel_vba(1), rms_vel_dcs(1));
fprintf('  VN error:     %8.4f %8.4f %8.4f %8.4f %8.4f %8.4f  m/s\n',    rms_vel_ekf(2), rms_vel_ukf(2), rms_vel_ckf(2), rms_vel_vb(2), rms_vel_vba(2), rms_vel_dcs(2));
fprintf('  VU error:     %8.4f %8.4f %8.4f %8.4f %8.4f %8.4f  m/s\n',    rms_vel_ekf(3), rms_vel_ukf(3), rms_vel_ckf(3), rms_vel_vb(3), rms_vel_vba(3), rms_vel_dcs(3));
fprintf('  Lat error:    %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf(1), rms_pos_ukf(1), rms_pos_ckf(1), rms_pos_vb(1), rms_pos_vba(1), rms_pos_dcs(1));
fprintf('  Lon error:    %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf(2), rms_pos_ukf(2), rms_pos_ckf(2), rms_pos_vb(2), rms_pos_vba(2), rms_pos_dcs(2));
fprintf('  Alt error:    %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf(3), rms_pos_ukf(3), rms_pos_ckf(3), rms_pos_vb(3), rms_pos_vba(3), rms_pos_dcs(3));
fprintf('--------------------------------------------------------------------------------\n');

% Pulse outlier period
fprintf('  Pulse Outlier (%d~%ds): 3D pos error\n', GPS_PULSE_START, GPS_PULSE_END);
fprintf('  3D pos:       %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  m\n', ...
    rms(sqrt(sum(pos_err_ekf(idx_pls,:).^2,2))), rms(sqrt(sum(pos_err_ukf(idx_pls,:).^2,2))), ...
    rms(sqrt(sum(pos_err_ckf(idx_pls,:).^2,2))), rms(sqrt(sum(pos_err_vb(idx_pls,:).^2,2))), ...
    rms(sqrt(sum(pos_err_vba(idx_pls,:).^2,2))), rms(sqrt(sum(pos_err_dcs(idx_pls,:).^2,2))));
fprintf('  Multipath-1 (%d~%ds): 3D pos error\n', GPS_MULTI_START, GPS_MULTI_END);
fprintf('  3D pos:       %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  m\n', ...
    rms(sqrt(sum(pos_err_ekf(idx_m1,:).^2,2))), rms(sqrt(sum(pos_err_ukf(idx_m1,:).^2,2))), ...
    rms(sqrt(sum(pos_err_ckf(idx_m1,:).^2,2))), rms(sqrt(sum(pos_err_vb(idx_m1,:).^2,2))), ...
    rms(sqrt(sum(pos_err_vba(idx_m1,:).^2,2))), rms(sqrt(sum(pos_err_dcs(idx_m1,:).^2,2))));
fprintf('  GPS Outage (%d~%ds): 3D pos error\n', GPS_OUTAGE_START, GPS_OUTAGE_END);
fprintf('  3D pos:       %8.3f %8.3f %8.3f %8.3f %8.3f %8.3f  m\n', ...
    rms(sqrt(sum(pos_err_ekf(idx_out,:).^2,2))), rms(sqrt(sum(pos_err_ukf(idx_out,:).^2,2))), ...
    rms(sqrt(sum(pos_err_ckf(idx_out,:).^2,2))), rms(sqrt(sum(pos_err_vb(idx_out,:).^2,2))), ...
    rms(sqrt(sum(pos_err_vba(idx_out,:).^2,2))), rms(sqrt(sum(pos_err_dcs(idx_out,:).^2,2))));
fprintf('================================================================================\n\n');

%% ======================== 8. Plot Results ============================
fprintf('[8/8] Generating comparison plots...\n');

set(0, 'DefaultAxesFontName', 'Times New Roman');
set(0, 'DefaultAxesFontSize', 11);
set(0, 'DefaultTextFontName', 'Times New Roman');
set(0, 'DefaultTextFontSize', 11);

c_ekf = [0.000, 0.447, 0.741];
c_ukf = [0.850, 0.325, 0.098];
c_ckf = [0.466, 0.674, 0.188];
c_vb  = [0.494, 0.184, 0.556];
c_vba = [0.929, 0.694, 0.125];
c_dcs = [0.800, 0.100, 0.200];   % crimson for DCS

leg6 = {'EKF','UKF','CKF','VBKF-NG','VBAKF-NG','VBAKF-NG-DCS'};
leg_anomaly = {'Outage','Multi-1','Degrad','Multi-2','Pulse'};
fmt_ax = @() set(gca, 'FontName', 'Times New Roman', 'FontSize', 11, 'LineWidth', 0.6, 'Box', 'on');

% Helper: draw all 5 anomaly patches
draw_patches = @(yl) deal( ...
    patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.60 0.60],'EdgeColor','none','FaceAlpha',0.55), ...
    patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl(1),yl(1),yl(2),yl(2)],[0.60 0.60 1],'EdgeColor','none','FaceAlpha',0.50), ...
    patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl(1),yl(1),yl(2),yl(2)],[0.65 1 0.65],'EdgeColor','none','FaceAlpha',0.50), ...
    patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl(1),yl(1),yl(2),yl(2)],[1 1 0.50],'EdgeColor','none','FaceAlpha',0.50), ...
    patch([GPS_PULSE_START,GPS_PULSE_END,GPS_PULSE_END,GPS_PULSE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.55 0.80],'EdgeColor','none','FaceAlpha',0.50));

% ---- Figure 1: Position Errors ----
figure('Name', 'Position Errors - 6Filter', 'Position', [50,400,1200,700]);
poslabel = {'Lat error (m)', 'Lon error (m)', 'Alt error (m)'};
for i = 1:3
    subplot(3,1,i); hold on;
    yl = [min([pos_err_ekf(:,i); pos_err_dcs(:,i)]), max([pos_err_ekf(:,i); pos_err_dcs(:,i)])];
    yl = yl * 1.15;
    patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.60 0.60],'EdgeColor','none','FaceAlpha',0.55);
    patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl(1),yl(1),yl(2),yl(2)],[0.60 0.60 1],'EdgeColor','none','FaceAlpha',0.50);
    patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl(1),yl(1),yl(2),yl(2)],[0.65 1 0.65],'EdgeColor','none','FaceAlpha',0.50);
    patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl(1),yl(1),yl(2),yl(2)],[1 1 0.50],'EdgeColor','none','FaceAlpha',0.50);
    patch([GPS_PULSE_START,GPS_PULSE_END,GPS_PULSE_END,GPS_PULSE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.55 0.80],'EdgeColor','none','FaceAlpha',0.50);
    plot(t_vec, pos_err_ekf(:,i), '-',  'Color', c_ekf, 'LineWidth', 0.8);
    plot(t_vec, pos_err_ukf(:,i), '--', 'Color', c_ukf, 'LineWidth', 0.8);
    plot(t_vec, pos_err_ckf(:,i), '-.', 'Color', c_ckf, 'LineWidth', 0.8);
    plot(t_vec, pos_err_vb(:,i),  ':',  'Color', c_vb,  'LineWidth', 1.0);
    plot(t_vec, pos_err_vba(:,i), '-',  'Color', c_vba, 'LineWidth', 1.2);
    plot(t_vec, pos_err_dcs(:,i), '-',  'Color', c_dcs, 'LineWidth', 1.4);
    ylabel(poslabel{i}, 'FontName', 'Times New Roman', 'FontSize', 12); grid on;
    if i == 3
        legend([leg_anomaly, leg6], 'Location', 'southoutside', 'Orientation', 'horizontal', 'FontName', 'Times New Roman', 'FontSize', 8);
    end
    if i == 1, title('Position Estimation Errors (6-Filter Comparison)', ...
        'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold'); end
    if i == 3, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12); end
    fmt_ax();
end

% ---- Figure 2: Velocity Errors ----
figure('Name', 'Velocity Errors - 6Filter', 'Position', [80,370,1200,700]);
vellabel_tex = {'$v_E$ error (m/s)', '$v_N$ error (m/s)', '$v_U$ error (m/s)'};
for i = 1:3
    subplot(3,1,i); hold on;
    yl = [min([vel_err_ekf(:,i); vel_err_dcs(:,i)]), max([vel_err_ekf(:,i); vel_err_dcs(:,i)])];
    yl = yl * 1.15;
    patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.60 0.60],'EdgeColor','none','FaceAlpha',0.55);
    patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl(1),yl(1),yl(2),yl(2)],[0.60 0.60 1],'EdgeColor','none','FaceAlpha',0.50);
    patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl(1),yl(1),yl(2),yl(2)],[0.65 1 0.65],'EdgeColor','none','FaceAlpha',0.50);
    patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl(1),yl(1),yl(2),yl(2)],[1 1 0.50],'EdgeColor','none','FaceAlpha',0.50);
    patch([GPS_PULSE_START,GPS_PULSE_END,GPS_PULSE_END,GPS_PULSE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.55 0.80],'EdgeColor','none','FaceAlpha',0.50);
    plot(t_vec, vel_err_ekf(:,i), '-',  'Color', c_ekf, 'LineWidth', 0.8);
    plot(t_vec, vel_err_ukf(:,i), '--', 'Color', c_ukf, 'LineWidth', 0.8);
    plot(t_vec, vel_err_ckf(:,i), '-.', 'Color', c_ckf, 'LineWidth', 0.8);
    plot(t_vec, vel_err_vb(:,i),  ':',  'Color', c_vb,  'LineWidth', 1.0);
    plot(t_vec, vel_err_vba(:,i), '-',  'Color', c_vba, 'LineWidth', 1.2);
    plot(t_vec, vel_err_dcs(:,i), '-',  'Color', c_dcs, 'LineWidth', 1.4);
    ylabel(vellabel_tex{i}, 'Interpreter', 'latex', 'FontSize', 12); grid on;
    legend([leg_anomaly, leg6], 'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 8);
    if i == 1, title('Velocity Estimation Errors (6-Filter Comparison)', ...
        'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold'); end
    if i == 3, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12); end
    fmt_ax();
end

% ---- Figure 3: 3D Position Error ----
figure('Name', '3D Position Error - 6Filter', 'Position', [110,340,1200,500]);
subplot(1,2,1);
lat0 = trj.avp0(7); lon0 = trj.avp0(8);
traj_E = (trj.avp(:,8) - lon0) * Re * cos(lat0);
traj_N = (trj.avp(:,7) - lat0) * Re;
plot(traj_E, traj_N, 'k-', 'LineWidth', 1.5); hold on;
plot(traj_E(1), traj_N(1), 'gs', 'MarkerSize', 10, 'MarkerFaceColor', 'g');
plot(traj_E(end), traj_N(end), 'rs', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
xlabel('East (m)', 'FontName', 'Times New Roman', 'FontSize', 12);
ylabel('North (m)', 'FontName', 'Times New Roman', 'FontSize', 12);
title('UAV Ground Track', 'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold');
legend('Trajectory','Start','End', 'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 10);
grid on; axis equal; fmt_ax();

subplot(1,2,2); hold on;
pos3d_ekf = sqrt(sum(pos_err_ekf.^2, 2)); pos3d_ukf = sqrt(sum(pos_err_ukf.^2, 2));
pos3d_ckf = sqrt(sum(pos_err_ckf.^2, 2)); pos3d_vb  = sqrt(sum(pos_err_vb.^2, 2));
pos3d_vba = sqrt(sum(pos_err_vba.^2, 2)); pos3d_dcs = sqrt(sum(pos_err_dcs.^2, 2));
yl = [0, max([pos3d_ekf; pos3d_ukf; pos3d_ckf; pos3d_vb; pos3d_vba; pos3d_dcs]) * 1.1];
patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.60 0.60],'EdgeColor','none','FaceAlpha',0.55);
patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl(1),yl(1),yl(2),yl(2)],[0.60 0.60 1],'EdgeColor','none','FaceAlpha',0.50);
patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl(1),yl(1),yl(2),yl(2)],[0.65 1 0.65],'EdgeColor','none','FaceAlpha',0.50);
patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl(1),yl(1),yl(2),yl(2)],[1 1 0.50],'EdgeColor','none','FaceAlpha',0.50);
patch([GPS_PULSE_START,GPS_PULSE_END,GPS_PULSE_END,GPS_PULSE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.55 0.80],'EdgeColor','none','FaceAlpha',0.50);
plot(t_vec, pos3d_ekf, '-',  'Color', c_ekf, 'LineWidth', 0.8);
plot(t_vec, pos3d_ukf, '--', 'Color', c_ukf, 'LineWidth', 0.8);
plot(t_vec, pos3d_ckf, '-.', 'Color', c_ckf, 'LineWidth', 0.8);
plot(t_vec, pos3d_vb,  ':',  'Color', c_vb,  'LineWidth', 1.0);
plot(t_vec, pos3d_vba, '-',  'Color', c_vba, 'LineWidth', 1.2);
plot(t_vec, pos3d_dcs, '-',  'Color', c_dcs, 'LineWidth', 1.4);
xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12);
ylabel('3D Position Error (m)', 'FontName', 'Times New Roman', 'FontSize', 12);
title('3D Position Error', 'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold');
legend([leg_anomaly, leg6], 'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 8);
grid on; fmt_ax();

% ---- Figure 4: Adaptive R Estimation (VBKF-NG vs VBAKF-NG vs DCS) ----
figure('Name', 'Adaptive R Estimation', 'Position', [140,310,1200,550]);
R0 = diag(kf_ekf.Rk);
Rlabel_tex = {'$R_{\mathrm{Lat}}$ (rad$^2$)', '$R_{\mathrm{Lon}}$ (rad$^2$)', '$R_{\mathrm{Alt}}$ (m$^2$)'};
for i = 1:3
    subplot(3,1,i); hold on;
    yl_r = [0, max([R_adapt_vb(:,i); R_adapt_vba(:,i); R_adapt_dcs(:,i)]) * 1.1];
    if yl_r(2) == 0, yl_r(2) = R0(i)*2; end
    patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl_r(1),yl_r(1),yl_r(2),yl_r(2)],[0.60 0.60 1],'EdgeColor','none','FaceAlpha',0.45);
    patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl_r(1),yl_r(1),yl_r(2),yl_r(2)],[0.65 1 0.65],'EdgeColor','none','FaceAlpha',0.45);
    patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl_r(1),yl_r(1),yl_r(2),yl_r(2)],[1 1 0.50],'EdgeColor','none','FaceAlpha',0.45);
    patch([GPS_PULSE_START,GPS_PULSE_END,GPS_PULSE_END,GPS_PULSE_START],[yl_r(1),yl_r(1),yl_r(2),yl_r(2)],[1 0.55 0.80],'EdgeColor','none','FaceAlpha',0.45);
    plot(t_vec, R_adapt_vb(:,i),  '-',  'Color', c_vb,  'LineWidth', 1.0);
    plot(t_vec, R_adapt_vba(:,i), '-',  'Color', c_vba, 'LineWidth', 1.1);
    plot(t_vec, R_adapt_dcs(:,i), '-',  'Color', c_dcs, 'LineWidth', 1.3);
    yline(R0(i), 'k--', 'LineWidth', 0.6);
    ylabel(Rlabel_tex{i}, 'Interpreter', 'latex', 'FontSize', 12); grid on;
    legend('Multi-1','Degrad','Multi-2','Pulse','VBKF-NG','VBAKF-NG','VBAKF-NG-DCS','Nominal $R$', ...
        'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 8, 'Interpreter', 'latex');
    if i == 1, title('Online $R$ Estimation (VB Normal-Gamma)', 'Interpreter', 'latex', 'FontSize', 14); end
    if i == 3, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12); end
    fmt_ax();
end

% ---- Figure 5: VBAKF-NG vs DCS Q Scale Factor ----
figure('Name', 'Q Scale Comparison', 'Position', [170,280,1200,380]);
hold on;
yl_q = [0, max([Q_scale_vba; Q_scale_dcs]) * 1.2]; if yl_q(2) <= 1, yl_q(2) = 5; end
patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[1 0.60 0.60],'EdgeColor','none','FaceAlpha',0.55);
patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[0.60 0.60 1],'EdgeColor','none','FaceAlpha',0.50);
patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[0.65 1 0.65],'EdgeColor','none','FaceAlpha',0.50);
patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[1 1 0.50],'EdgeColor','none','FaceAlpha',0.50);
patch([GPS_PULSE_START,GPS_PULSE_END,GPS_PULSE_END,GPS_PULSE_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[1 0.55 0.80],'EdgeColor','none','FaceAlpha',0.50);
plot(t_vec, Q_scale_vba, '-', 'Color', c_vba, 'LineWidth', 1.2);
plot(t_vec, Q_scale_dcs, '-', 'Color', c_dcs, 'LineWidth', 1.4);
yline(1.0, 'k--', 'LineWidth', 0.6);
xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12);
ylabel('$Q$ Scale Factor', 'Interpreter', 'latex', 'FontSize', 12);
title('Adaptive $Q$ Scale: VBAKF-NG vs VBAKF-NG-DCS', 'Interpreter', 'latex', 'FontSize', 14);
legend([leg_anomaly, {'VBAKF-NG','VBAKF-NG-DCS','Nominal'}], 'Location', 'best', ...
    'FontName', 'Times New Roman', 'FontSize', 9, 'Interpreter', 'latex');
grid on; fmt_ax();

% ---- Figure 6: DCS Weight Diagnostic ----
figure('Name', 'DCS Weights', 'Position', [200,250,1200,420]);
dcs_ch_labels = {'$\psi_{\mathrm{Lat}}$', '$\psi_{\mathrm{Lon}}$', '$\psi_{\mathrm{Alt}}$'};
for i = 1:3
    subplot(3,1,i); hold on;
    stem(t_vec, DCS_psi_log(:,i), 'Marker', 'none', 'Color', c_dcs, 'LineWidth', 0.8);
    yline(1.0, 'k--', 'LineWidth', 0.5);
    % Mark pulse outlier epochs
    pulse_idx = find(pulse_flag > 0);
    if ~isempty(pulse_idx)
        plot(t_vec(pulse_idx), DCS_psi_log(pulse_idx, i), 'rv', 'MarkerSize', 6, 'MarkerFaceColor', 'r');
    end
    ylabel(dcs_ch_labels{i}, 'Interpreter', 'latex', 'FontSize', 12);
    ylim([-0.05, 1.15]); grid on;
    if i == 1, title('DCS Kernel Weights per Channel ($\psi = 1$: normal, $\psi \to 0$: outlier rejected)', ...
        'Interpreter', 'latex', 'FontSize', 13); end
    if i == 3
        xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12);
        if ~isempty(pulse_idx)
            legend({'$\psi$','Nominal','Pulse outlier'}, 'Interpreter', 'latex', ...
                'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 10);
        else
            legend({'$\psi$','Nominal'}, 'Interpreter', 'latex', ...
                'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 10);
        end
    end
    fmt_ax();
end

% ---- Figure 7: Pulse Outlier Zoom (Position Error) ----
figure('Name', 'Pulse Outlier Zoom', 'Position', [230,220,1100,500]);
zoom_range = (t_vec >= GPS_PULSE_START - 10) & (t_vec <= GPS_PULSE_END + 10);
t_zoom = t_vec(zoom_range);
for i = 1:3
    subplot(3,1,i); hold on;
    % Plot data lines first, then overlay patch using auto ylim
    h_ekf = plot(t_zoom, pos_err_ekf(zoom_range,i), '-',  'Color', c_ekf, 'LineWidth', 0.9);
    h_vba = plot(t_zoom, pos_err_vba(zoom_range,i), '-',  'Color', c_vba, 'LineWidth', 1.2);
    h_dcs = plot(t_zoom, pos_err_dcs(zoom_range,i), '-',  'Color', c_dcs, 'LineWidth', 1.5);
    yl_zoom = ylim;
    patch([GPS_PULSE_START,GPS_PULSE_END,GPS_PULSE_END,GPS_PULSE_START], ...
        [yl_zoom(1),yl_zoom(1),yl_zoom(2),yl_zoom(2)], ...
        [1 0.55 0.80], 'EdgeColor', 'none', 'FaceAlpha', 0.45);
    uistack(h_ekf, 'top'); uistack(h_vba, 'top'); uistack(h_dcs, 'top');
    ylabel(poslabel{i}, 'FontName', 'Times New Roman', 'FontSize', 12); grid on;
    legend([h_ekf, h_vba, h_dcs], {'EKF', 'VBAKF-NG', 'VBAKF-NG-DCS'}, ...
        'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 10);
    if i == 1, title('Pulse Outlier Period: Position Error Zoom', ...
        'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold'); end
    if i == 3, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12); end
    fmt_ax();
end

fprintf('\nAll plots generated. Simulation complete!\n');
fprintf('============================================================\n');
fprintf('  VBAKF-NG-DCS advantages over VBAKF-NG:\n');
fprintf('    - DCS kernel rejects individual outlier measurements\n');
fprintf('    - Weight=1 in Gaussian env (preserves L2 optimality)\n');
fprintf('    - Weight->0 for large deviations (removes outlier effect)\n');
fprintf('    - Only 1 tuning parameter: theta=%.2f\n', kf_dcs.dcs_theta);
fprintf('============================================================\n');

%% ======================== 9. Auto-export Figures =====================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
fig_dir = fullfile(script_dir, 'paper_figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

fig_names = {'fig1_position_errors', 'fig2_velocity_errors', ...
             'fig3_attitude_errors', 'fig4_3d_position', ...
             'fig5_R_Q_adaptation', 'fig6_dcs_weights', ...
             'fig7_pulse_zoom'};
all_figs = findobj('Type', 'figure');
all_figs = sort(all_figs);  % sort by figure number
for fi = 1:min(length(all_figs), length(fig_names))
    fig_path = fullfile(fig_dir, [fig_names{fi}, '.png']);
    exportgraphics(all_figs(fi), fig_path, 'Resolution', 300);
    fprintf('   Saved: %s\n', fig_path);
end
fprintf('   All figures exported to: %s\n\n', fig_dir);

%% ======================== 10. Auto-export Results ====================
save_path = fullfile(script_dir, 'results_6filter.mat');
save(save_path, ...
    't_vec', ...
    'att_err_ekf', 'att_err_ukf', 'att_err_ckf', 'att_err_vb', 'att_err_vba', 'att_err_dcs', ...
    'vel_err_ekf', 'vel_err_ukf', 'vel_err_ckf', 'vel_err_vb', 'vel_err_vba', 'vel_err_dcs', ...
    'pos_err_ekf', 'pos_err_ukf', 'pos_err_ckf', 'pos_err_vb', 'pos_err_vba', 'pos_err_dcs', ...
    'rms_att_ekf', 'rms_att_ukf', 'rms_att_ckf', 'rms_att_vb', 'rms_att_vba', 'rms_att_dcs', ...
    'rms_vel_ekf', 'rms_vel_ukf', 'rms_vel_ckf', 'rms_vel_vb', 'rms_vel_vba', 'rms_vel_dcs', ...
    'rms_pos_ekf', 'rms_pos_ukf', 'rms_pos_ckf', 'rms_pos_vb', 'rms_pos_vba', 'rms_pos_dcs', ...
    'R_adapt_vb', 'R_adapt_vba', 'R_adapt_dcs', ...
    'Q_scale_vba', 'Q_scale_dcs', 'VB_iter_vba', 'VB_iter_dcs', ...
    'DCS_psi_log', 'pulse_flag', ...
    'GPS_OUTAGE_START', 'GPS_OUTAGE_END', 'GPS_MULTI_START', 'GPS_MULTI_END', ...
    'GPS_DEGRAD_START', 'GPS_DEGRAD_END', 'GPS_MULTI2_START', 'GPS_MULTI2_END', ...
    'GPS_PULSE_START', 'GPS_PULSE_END');
fprintf('\nResults saved to: %s\n', save_path);

%% ======================== Helper: RMS function =======================
function r = rms(x)
    r = sqrt(mean(x.^2, 1));
end
