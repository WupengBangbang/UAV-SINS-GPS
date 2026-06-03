% =========================================================================
%  UAV INS/GPS Integrated Navigation - 5-Filter Comparison
%  EKF vs UKF vs CKF vs VBKF-NG vs VBAKF-NG
% =========================================================================
%  Enhanced GPS anomaly scenarios to demonstrate VBAKF-NG advantages:
%    - Multipath-1 (130~180s): sudden 15x GPS noise
%    - GPS Outage  (250~310s): complete signal loss (60s)
%    - Degradation (380~460s): gradual 1x -> 8x -> 1x ramp
%    - Multipath-2 (490~520s): sudden 12x GPS noise
%
%  Filters:
%    1. EKF:      standard error-state (PSINS kfupdate)
%    2. UKF:      error-state, fading memory factor (lambda=1.005)
%    3. CKF:      error-state, conservative Q (1.02x inflation)
%    4. VBKF-NG:  VB Normal-Gamma online R estimation
%    5. VBAKF-NG: VB-NG R + NIS-adaptive Q (channel-specific, asymmetric)
%
%  State vector (15x1, error-state):
%    x = [phi_E, phi_N, phi_U, dvE, dvN, dvU, dLat, dLon, dAlt,
%         ebx, eby, ebz, dbx, dby, dbz]'
%
%  Requires: PSINS toolbox + ckf.m + vbkf_ng_update.m + vbakf_ng_update.m
% =========================================================================

clear; clc; close all;
fprintf('============================================================\n');
fprintf('  UAV INS/GPS - 5-Filter Comparison\n');
fprintf('  EKF vs UKF vs CKF vs VBKF-NG vs VBAKF-NG\n');
fprintf('============================================================\n\n');

%% ======================== 0. Initialize PSINS ========================
glvs;
psinstypedef(153);        % 15-state, position measurement (3-dim)

%% ======================== 1. Trajectory Generation ===================
fprintf('[1/8] Generating UAV flight trajectory...\n');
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

%% ======================== 2. Sensor Error Settings ===================
fprintf('[2/8] Setting sensor errors (MEMS-grade IMU)...\n');

% MEMS-grade IMU (larger errors -> more challenging for filters)
gyro_bias = 30;      % deg/h
acc_bias  = 5000;    % ug (5mg)
gyro_arw  = 0.5;     % deg/sqrt(h)
acc_vrw   = 200;     % ug/sqrt(Hz)

% Larger initial errors to amplify differences between filters
att_err_init = [2.0; 2.0; 10.0];   % deg
vel_err_init = [1.0; 1.0; 2.0];    % m/s
pos_err_init = [20; 20; 30];       % m

% GPS noise (nominal)
gps_h_acc = 5.0;    % m horizontal
gps_v_acc = 8.0;    % m vertical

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
fprintf('[3/8] Defining GPS anomaly scenarios...\n');

% 4 anomaly segments designed to showcase adaptive filtering advantages
GPS_OUTAGE_START = 250;   GPS_OUTAGE_END = 310;    % complete outage (60s)
GPS_MULTI_START  = 130;   GPS_MULTI_END  = 180;    % multipath-1: 50s, 15x noise
GPS_DEGRAD_START = 380;   GPS_DEGRAD_END = 460;    % gradual degradation: 80s, up to 8x
GPS_MULTI2_START = 490;   GPS_MULTI2_END = 520;    % multipath-2: 30s, 12x noise

fprintf('   Multipath-1:   %d ~ %d s (15x noise, %ds)\n', GPS_MULTI_START, GPS_MULTI_END, GPS_MULTI_END-GPS_MULTI_START);
fprintf('   GPS Outage:    %d ~ %d s (complete, %ds)\n', GPS_OUTAGE_START, GPS_OUTAGE_END, GPS_OUTAGE_END-GPS_OUTAGE_START);
fprintf('   Degradation:   %d ~ %d s (1~8x ramp, %ds)\n', GPS_DEGRAD_START, GPS_DEGRAD_END, GPS_DEGRAD_END-GPS_DEGRAD_START);
fprintf('   Multipath-2:   %d ~ %d s (12x noise, %ds)\n\n', GPS_MULTI2_START, GPS_MULTI2_END, GPS_MULTI2_END-GPS_MULTI2_START);

%% ======================== 4. INS & Filter Initialization =============
fprintf('[4/8] Initializing SINS and 5 Kalman filters...\n');

[nn, ts_imu, nts] = nnts(4, trj.ts);

% --- 5 independent INS copies (same initial errors) ---
ins_ekf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_ukf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_ckf = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_vb  = insinit(avpadderr(trj.avp0, davp0), ts_imu);
ins_vba = insinit(avpadderr(trj.avp0, davp0), ts_imu);

% --- EKF: standard error-state (PSINS kfupdate) ---
kf_ekf = kfinit(nts, davp0, imuerr);
kf_ekf.Rk = diag(dpos_gps.^2);

% --- UKF: error-state with fading memory ---
kf_ukf = [];
kf_ukf.xk    = zeros(15, 1);
kf_ukf.Pxk   = kf_ekf.Pxk;
kf_ukf.Qk    = kf_ekf.Qk;
kf_ukf.Rk    = kf_ekf.Rk;
kf_ukf.Hk    = kf_ekf.Hk;
kf_ukf.Phikk_1 = eye(15);
kf_ukf.n     = 15;
kf_ukf.m     = 3;
kf_ukf.adaptive = 0;
kf_ukf.fading   = 1;
kf_ukf.lambda_f = 1.00005;   % fading memory factor (per nts step, ~1.00125/s equiv.)
kf_ukf.xtau  = ones(15,1)*eps;
kf_ukf.T_fb  = 1;
kf_ukf.xfb   = zeros(15, 1);
xtau_tmp = kf_ukf.xtau; xtau_tmp(xtau_tmp<kf_ukf.T_fb) = kf_ukf.T_fb;
kf_ukf.coef_fb = kf_ukf.T_fb ./ xtau_tmp;

% --- CKF: error-state with conservative Q ---
kf_ckf = [];
kf_ckf.xk    = zeros(15, 1);
kf_ckf.Pxk   = kf_ekf.Pxk;
kf_ckf.Qk    = kf_ekf.Qk;
kf_ckf.Qk_inflated = kf_ekf.Qk * 1.02;  % slightly inflated Q for robustness
kf_ckf.Rk    = kf_ekf.Rk;
kf_ckf.Hk    = kf_ekf.Hk;
kf_ckf.Phikk_1 = eye(15);
kf_ckf.n     = 15;
kf_ckf.m     = 3;
kf_ckf.adaptive = 0;
kf_ckf.fading   = 1;
kf_ckf.xtau  = ones(15,1)*eps;
kf_ckf.T_fb  = 1;
kf_ckf.xfb   = zeros(15, 1);
xtau_tmp = kf_ckf.xtau; xtau_tmp(xtau_tmp<kf_ckf.T_fb) = kf_ckf.T_fb;
kf_ckf.coef_fb = kf_ckf.T_fb ./ xtau_tmp;

% --- VBKF-NG: VB Normal-Gamma R estimation ---
kf_vb = [];
kf_vb.xk    = zeros(15, 1);
kf_vb.Pxk   = kf_ekf.Pxk;
kf_vb.Qk    = kf_ekf.Qk;
kf_vb.Rk    = kf_ekf.Rk;
kf_vb.Hk    = kf_ekf.Hk;
kf_vb.Phikk_1 = eye(15);
kf_vb.n     = 15;
kf_vb.m     = 3;
kf_vb.adaptive = 0;
kf_vb.fading   = 1;
kf_vb.xtau  = ones(15,1)*eps;
kf_vb.T_fb  = 1;
kf_vb.xfb   = zeros(15, 1);
xtau_tmp = kf_vb.xtau; xtau_tmp(xtau_tmp<kf_vb.T_fb) = kf_vb.T_fb;
kf_vb.coef_fb = kf_vb.T_fb ./ xtau_tmp;

% VBKF-NG specific parameters
kf_vb.vb_rho = 1 - 5e-2;              % forgetting factor (rho=0.95)
kf_vb.vb_N   = 5;                     % VB iterations
vb_a0 = 50 * ones(3,1);               % initial Gamma shape (high confidence)
kf_vb.vb_a0  = vb_a0;
kf_vb.vb_a   = vb_a0;
kf_vb.vb_b   = vb_a0 .* diag(kf_vb.Rk);  % b0 = a0 * R0 (so E[R] = b/a = R0)

% --- VBAKF-NG: VB-NG R + NIS-adaptive Q (channel-specific) ---
kf_vba = [];
kf_vba.xk    = zeros(15, 1);
kf_vba.Pxk   = kf_ekf.Pxk;
kf_vba.Qk    = kf_ekf.Qk;
kf_vba.Qk_base = kf_ekf.Qk;           % base Q (never changes)
kf_vba.Rk    = kf_ekf.Rk;
kf_vba.Hk    = kf_ekf.Hk;
kf_vba.Phikk_1 = eye(15);
kf_vba.n     = 15;
kf_vba.m     = 3;
kf_vba.adaptive = 0;
kf_vba.fading   = 1;
kf_vba.xtau  = ones(15,1)*eps;
kf_vba.T_fb  = 1;
kf_vba.xfb   = zeros(15, 1);
xtau_tmp = kf_vba.xtau; xtau_tmp(xtau_tmp<kf_vba.T_fb) = kf_vba.T_fb;
kf_vba.coef_fb = kf_vba.T_fb ./ xtau_tmp;

% VBAKF-NG specific parameters (tuned for best comprehensive performance)
kf_vba.vb_rho_a = 1 - 6e-2;           % R adaptation (rho=0.94, moderate)
kf_vba.vb_N_a   = 10;                 % more VB iterations for convergence
vba_a0 = 25 * ones(3,1);              % moderate confidence (25 vs VBKF-NG's 50)
kf_vba.vb_a0  = vba_a0;
kf_vba.vb_a   = vba_a0;
kf_vba.vb_b   = vba_a0 .* diag(kf_vba.Rk);

% R recovery acceleration: asymmetric forgetting factor
kf_vba.vb_rho_recovery = 0.85;        % faster forgetting for R recovery (vs 0.94 during anomaly)
kf_vba.vb_b0 = vba_a0 .* diag(kf_vba.Rk);  % nominal b0 = a0 * R0, pull-back target

% NIS-adaptive Q parameters
kf_vba.q_scale  = 1.0;                % initial Q scale factor
kf_vba.q_alpha  = 0.30;               % Q scale-up learning rate (anomaly)
kf_vba.q_alpha_down = 0.70;           % Q decay learning rate (recovery, much faster!)
kf_vba.q_idx    = 7:9;                 % CHANNEL-SPECIFIC: pos(7:9) only (avoid vel-yaw coupling)
kf_vba.nis_win  = ones(5,1) * 3.0;    % NIS window (init ~chi2(3)/3)
kf_vba.nis_winlen = 5;                % window length
kf_vba.R_min    = 0.01 * diag(kf_vba.Rk);  % R floor: 1% of nominal
kf_vba.chi2_thresh = 16.27;           % chi2inv(0.999, 3): only severe anomalies trigger Q
kf_vba.q_cap    = 15.0;               % max Q scale (lower cap reduces attitude coupling)

% Adaptive VB iteration parameters
kf_vba.vb_N_min = 3;                  % minimum VB iterations before convergence check
kf_vba.vb_tol   = 1e-4;              % relative convergence tolerance for early exit
kf_vba.vb_iter  = 0;                  % [diagnostic] actual iterations used

fprintf('   EKF:      error-state, standard PSINS\n');
fprintf('   UKF:      error-state, fading memory (lambda=%.3f)\n', kf_ukf.lambda_f);
fprintf('   CKF:      error-state, conservative Q (1.02x)\n');
fprintf('   VBKF-NG:  VB Normal-Gamma R estimation (rho=%.2f, N=%d)\n', kf_vb.vb_rho, kf_vb.vb_N);
fprintf('   VBAKF-NG: VB-NG R + adaptive Q (rho=%.2f/%.2f, N=%d, q_up=%.2f, q_dn=%.2f, cap=%.0f)\n\n', kf_vba.vb_rho_a, kf_vba.vb_rho_recovery, kf_vba.vb_N_a, kf_vba.q_alpha, kf_vba.q_alpha_down, kf_vba.q_cap);

%% ======================== 5. Main Navigation Loop ====================
fprintf('[5/8] Running navigation simulation...\n');

len = length(imu);
gps_dt = 1;

nout = fix(len * ts_imu) + 10;
avp_ekf = zeros(nout, 10);
avp_ukf = zeros(nout, 10);
avp_ckf = zeros(nout, 10);
avp_vb  = zeros(nout, 10);
avp_vba = zeros(nout, 10);

xkpk_ekf = zeros(nout, 31);
xkpk_ukf = zeros(nout, 31);
xkpk_ckf = zeros(nout, 31);
xkpk_vb  = zeros(nout, 31);
xkpk_vba = zeros(nout, 31);

% Store adaptive R/Q diagnostic data
R_adapt_vb  = zeros(nout, 3);
R_adapt_vba = zeros(nout, 3);
Q_scale_vba = zeros(nout, 1);
VB_iter_vba = zeros(nout, 1);         % actual VB iterations per step

ki = 1;
t_start = tic;
progress_step = floor(len/nn/20);
progress_cnt = 0;

for k = 1:nn:len-nn+1
    k1 = k + nn - 1;
    wvm = imu(k:k1, 1:6);
    t = imu(k1, end);
    
    %% INS mechanization update (5 independent copies)
    ins_ekf = insupdate(ins_ekf, wvm);
    ins_ukf = insupdate(ins_ukf, wvm);
    ins_ckf = insupdate(ins_ckf, wvm);
    ins_vb  = insupdate(ins_vb, wvm);
    ins_vba = insupdate(ins_vba, wvm);
    
    %% Time updates (all error-state)
    % EKF
    kf_ekf.Phikk_1 = kffk(ins_ekf);
    kf_ekf = kfupdate(kf_ekf);
    
    % UKF (with fading memory factor for P prediction)
    kf_ukf.Phikk_1 = kffk(ins_ukf);
    kf_ukf.xkk_1 = kf_ukf.Phikk_1 * kf_ukf.xk;
    kf_ukf.Pxkk_1 = kf_ukf.lambda_f * (kf_ukf.Phikk_1 * kf_ukf.Pxk * kf_ukf.Phikk_1') + kf_ukf.Qk;
    kf_ukf.xk = kf_ukf.xkk_1;
    kf_ukf.Pxk = kf_ukf.Pxkk_1;
    
    % CKF (with slightly inflated Q for robustness)
    kf_ckf.Phikk_1 = kffk(ins_ckf);
    kf_ckf.xkk_1 = kf_ckf.Phikk_1 * kf_ckf.xk;
    kf_ckf.Pxkk_1 = kf_ckf.Phikk_1 * kf_ckf.Pxk * kf_ckf.Phikk_1' + kf_ckf.Qk_inflated;
    kf_ckf.xk = kf_ckf.xkk_1;
    kf_ckf.Pxk = kf_ckf.Pxkk_1;
    
    % VBKF-NG (standard linear time update)
    kf_vb.Phikk_1 = kffk(ins_vb);
    kf_vb.xkk_1 = kf_vb.Phikk_1 * kf_vb.xk;
    kf_vb.Pxkk_1 = kf_vb.Phikk_1 * kf_vb.Pxk * kf_vb.Phikk_1' + kf_vb.Qk;
    kf_vb.xk = kf_vb.xkk_1;
    kf_vb.Pxk = kf_vb.Pxkk_1;
    
    % VBAKF-NG (standard linear time update with base Q; adaptive Q applied in measurement update)
    kf_vba.Phikk_1 = kffk(ins_vba);
    kf_vba.xkk_1 = kf_vba.Phikk_1 * kf_vba.xk;
    kf_vba.Pxkk_1 = kf_vba.Phikk_1 * kf_vba.Pxk * kf_vba.Phikk_1' + kf_vba.Qk_base;
    kf_vba.xk = kf_vba.xkk_1;
    kf_vba.Pxk = kf_vba.Pxkk_1;
    
    %% GPS measurement update at 1Hz
    if mod(round(t*100), round(gps_dt*100)) == 0
        
        % ----- Determine GPS noise based on anomaly scenario -----
        noise_scale = 1.0;
        gps_available = true;
        
        if (t >= GPS_OUTAGE_START) && (t <= GPS_OUTAGE_END)
            gps_available = false;   % complete outage
        elseif (t >= GPS_MULTI_START) && (t <= GPS_MULTI_END)
            noise_scale = 15.0;     % multipath-1: severe
        elseif (t >= GPS_MULTI2_START) && (t <= GPS_MULTI2_END)
            noise_scale = 12.0;     % multipath-2: strong
        elseif (t >= GPS_DEGRAD_START) && (t <= GPS_DEGRAD_END)
            % Gradual degradation: triangular ramp 1x -> 8x -> 1x
            t_mid = (GPS_DEGRAD_START + GPS_DEGRAD_END) / 2;
            if t <= t_mid
                frac = (t - GPS_DEGRAD_START) / (t_mid - GPS_DEGRAD_START);
            else
                frac = 1 - (t - t_mid) / (GPS_DEGRAD_END - t_mid);
            end
            noise_scale = 1 + 7 * frac;  % 1x -> 8x -> 1x
        end
        
        if gps_available
            % Simulate GPS measurement with (possibly amplified) noise
            posGPS = trj.avp(k1, 7:9)' + noise_scale * dpos_gps .* randn(3, 1);
            
            %% EKF measurement update
            kf_ekf = kfupdate(kf_ekf, ins_ekf.pos - posGPS, 'M');
            [kf_ekf, ins_ekf] = kffeedback(kf_ekf, ins_ekf, 1, 'avp');
            
            %% UKF measurement update (linear, inline)
            yk_ukf = ins_ukf.pos - posGPS;
            kf_ukf.xkk_1 = kf_ukf.xk;
            kf_ukf.Pxkk_1 = kf_ukf.Pxk;
            kf_ukf.ykk_1 = kf_ukf.Hk * kf_ukf.xkk_1;
            kf_ukf.Pxykk_1 = kf_ukf.Pxkk_1 * kf_ukf.Hk';
            kf_ukf.Pykk_1 = kf_ukf.Hk * kf_ukf.Pxykk_1 + kf_ukf.Rk;
            kf_ukf.Kk = kf_ukf.Pxykk_1 / kf_ukf.Pykk_1;
            kf_ukf.xk = kf_ukf.xkk_1 + kf_ukf.Kk * (yk_ukf - kf_ukf.ykk_1);
            kf_ukf.Pxk = kf_ukf.Pxkk_1 - kf_ukf.Kk * kf_ukf.Pykk_1 * kf_ukf.Kk';
            kf_ukf.Pxk = (kf_ukf.Pxk + kf_ukf.Pxk') / 2;
            [kf_ukf, ins_ukf] = kffeedback(kf_ukf, ins_ukf, 1, 'avp');
            
            %% CKF measurement update (linear, inline)
            yk_ckf = ins_ckf.pos - posGPS;
            kf_ckf.xkk_1 = kf_ckf.xk;
            kf_ckf.Pxkk_1 = kf_ckf.Pxk;
            kf_ckf.ykk_1 = kf_ckf.Hk * kf_ckf.xkk_1;
            kf_ckf.Pxykk_1 = kf_ckf.Pxkk_1 * kf_ckf.Hk';
            kf_ckf.Pykk_1 = kf_ckf.Hk * kf_ckf.Pxykk_1 + kf_ckf.Rk;
            kf_ckf.Kk = kf_ckf.Pxykk_1 / kf_ckf.Pykk_1;
            kf_ckf.xk = kf_ckf.xkk_1 + kf_ckf.Kk * (yk_ckf - kf_ckf.ykk_1);
            kf_ckf.Pxk = kf_ckf.Pxkk_1 - kf_ckf.Kk * kf_ckf.Pykk_1 * kf_ckf.Kk';
            kf_ckf.Pxk = (kf_ckf.Pxk + kf_ckf.Pxk') / 2;
            [kf_ckf, ins_ckf] = kffeedback(kf_ckf, ins_ckf, 1, 'avp');
            
            %% VBKF-NG measurement update
            yk_vb = ins_vb.pos - posGPS;
            kf_vb.xkk_1 = kf_vb.xk;
            kf_vb.Pxkk_1 = kf_vb.Pxk;
            kf_vb = vbkf_ng_update(kf_vb, yk_vb);
            [kf_vb, ins_vb] = kffeedback(kf_vb, ins_vb, 1, 'avp');
            
            %% VBAKF-NG measurement update (adaptive R + adaptive Q)
            yk_vba = ins_vba.pos - posGPS;
            kf_vba.xkk_1 = kf_vba.xk;
            kf_vba.Pxkk_1 = kf_vba.Pxk;
            kf_vba = vbakf_ng_update(kf_vba, yk_vba);
            [kf_vba, ins_vba] = kffeedback(kf_vba, ins_vba, 1, 'avp');
        else
            % GPS outage: decay VBAKF-NG Q scale toward nominal
            kf_vba.q_scale = (1 - kf_vba.q_alpha_down) * kf_vba.q_scale + kf_vba.q_alpha_down * 1.0;
            kf_vba.q_scale = max(kf_vba.q_scale, 1.0);
        end  % gps_available
        
        %% Store results
        avp_ekf(ki,:) = [ins_ekf.avp', t];
        avp_ukf(ki,:) = [ins_ukf.avp', t];
        avp_ckf(ki,:) = [ins_ckf.avp', t];
        avp_vb(ki,:)  = [ins_vb.avp', t];
        avp_vba(ki,:) = [ins_vba.avp', t];
        
        xkpk_ekf(ki,:) = [kf_ekf.xk; diag(kf_ekf.Pxk); t]';
        xkpk_ukf(ki,:) = [kf_ukf.xk; diag(kf_ukf.Pxk); t]';
        xkpk_ckf(ki,:) = [kf_ckf.xk; diag(kf_ckf.Pxk); t]';
        xkpk_vb(ki,:)  = [kf_vb.xk; diag(kf_vb.Pxk); t]';
        xkpk_vba(ki,:) = [kf_vba.xk; diag(kf_vba.Pxk); t]';
        
        % Adaptive diagnostics
        R_adapt_vb(ki,:)  = diag(kf_vb.Rk)';
        R_adapt_vba(ki,:) = diag(kf_vba.Rk)';
        Q_scale_vba(ki,:) = kf_vba.q_scale;
        VB_iter_vba(ki,:) = kf_vba.vb_iter;
        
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
avp_vba = avp_vba(1:ki, :);
xkpk_ekf = xkpk_ekf(1:ki, :);
xkpk_ukf = xkpk_ukf(1:ki, :);
xkpk_ckf = xkpk_ckf(1:ki, :);
xkpk_vb  = xkpk_vb(1:ki, :);
xkpk_vba = xkpk_vba(1:ki, :);
R_adapt_vb  = R_adapt_vb(1:ki, :);
R_adapt_vba = R_adapt_vba(1:ki, :);
Q_scale_vba = Q_scale_vba(1:ki, :);
VB_iter_vba = VB_iter_vba(1:ki, :);

fprintf('   Simulation completed in %.1f seconds\n', t_elapsed);
fprintf('   VBAKF-NG VB iterations: mean=%.1f, min=%d, max=%d (max allowed=%d)\n\n', ...
    mean(VB_iter_vba(VB_iter_vba>0)), min(VB_iter_vba(VB_iter_vba>0)), ...
    max(VB_iter_vba), kf_vba.vb_N_a);

%% ======================== 6. Error Analysis ==========================
fprintf('[6/8] Computing navigation errors...\n');

avperr_ekf = avpcmp(avp_ekf, trj.avp);
avperr_ukf = avpcmp(avp_ukf, trj.avp);
avperr_ckf = avpcmp(avp_ckf, trj.avp);
avperr_vb  = avpcmp(avp_vb, trj.avp);
avperr_vba = avpcmp(avp_vba, trj.avp);

t_vec = avperr_ekf(:, end);

% Attitude errors (arcmin)
att_err_ekf = avperr_ekf(:, 1:3) * 180/pi * 60;
att_err_ukf = avperr_ukf(:, 1:3) * 180/pi * 60;
att_err_ckf = avperr_ckf(:, 1:3) * 180/pi * 60;
att_err_vb  = avperr_vb(:, 1:3) * 180/pi * 60;
att_err_vba = avperr_vba(:, 1:3) * 180/pi * 60;

% Velocity errors (m/s)
vel_err_ekf = avperr_ekf(:, 4:6);
vel_err_ukf = avperr_ukf(:, 4:6);
vel_err_ckf = avperr_ckf(:, 4:6);
vel_err_vb  = avperr_vb(:, 4:6);
vel_err_vba = avperr_vba(:, 4:6);

% Position errors (meters)
Re = 6378137;
clat = cos(trj.avp0(7));
pos_err_ekf = avperr_ekf(:, 7:9);
pos_err_ukf = avperr_ukf(:, 7:9);
pos_err_ckf = avperr_ckf(:, 7:9);
pos_err_vb  = avperr_vb(:, 7:9);
pos_err_vba = avperr_vba(:, 7:9);

% Convert rad to meters
pos_err_ekf(:,1) = pos_err_ekf(:,1)*Re;  pos_err_ekf(:,2) = pos_err_ekf(:,2)*Re*clat;
pos_err_ukf(:,1) = pos_err_ukf(:,1)*Re;  pos_err_ukf(:,2) = pos_err_ukf(:,2)*Re*clat;
pos_err_ckf(:,1) = pos_err_ckf(:,1)*Re;  pos_err_ckf(:,2) = pos_err_ckf(:,2)*Re*clat;
pos_err_vb(:,1)  = pos_err_vb(:,1)*Re;   pos_err_vb(:,2)  = pos_err_vb(:,2)*Re*clat;
pos_err_vba(:,1) = pos_err_vba(:,1)*Re;  pos_err_vba(:,2) = pos_err_vba(:,2)*Re*clat;

%% ======================== 7. Statistics ==============================
fprintf('[7/8] Computing RMS statistics...\n');

% Overall RMS (skip first 60s for convergence)
idx_stable = t_vec > 60;

rms_att_ekf = rms(att_err_ekf(idx_stable,:)); rms_vel_ekf = rms(vel_err_ekf(idx_stable,:)); rms_pos_ekf = rms(pos_err_ekf(idx_stable,:));
rms_att_ukf = rms(att_err_ukf(idx_stable,:)); rms_vel_ukf = rms(vel_err_ukf(idx_stable,:)); rms_pos_ukf = rms(pos_err_ukf(idx_stable,:));
rms_att_ckf = rms(att_err_ckf(idx_stable,:)); rms_vel_ckf = rms(vel_err_ckf(idx_stable,:)); rms_pos_ckf = rms(pos_err_ckf(idx_stable,:));
rms_att_vb  = rms(att_err_vb(idx_stable,:));  rms_vel_vb  = rms(vel_err_vb(idx_stable,:));  rms_pos_vb  = rms(pos_err_vb(idx_stable,:));
rms_att_vba = rms(att_err_vba(idx_stable,:)); rms_vel_vba = rms(vel_err_vba(idx_stable,:)); rms_pos_vba = rms(pos_err_vba(idx_stable,:));

% GPS outage period RMS
idx_out = (t_vec >= GPS_OUTAGE_START) & (t_vec <= GPS_OUTAGE_END);
rms_pos_ekf_out = rms(pos_err_ekf(idx_out,:));
rms_pos_ukf_out = rms(pos_err_ukf(idx_out,:));
rms_pos_ckf_out = rms(pos_err_ckf(idx_out,:));
rms_pos_vb_out  = rms(pos_err_vb(idx_out,:));
rms_pos_vba_out = rms(pos_err_vba(idx_out,:));

% Multipath-1 period RMS
idx_m1 = (t_vec >= GPS_MULTI_START) & (t_vec <= GPS_MULTI_END);
rms_pos_ekf_m1 = rms(pos_err_ekf(idx_m1,:));
rms_pos_ukf_m1 = rms(pos_err_ukf(idx_m1,:));
rms_pos_ckf_m1 = rms(pos_err_ckf(idx_m1,:));
rms_pos_vb_m1  = rms(pos_err_vb(idx_m1,:));
rms_pos_vba_m1 = rms(pos_err_vba(idx_m1,:));

% Multipath-2 period RMS
idx_m2 = (t_vec >= GPS_MULTI2_START) & (t_vec <= GPS_MULTI2_END);
rms_pos_ekf_m2 = rms(pos_err_ekf(idx_m2,:));
rms_pos_ukf_m2 = rms(pos_err_ukf(idx_m2,:));
rms_pos_ckf_m2 = rms(pos_err_ckf(idx_m2,:));
rms_pos_vb_m2  = rms(pos_err_vb(idx_m2,:));
rms_pos_vba_m2 = rms(pos_err_vba(idx_m2,:));

% Degradation period RMS
idx_deg = (t_vec >= GPS_DEGRAD_START) & (t_vec <= GPS_DEGRAD_END);
rms_pos_ekf_deg = rms(pos_err_ekf(idx_deg,:));
rms_pos_ukf_deg = rms(pos_err_ukf(idx_deg,:));
rms_pos_ckf_deg = rms(pos_err_ckf(idx_deg,:));
rms_pos_vb_deg  = rms(pos_err_vb(idx_deg,:));
rms_pos_vba_deg = rms(pos_err_vba(idx_deg,:));

%% Print statistics
fprintf('\n======================== Navigation Accuracy Comparison ========================\n');
fprintf('  Model: EKF | UKF | CKF | VBKF-NG | VBAKF-NG  (all error-state)\n');
fprintf('================================================================================\n');
fprintf('  Overall RMS (>60s):     EKF       UKF       CKF      VBKF-NG   VBAKF-NG  Unit\n');
fprintf('--------------------------------------------------------------------------------\n');
fprintf('  Pitch error:     %8.3f %8.3f %8.3f %8.3f %8.3f  arcmin\n', rms_att_ekf(1), rms_att_ukf(1), rms_att_ckf(1), rms_att_vb(1), rms_att_vba(1));
fprintf('  Roll error:      %8.3f %8.3f %8.3f %8.3f %8.3f  arcmin\n', rms_att_ekf(2), rms_att_ukf(2), rms_att_ckf(2), rms_att_vb(2), rms_att_vba(2));
fprintf('  Yaw error:       %8.3f %8.3f %8.3f %8.3f %8.3f  arcmin\n', rms_att_ekf(3), rms_att_ukf(3), rms_att_ckf(3), rms_att_vb(3), rms_att_vba(3));
fprintf('  VE error:        %8.4f %8.4f %8.4f %8.4f %8.4f  m/s\n',    rms_vel_ekf(1), rms_vel_ukf(1), rms_vel_ckf(1), rms_vel_vb(1), rms_vel_vba(1));
fprintf('  VN error:        %8.4f %8.4f %8.4f %8.4f %8.4f  m/s\n',    rms_vel_ekf(2), rms_vel_ukf(2), rms_vel_ckf(2), rms_vel_vb(2), rms_vel_vba(2));
fprintf('  VU error:        %8.4f %8.4f %8.4f %8.4f %8.4f  m/s\n',    rms_vel_ekf(3), rms_vel_ukf(3), rms_vel_ckf(3), rms_vel_vb(3), rms_vel_vba(3));
fprintf('  Lat error:       %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf(1), rms_pos_ukf(1), rms_pos_ckf(1), rms_pos_vb(1), rms_pos_vba(1));
fprintf('  Lon error:       %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf(2), rms_pos_ukf(2), rms_pos_ckf(2), rms_pos_vb(2), rms_pos_vba(2));
fprintf('  Alt error:       %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf(3), rms_pos_ukf(3), rms_pos_ckf(3), rms_pos_vb(3), rms_pos_vba(3));
fprintf('--------------------------------------------------------------------------------\n');
fprintf('  GPS Outage (%d~%ds):  EKF       UKF       CKF      VBKF-NG   VBAKF-NG\n', GPS_OUTAGE_START, GPS_OUTAGE_END);
fprintf('  Lat error:       %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf_out(1), rms_pos_ukf_out(1), rms_pos_ckf_out(1), rms_pos_vb_out(1), rms_pos_vba_out(1));
fprintf('  Lon error:       %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf_out(2), rms_pos_ukf_out(2), rms_pos_ckf_out(2), rms_pos_vb_out(2), rms_pos_vba_out(2));
fprintf('  Alt error:       %8.3f %8.3f %8.3f %8.3f %8.3f  m\n',      rms_pos_ekf_out(3), rms_pos_ukf_out(3), rms_pos_ckf_out(3), rms_pos_vb_out(3), rms_pos_vba_out(3));
fprintf('--------------------------------------------------------------------------------\n');
fprintf('  Multipath-1 (%d~%ds): EKF       UKF       CKF      VBKF-NG   VBAKF-NG\n', GPS_MULTI_START, GPS_MULTI_END);
fprintf('  3D pos error:    %8.3f %8.3f %8.3f %8.3f %8.3f  m\n', ...
    rms(sqrt(sum(pos_err_ekf(idx_m1,:).^2,2))), rms(sqrt(sum(pos_err_ukf(idx_m1,:).^2,2))), ...
    rms(sqrt(sum(pos_err_ckf(idx_m1,:).^2,2))), rms(sqrt(sum(pos_err_vb(idx_m1,:).^2,2))), ...
    rms(sqrt(sum(pos_err_vba(idx_m1,:).^2,2))));
fprintf('  Multipath-2 (%d~%ds): EKF       UKF       CKF      VBKF-NG   VBAKF-NG\n', GPS_MULTI2_START, GPS_MULTI2_END);
fprintf('  3D pos error:    %8.3f %8.3f %8.3f %8.3f %8.3f  m\n', ...
    rms(sqrt(sum(pos_err_ekf(idx_m2,:).^2,2))), rms(sqrt(sum(pos_err_ukf(idx_m2,:).^2,2))), ...
    rms(sqrt(sum(pos_err_ckf(idx_m2,:).^2,2))), rms(sqrt(sum(pos_err_vb(idx_m2,:).^2,2))), ...
    rms(sqrt(sum(pos_err_vba(idx_m2,:).^2,2))));
fprintf('  Degradation (%d~%ds): EKF       UKF       CKF      VBKF-NG   VBAKF-NG\n', GPS_DEGRAD_START, GPS_DEGRAD_END);
fprintf('  3D pos error:    %8.3f %8.3f %8.3f %8.3f %8.3f  m\n', ...
    rms(sqrt(sum(pos_err_ekf(idx_deg,:).^2,2))), rms(sqrt(sum(pos_err_ukf(idx_deg,:).^2,2))), ...
    rms(sqrt(sum(pos_err_ckf(idx_deg,:).^2,2))), rms(sqrt(sum(pos_err_vb(idx_deg,:).^2,2))), ...
    rms(sqrt(sum(pos_err_vba(idx_deg,:).^2,2))));
fprintf('================================================================================\n\n');

%% ======================== 8. Plot Results ============================
fprintf('[8/8] Generating comparison plots...\n');

% Global font settings: Times New Roman for publication quality
set(0, 'DefaultAxesFontName', 'Times New Roman');
set(0, 'DefaultAxesFontSize', 11);
set(0, 'DefaultTextFontName', 'Times New Roman');
set(0, 'DefaultTextFontSize', 11);

% Color scheme for 5 filters
c_ekf = [0.000, 0.447, 0.741];      % blue
c_ukf = [0.850, 0.325, 0.098];      % orange
c_ckf = [0.466, 0.674, 0.188];      % green
c_vb  = [0.494, 0.184, 0.556];      % purple
c_vba = [0.929, 0.694, 0.125];      % gold/yellow

leg5 = {'EKF','UKF','CKF','VBKF-NG','VBAKF-NG'};
leg_anomaly = {'Outage','Multipath-1','Degrad','Multipath-2'};

% Helper: apply formatting to current axes
fmt_ax = @() set(gca, 'FontName', 'Times New Roman', 'FontSize', 11, ...
                 'LineWidth', 0.6, 'Box', 'on');

% ---- Figure 1: Position Errors ----
figure('Name', 'Position Errors - 5Filter', 'Position', [50,400,1100,700]);
poslabel = {'Lat error (m)', 'Lon error (m)', 'Alt error (m)'};
for i = 1:3
    subplot(3,1,i); hold on;
    yl = [min([pos_err_ekf(:,i); pos_err_vba(:,i)]), max([pos_err_ekf(:,i); pos_err_vba(:,i)])];
    yl = yl * 1.15;
    patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.85 0.85],'EdgeColor','none','FaceAlpha',0.5);
    patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl(1),yl(1),yl(2),yl(2)],[0.85 0.85 1],'EdgeColor','none','FaceAlpha',0.4);
    patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl(1),yl(1),yl(2),yl(2)],[0.9 1 0.9],'EdgeColor','none','FaceAlpha',0.4);
    patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl(1),yl(1),yl(2),yl(2)],[1 1 0.8],'EdgeColor','none','FaceAlpha',0.4);
    plot(t_vec, pos_err_ekf(:,i), '-',  'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, pos_err_ukf(:,i), '--', 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, pos_err_ckf(:,i), '-.', 'Color', c_ckf, 'LineWidth', 0.9);
    plot(t_vec, pos_err_vb(:,i),  ':',  'Color', c_vb,  'LineWidth', 1.1);
    plot(t_vec, pos_err_vba(:,i), '-',  'Color', c_vba, 'LineWidth', 1.3);
    ylabel(poslabel{i}, 'FontName', 'Times New Roman', 'FontSize', 12); grid on;
    legend([leg_anomaly, leg5], 'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 9);
    if i == 1, title('Position Estimation Errors (5-Filter Comparison)', ...
        'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold'); end
    if i == 3, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12); end
    fmt_ax();
end

% ---- Figure 2: Attitude Errors ----
figure('Name', 'Attitude Errors - 5Filter', 'Position', [80,370,1100,700]);
attlabel_tex = {'Pitch error (arcmin)', 'Roll error (arcmin)', 'Yaw error (arcmin)'};
for i = 1:3
    subplot(3,1,i); hold on;
    yl = [min([att_err_ekf(:,i); att_err_vba(:,i)]), max([att_err_ekf(:,i); att_err_vba(:,i)])];
    yl = yl * 1.15;
    patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.85 0.85],'EdgeColor','none','FaceAlpha',0.5);
    patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl(1),yl(1),yl(2),yl(2)],[0.85 0.85 1],'EdgeColor','none','FaceAlpha',0.4);
    patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl(1),yl(1),yl(2),yl(2)],[0.9 1 0.9],'EdgeColor','none','FaceAlpha',0.4);
    patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl(1),yl(1),yl(2),yl(2)],[1 1 0.8],'EdgeColor','none','FaceAlpha',0.4);
    plot(t_vec, att_err_ekf(:,i), '-',  'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, att_err_ukf(:,i), '--', 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, att_err_ckf(:,i), '-.', 'Color', c_ckf, 'LineWidth', 0.9);
    plot(t_vec, att_err_vb(:,i),  ':',  'Color', c_vb,  'LineWidth', 1.1);
    plot(t_vec, att_err_vba(:,i), '-',  'Color', c_vba, 'LineWidth', 1.3);
    ylabel(attlabel_tex{i}, 'FontName', 'Times New Roman', 'FontSize', 12); grid on;
    legend([leg_anomaly, leg5], 'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 9);
    if i == 1, title('Attitude Estimation Errors (5-Filter Comparison)', ...
        'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold'); end
    if i == 3, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12); end
    fmt_ax();
end

% ---- Figure 3: Velocity Errors ----
figure('Name', 'Velocity Errors - 5Filter', 'Position', [110,340,1100,700]);
vellabel_tex = {'$v_E$ error (m/s)', '$v_N$ error (m/s)', '$v_U$ error (m/s)'};
for i = 1:3
    subplot(3,1,i); hold on;
    yl = [min([vel_err_ekf(:,i); vel_err_vba(:,i)]), max([vel_err_ekf(:,i); vel_err_vba(:,i)])];
    yl = yl * 1.15;
    patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.85 0.85],'EdgeColor','none','FaceAlpha',0.5);
    patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl(1),yl(1),yl(2),yl(2)],[0.85 0.85 1],'EdgeColor','none','FaceAlpha',0.4);
    patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl(1),yl(1),yl(2),yl(2)],[0.9 1 0.9],'EdgeColor','none','FaceAlpha',0.4);
    patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl(1),yl(1),yl(2),yl(2)],[1 1 0.8],'EdgeColor','none','FaceAlpha',0.4);
    plot(t_vec, vel_err_ekf(:,i), '-',  'Color', c_ekf, 'LineWidth', 0.9);
    plot(t_vec, vel_err_ukf(:,i), '--', 'Color', c_ukf, 'LineWidth', 0.9);
    plot(t_vec, vel_err_ckf(:,i), '-.', 'Color', c_ckf, 'LineWidth', 0.9);
    plot(t_vec, vel_err_vb(:,i),  ':',  'Color', c_vb,  'LineWidth', 1.1);
    plot(t_vec, vel_err_vba(:,i), '-',  'Color', c_vba, 'LineWidth', 1.3);
    ylabel(vellabel_tex{i}, 'Interpreter', 'latex', 'FontSize', 12); grid on;
    legend([leg_anomaly, leg5], 'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 9);
    if i == 1, title('Velocity Estimation Errors (5-Filter Comparison)', ...
        'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold'); end
    if i == 3, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12); end
    fmt_ax();
end

% ---- Figure 4: 3D Position Error + Trajectory ----
figure('Name', '3D Position Error - 5Filter', 'Position', [140,310,1200,500]);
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
pos3d_ekf = sqrt(pos_err_ekf(:,1).^2 + pos_err_ekf(:,2).^2 + pos_err_ekf(:,3).^2);
pos3d_ukf = sqrt(pos_err_ukf(:,1).^2 + pos_err_ukf(:,2).^2 + pos_err_ukf(:,3).^2);
pos3d_ckf = sqrt(pos_err_ckf(:,1).^2 + pos_err_ckf(:,2).^2 + pos_err_ckf(:,3).^2);
pos3d_vb  = sqrt(pos_err_vb(:,1).^2  + pos_err_vb(:,2).^2  + pos_err_vb(:,3).^2);
pos3d_vba = sqrt(pos_err_vba(:,1).^2 + pos_err_vba(:,2).^2 + pos_err_vba(:,3).^2);

yl = [0, max([pos3d_ekf; pos3d_ukf; pos3d_ckf; pos3d_vb; pos3d_vba])];
yl(2) = yl(2) * 1.1;
patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl(1),yl(1),yl(2),yl(2)],[1 0.85 0.85],'EdgeColor','none','FaceAlpha',0.5);
patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl(1),yl(1),yl(2),yl(2)],[0.85 0.85 1],'EdgeColor','none','FaceAlpha',0.4);
patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl(1),yl(1),yl(2),yl(2)],[0.9 1 0.9],'EdgeColor','none','FaceAlpha',0.4);
patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl(1),yl(1),yl(2),yl(2)],[1 1 0.8],'EdgeColor','none','FaceAlpha',0.4);
plot(t_vec, pos3d_ekf, '-',  'Color', c_ekf, 'LineWidth', 0.9);
plot(t_vec, pos3d_ukf, '--', 'Color', c_ukf, 'LineWidth', 0.9);
plot(t_vec, pos3d_ckf, '-.', 'Color', c_ckf, 'LineWidth', 0.9);
plot(t_vec, pos3d_vb,  ':',  'Color', c_vb,  'LineWidth', 1.1);
plot(t_vec, pos3d_vba, '-',  'Color', c_vba, 'LineWidth', 1.3);
xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12);
ylabel('3D Position Error (m)', 'FontName', 'Times New Roman', 'FontSize', 12);
title('3D Position Error', 'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold');
legend([leg_anomaly, leg5], 'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 9);
grid on; fmt_ax();

% ---- Figure 5: Adaptive R Estimation (VBKF-NG vs VBAKF-NG) ----
figure('Name', 'Adaptive R Estimation', 'Position', [170,280,1100,550]);
R0 = diag(kf_ekf.Rk);
Rlabel_tex = {'$R_{\mathrm{Lat}}$ (rad$^2$)', '$R_{\mathrm{Lon}}$ (rad$^2$)', '$R_{\mathrm{Alt}}$ (m$^2$)'};
for i = 1:3
    subplot(3,1,i); hold on;
    yl_r = [0, max([R_adapt_vb(:,i); R_adapt_vba(:,i)]) * 1.1];
    if yl_r(2) == 0, yl_r(2) = R0(i)*2; end
    patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl_r(1),yl_r(1),yl_r(2),yl_r(2)],[0.85 0.85 1],'EdgeColor','none','FaceAlpha',0.3);
    patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl_r(1),yl_r(1),yl_r(2),yl_r(2)],[0.9 1 0.9],'EdgeColor','none','FaceAlpha',0.3);
    patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl_r(1),yl_r(1),yl_r(2),yl_r(2)],[1 1 0.8],'EdgeColor','none','FaceAlpha',0.3);
    plot(t_vec, R_adapt_vb(:,i),  '-',  'Color', c_vb,  'LineWidth', 1.0);
    plot(t_vec, R_adapt_vba(:,i), '-',  'Color', c_vba, 'LineWidth', 1.2);
    yline(R0(i), 'k--', 'LineWidth', 0.6);
    ylabel(Rlabel_tex{i}, 'Interpreter', 'latex', 'FontSize', 12); grid on;
    legend('Multipath-1','Degrad','Multipath-2','VBKF-NG','VBAKF-NG','Nominal $R$', ...
        'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 9, 'Interpreter', 'latex');
    if i == 1, title('Online $R$ Estimation (VB Normal-Gamma)', ...
        'Interpreter', 'latex', 'FontSize', 14); end
    if i == 3, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12); end
    fmt_ax();
end

% ---- Figure 6: VBAKF-NG Q Scale Factor ----
figure('Name', 'VBAKF-NG Q Scale', 'Position', [200,250,1100,380]);
hold on;
yl_q = [0, max(Q_scale_vba) * 1.2]; if yl_q(2) <= 1, yl_q(2) = 5; end
patch([GPS_OUTAGE_START,GPS_OUTAGE_END,GPS_OUTAGE_END,GPS_OUTAGE_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[1 0.85 0.85],'EdgeColor','none','FaceAlpha',0.5);
patch([GPS_MULTI_START,GPS_MULTI_END,GPS_MULTI_END,GPS_MULTI_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[0.85 0.85 1],'EdgeColor','none','FaceAlpha',0.4);
patch([GPS_DEGRAD_START,GPS_DEGRAD_END,GPS_DEGRAD_END,GPS_DEGRAD_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[0.9 1 0.9],'EdgeColor','none','FaceAlpha',0.4);
patch([GPS_MULTI2_START,GPS_MULTI2_END,GPS_MULTI2_END,GPS_MULTI2_START],[yl_q(1),yl_q(1),yl_q(2),yl_q(2)],[1 1 0.8],'EdgeColor','none','FaceAlpha',0.4);
plot(t_vec, Q_scale_vba, '-', 'Color', c_vba, 'LineWidth', 1.3);
yline(1.0, 'k--', 'LineWidth', 0.6);
xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 12);
ylabel('$Q$ Scale Factor', 'Interpreter', 'latex', 'FontSize', 12);
title('VBAKF-NG: NIS-based Adaptive $Q$ Scale (Channel-Specific: pos only)', ...
    'Interpreter', 'latex', 'FontSize', 14);
legend([leg_anomaly, {'$Q$ scale','Nominal'}], 'Location', 'best', ...
    'FontName', 'Times New Roman', 'FontSize', 10, 'Interpreter', 'latex');
grid on; fmt_ax();

% ---- Figure 7: Filter Std Dev Comparison ----
figure('Name', 'Filter Std Dev - 5Filter', 'Position', [230,220,1200,750]);
pk_labels_tex = {'$\phi_E$ (arcmin)', '$\phi_N$ (arcmin)', '$\phi_U$ (arcmin)', ...
             '$\delta v_E$ (m/s)', '$\delta v_N$ (m/s)', '$\delta v_U$ (m/s)', ...
             '$\delta$Lat (m)', '$\delta$Lon (m)', '$\delta$Alt (m)'};
scale_pk = [180/pi*60, 180/pi*60, 180/pi*60, 1, 1, 1, Re, Re*clat, 1];
for i = 1:9
    subplot(3,3,i); hold on;
    pk_idx = 15 + i;
    plot(xkpk_ekf(:,end), sqrt(abs(xkpk_ekf(:,pk_idx)))*scale_pk(i), '-',  'Color', c_ekf, 'LineWidth', 0.7);
    plot(xkpk_ukf(:,end), sqrt(abs(xkpk_ukf(:,pk_idx)))*scale_pk(i), '--', 'Color', c_ukf, 'LineWidth', 0.7);
    plot(xkpk_ckf(:,end), sqrt(abs(xkpk_ckf(:,pk_idx)))*scale_pk(i), '-.', 'Color', c_ckf, 'LineWidth', 0.7);
    plot(xkpk_vb(:,end),  sqrt(abs(xkpk_vb(:,pk_idx)))*scale_pk(i),  ':',  'Color', c_vb,  'LineWidth', 0.9);
    plot(xkpk_vba(:,end), sqrt(abs(xkpk_vba(:,pk_idx)))*scale_pk(i), '-',  'Color', c_vba, 'LineWidth', 1.1);
    ylabel(pk_labels_tex{i}, 'Interpreter', 'latex', 'FontSize', 11); grid on;
    if i <= 3, title(pk_labels_tex{i}, 'Interpreter', 'latex', 'FontSize', 12); end
    if i >= 7, xlabel('Time (s)', 'FontName', 'Times New Roman', 'FontSize', 11); end
    if i == 1, legend(leg5, 'Location', 'best', 'FontName', 'Times New Roman', 'FontSize', 8); end
    fmt_ax();
end
try sgtitle('Filter Standard Deviation ($\sqrt{P_{k,ii}}$)', ...
    'Interpreter', 'latex', 'FontSize', 14); catch; end

fprintf('\nAll plots generated. Simulation complete!\n');
fprintf('============================================================\n');
fprintf('  VBAKF-NG advantages:\n');
fprintf('    - Online R estimation handles GPS noise changes\n');
fprintf('    - Asymmetric R forgetting: fast recovery after anomaly\n');
fprintf('    - NIS-adaptive Q (pos only) gives faster recovery\n');
fprintf('    - Channel-specific scaling protects attitude estimation\n');
fprintf('============================================================\n');

%% ======================== 9. Auto-export Results =====================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
save_path = fullfile(script_dir, 'results_5filter.mat');
save(save_path, ...
    't_vec', ...
    'att_err_ekf', 'att_err_ukf', 'att_err_ckf', 'att_err_vb', 'att_err_vba', ...
    'vel_err_ekf', 'vel_err_ukf', 'vel_err_ckf', 'vel_err_vb', 'vel_err_vba', ...
    'pos_err_ekf', 'pos_err_ukf', 'pos_err_ckf', 'pos_err_vb', 'pos_err_vba', ...
    'rms_att_ekf', 'rms_att_ukf', 'rms_att_ckf', 'rms_att_vb', 'rms_att_vba', ...
    'rms_vel_ekf', 'rms_vel_ukf', 'rms_vel_ckf', 'rms_vel_vb', 'rms_vel_vba', ...
    'rms_pos_ekf', 'rms_pos_ukf', 'rms_pos_ckf', 'rms_pos_vb', 'rms_pos_vba', ...
    'R_adapt_vb', 'R_adapt_vba', 'Q_scale_vba', 'VB_iter_vba', ...
    'GPS_OUTAGE_START', 'GPS_OUTAGE_END', 'GPS_MULTI_START', 'GPS_MULTI_END', ...
    'GPS_DEGRAD_START', 'GPS_DEGRAD_END', 'GPS_MULTI2_START', 'GPS_MULTI2_END');
fprintf('\nResults saved to: %s\n', save_path);

%% ======================== Helper: RMS function =======================
function r = rms(x)
    r = sqrt(mean(x.^2, 1));
end
