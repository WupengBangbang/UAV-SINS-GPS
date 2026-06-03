% =========================================================================
%  UAV INS/GPS Integrated Navigation - Monte Carlo 6-Filter Comparison
%  EKF vs UKF vs CKF vs VBKF-NG vs VBAKF-NG vs VBAKF-NG-DCS
% =========================================================================
%  Runs N_MC independent simulations with different random seeds.
%  Same filter settings and GPS anomaly scenarios (including pulse outliers)
%  as main_UAV_SINS_GPS_6Filter.m.
%
%  Output:
%    - Console: mean +/- std statistics table
%    - Figures: bar charts with error bars, box plots
%    - File:   results_6filter_MC.mat
%
%  Requires: PSINS toolbox + vbkf_ng_update.m + vbakf_ng_update.m
%            + vbakf_ng_dcs_update.m
% =========================================================================

clear; clc; close all;

%% ==================== MC Configuration ==================================
N_MC = 50;
fprintf('============================================================\n');
fprintf('  Monte Carlo 6-Filter Comparison (%d runs)\n', N_MC);
fprintf('  EKF vs UKF vs CKF vs VBKF-NG vs VBAKF-NG vs VBAKF-NG-DCS\n');
fprintf('============================================================\n\n');

%% ==================== 1. Global Init & Trajectory (once) ================
fprintf('[1/5] Generating trajectory and setting parameters...\n');
glvs; psinstypedef(153);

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

%% ==================== 2. Sensor & GPS Parameters ========================
gyro_bias = 30;  acc_bias = 5000;
gyro_arw = 0.5;  acc_vrw = 200;
att_err_init = [2.0; 2.0; 10.0];
vel_err_init = [1.0; 1.0; 2.0];
pos_err_init = [20; 20; 30];
gps_h_acc = 5.0; gps_v_acc = 8.0;

imuerr = imuerrset(gyro_bias, acc_bias, gyro_arw, acc_vrw);
dpos_gps_m = [gps_h_acc; gps_h_acc; gps_v_acc];
Re = 6378137; lat0_rad = pos0(1);
dpos_gps = [dpos_gps_m(1)/Re; dpos_gps_m(2)/(Re*cos(lat0_rad)); dpos_gps_m(3)];
davp0 = avpseterr(att_err_init, vel_err_init, pos_err_init);

% GPS anomaly timing (5 scenarios)
GPS_OUTAGE_START = 250;   GPS_OUTAGE_END = 310;
GPS_MULTI_START  = 130;   GPS_MULTI_END  = 180;
GPS_DEGRAD_START = 380;   GPS_DEGRAD_END = 460;
GPS_MULTI2_START = 490;   GPS_MULTI2_END = 520;
GPS_PULSE_START  = 315;   GPS_PULSE_END  = 340;
GPS_PULSE_SCALE  = 100;
GPS_PULSE_PERIOD = 5;

[nn, ts_imu, nts] = nnts(4, trj.ts);
clat = cos(trj.avp0(7));

fprintf('   Trajectory: %.1f s | IMU: %d samples | MC runs: %d\n', ...
    trj.imu(end,7), size(trj.imu,1), N_MC);
fprintf('   Anomalies: Multipath-1/2, Outage, Degradation, Pulse Outliers\n');
fprintf('   Estimated time: ~%.0f seconds\n\n', 5.0 * N_MC);

%% ==================== 3. Preallocate MC Storage =========================
filter_names = {'EKF','UKF','CKF','VBKF_NG','VBAKF_NG','VBAKF_NG_DCS'};
nf = 6;

mc_att = zeros(N_MC, 3, nf);
mc_vel = zeros(N_MC, 3, nf);
mc_pos = zeros(N_MC, 3, nf);

mc_pos3d_m1  = zeros(N_MC, nf);
mc_pos3d_m2  = zeros(N_MC, nf);
mc_pos3d_deg = zeros(N_MC, nf);
mc_pos3d_out = zeros(N_MC, nf);
mc_pos3d_pls = zeros(N_MC, nf);  % pulse outlier period

mc_vb_iter_mean_vba = zeros(N_MC, 1);
mc_vb_iter_mean_dcs = zeros(N_MC, 1);

%% ==================== 4. Monte Carlo Loop ===============================
fprintf('[2/5] Running Monte Carlo simulations...\n');
t_mc_start = tic;

for mc = 1:N_MC
    rng(mc);
    
    imu_mc = imuadderr(trj.imu, imuerr);
    len = length(imu_mc);
    
    % --- Initialize 6 INS copies ---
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
    kf_vb.vb_rho = 1 - 5e-2; kf_vb.vb_N = 5;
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
    kf_vba.vb_rho_a = 1 - 6e-2; kf_vba.vb_N_a = 10;
    vba_a0 = 25 * ones(3,1);
    kf_vba.vb_a0 = vba_a0; kf_vba.vb_a = vba_a0;
    kf_vba.vb_b = vba_a0 .* diag(kf_vba.Rk);
    kf_vba.vb_rho_recovery = 0.85;
    kf_vba.vb_b0 = vba_a0 .* diag(kf_vba.Rk);
    kf_vba.q_scale = 1.0; kf_vba.q_alpha = 0.30; kf_vba.q_alpha_down = 0.70;
    kf_vba.q_idx = 7:9;
    kf_vba.nis_win = ones(5,1) * 3.0; kf_vba.nis_winlen = 5;
    kf_vba.R_min = 0.01 * diag(kf_vba.Rk);
    kf_vba.chi2_thresh = 16.27; kf_vba.q_cap = 15.0;
    kf_vba.vb_N_min = 3; kf_vba.vb_tol = 1e-4; kf_vba.vb_iter = 0;
    
    % --- VBAKF-NG-DCS ---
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
    kf_dcs.vb_rho_a = 1 - 6e-2; kf_dcs.vb_N_a = 10;
    kf_dcs.vb_a0 = vba_a0; kf_dcs.vb_a = vba_a0;
    kf_dcs.vb_b = vba_a0 .* diag(kf_dcs.Rk);
    kf_dcs.vb_rho_recovery = 0.85;
    kf_dcs.vb_b0 = vba_a0 .* diag(kf_dcs.Rk);
    kf_dcs.q_scale = 1.0; kf_dcs.q_alpha = 0.30; kf_dcs.q_alpha_down = 0.70;
    kf_dcs.q_idx = 7:9;
    kf_dcs.nis_win = ones(5,1) * 3.0; kf_dcs.nis_winlen = 5;
    kf_dcs.R_min = 0.01 * diag(kf_dcs.Rk);
    kf_dcs.chi2_thresh = 16.27; kf_dcs.q_cap = 15.0;
    kf_dcs.vb_N_min = 3; kf_dcs.vb_tol = 1e-4; kf_dcs.vb_iter = 0;
    kf_dcs.dcs_theta = 2.35;
    kf_dcs.dcs_psi_min = 0.01;
    kf_dcs.dcs_weights = ones(3,1);
    
    % --- Storage ---
    nout = fix(len * ts_imu) + 10;
    avp_ekf = zeros(nout,10); avp_ukf = zeros(nout,10); avp_ckf = zeros(nout,10);
    avp_vb  = zeros(nout,10); avp_vba = zeros(nout,10); avp_dcs = zeros(nout,10);
    vb_iters_vba = zeros(nout,1); vb_iters_dcs = zeros(nout,1);
    ki = 1; gps_dt = 1;
    
    % ========== Navigation Loop ==========
    for k = 1:nn:len-nn+1
        k1 = k + nn - 1;
        wvm = imu_mc(k:k1, 1:6);
        t = imu_mc(k1, end);
        
        ins_ekf = insupdate(ins_ekf, wvm); ins_ukf = insupdate(ins_ukf, wvm);
        ins_ckf = insupdate(ins_ckf, wvm); ins_vb  = insupdate(ins_vb, wvm);
        ins_vba = insupdate(ins_vba, wvm); ins_dcs = insupdate(ins_dcs, wvm);
        
        % Time updates
        kf_ekf.Phikk_1 = kffk(ins_ekf); kf_ekf = kfupdate(kf_ekf);
        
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
        
        % GPS measurement update at 1Hz
        if mod(round(t*100), round(gps_dt*100)) == 0
            noise_scale = 1.0;
            gps_available = true;
            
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
                t_in = round(t - GPS_PULSE_START);
                if mod(t_in, GPS_PULSE_PERIOD) == 0
                    noise_scale = GPS_PULSE_SCALE;
                end
            end
            
            if gps_available
                posGPS = trj.avp(k1, 7:9)' + noise_scale * dpos_gps .* randn(3,1);
                
                % EKF
                kf_ekf = kfupdate(kf_ekf, ins_ekf.pos - posGPS, 'M');
                [kf_ekf, ins_ekf] = kffeedback(kf_ekf, ins_ekf, 1, 'avp');
                
                % UKF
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
                
                % CKF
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
                
                % VBKF-NG
                yk_vb = ins_vb.pos - posGPS;
                kf_vb.xkk_1 = kf_vb.xk; kf_vb.Pxkk_1 = kf_vb.Pxk;
                kf_vb = vbkf_ng_update(kf_vb, yk_vb);
                [kf_vb, ins_vb] = kffeedback(kf_vb, ins_vb, 1, 'avp');
                
                % VBAKF-NG
                yk_vba = ins_vba.pos - posGPS;
                kf_vba.xkk_1 = kf_vba.xk; kf_vba.Pxkk_1 = kf_vba.Pxk;
                kf_vba = vbakf_ng_update(kf_vba, yk_vba);
                [kf_vba, ins_vba] = kffeedback(kf_vba, ins_vba, 1, 'avp');
                
                % VBAKF-NG-DCS
                yk_dcs = ins_dcs.pos - posGPS;
                kf_dcs.xkk_1 = kf_dcs.xk; kf_dcs.Pxkk_1 = kf_dcs.Pxk;
                kf_dcs = vbakf_ng_dcs_update(kf_dcs, yk_dcs);
                [kf_dcs, ins_dcs] = kffeedback(kf_dcs, ins_dcs, 1, 'avp');
            else
                kf_vba.q_scale = (1 - kf_vba.q_alpha_down) * kf_vba.q_scale + kf_vba.q_alpha_down * 1.0;
                kf_vba.q_scale = max(kf_vba.q_scale, 1.0);
                kf_dcs.q_scale = (1 - kf_dcs.q_alpha_down) * kf_dcs.q_scale + kf_dcs.q_alpha_down * 1.0;
                kf_dcs.q_scale = max(kf_dcs.q_scale, 1.0);
            end
            
            avp_ekf(ki,:) = [ins_ekf.avp', t]; avp_ukf(ki,:) = [ins_ukf.avp', t];
            avp_ckf(ki,:) = [ins_ckf.avp', t]; avp_vb(ki,:)  = [ins_vb.avp', t];
            avp_vba(ki,:) = [ins_vba.avp', t]; avp_dcs(ki,:) = [ins_dcs.avp', t];
            vb_iters_vba(ki) = kf_vba.vb_iter;
            vb_iters_dcs(ki) = kf_dcs.vb_iter;
            ki = ki + 1;
        end
    end
    ki = ki - 1;
    avp_ekf = avp_ekf(1:ki,:); avp_ukf = avp_ukf(1:ki,:); avp_ckf = avp_ckf(1:ki,:);
    avp_vb  = avp_vb(1:ki,:);  avp_vba = avp_vba(1:ki,:); avp_dcs = avp_dcs(1:ki,:);
    vb_iters_vba = vb_iters_vba(1:ki); vb_iters_dcs = vb_iters_dcs(1:ki);
    
    % ========== Error Computation ==========
    avperr_ekf = avpcmp(avp_ekf, trj.avp); avperr_ukf = avpcmp(avp_ukf, trj.avp);
    avperr_ckf = avpcmp(avp_ckf, trj.avp); avperr_vb  = avpcmp(avp_vb, trj.avp);
    avperr_vba = avpcmp(avp_vba, trj.avp); avperr_dcs = avpcmp(avp_dcs, trj.avp);
    t_vec = avperr_ekf(:, end);
    
    att_e = {avperr_ekf(:,1:3)*180/pi*60, avperr_ukf(:,1:3)*180/pi*60, ...
             avperr_ckf(:,1:3)*180/pi*60, avperr_vb(:,1:3)*180/pi*60, ...
             avperr_vba(:,1:3)*180/pi*60, avperr_dcs(:,1:3)*180/pi*60};
    vel_e = {avperr_ekf(:,4:6), avperr_ukf(:,4:6), avperr_ckf(:,4:6), ...
             avperr_vb(:,4:6), avperr_vba(:,4:6), avperr_dcs(:,4:6)};
    pos_e_raw = {avperr_ekf(:,7:9), avperr_ukf(:,7:9), avperr_ckf(:,7:9), ...
                 avperr_vb(:,7:9), avperr_vba(:,7:9), avperr_dcs(:,7:9)};
    pos_e = cell(1,6);
    for f = 1:6
        pe = pos_e_raw{f};
        pe(:,1) = pe(:,1) * Re;
        pe(:,2) = pe(:,2) * Re * clat;
        pos_e{f} = pe;
    end
    
    idx_s = t_vec > 60;
    for f = 1:6
        mc_att(mc,:,f) = rms_local(att_e{f}(idx_s,:));
        mc_vel(mc,:,f) = rms_local(vel_e{f}(idx_s,:));
        mc_pos(mc,:,f) = rms_local(pos_e{f}(idx_s,:));
    end
    
    idx_m1  = (t_vec >= GPS_MULTI_START) & (t_vec <= GPS_MULTI_END);
    idx_m2  = (t_vec >= GPS_MULTI2_START) & (t_vec <= GPS_MULTI2_END);
    idx_deg = (t_vec >= GPS_DEGRAD_START) & (t_vec <= GPS_DEGRAD_END);
    idx_out = (t_vec >= GPS_OUTAGE_START) & (t_vec <= GPS_OUTAGE_END);
    idx_pls = (t_vec >= GPS_PULSE_START) & (t_vec <= GPS_PULSE_END);
    
    for f = 1:6
        mc_pos3d_m1(mc,f)  = rms_local(sqrt(sum(pos_e{f}(idx_m1,:).^2, 2)));
        mc_pos3d_m2(mc,f)  = rms_local(sqrt(sum(pos_e{f}(idx_m2,:).^2, 2)));
        mc_pos3d_deg(mc,f) = rms_local(sqrt(sum(pos_e{f}(idx_deg,:).^2, 2)));
        mc_pos3d_out(mc,f) = rms_local(sqrt(sum(pos_e{f}(idx_out,:).^2, 2)));
        mc_pos3d_pls(mc,f) = rms_local(sqrt(sum(pos_e{f}(idx_pls,:).^2, 2)));
    end
    
    mc_vb_iter_mean_vba(mc) = mean(vb_iters_vba(vb_iters_vba > 0));
    mc_vb_iter_mean_dcs(mc) = mean(vb_iters_dcs(vb_iters_dcs > 0));
    
    if mod(mc, 5) == 0 || mc == 1
        fprintf('   MC run %d/%d (%.1f%%)\n', mc, N_MC, mc/N_MC*100);
    end
end

t_mc_elapsed = toc(t_mc_start);
fprintf('   All %d MC runs completed in %.1f seconds (%.1f s/run)\n\n', ...
    N_MC, t_mc_elapsed, t_mc_elapsed/N_MC);

%% ==================== 5. Statistical Analysis ===========================
fprintf('[3/5] Computing Monte Carlo statistics...\n\n');

mean_att = squeeze(mean(mc_att, 1));   std_att = squeeze(std(mc_att, 0, 1));
mean_vel = squeeze(mean(mc_vel, 1));   std_vel = squeeze(std(mc_vel, 0, 1));
mean_pos = squeeze(mean(mc_pos, 1));   std_pos = squeeze(std(mc_pos, 0, 1));

mean_m1  = mean(mc_pos3d_m1, 1);  std_m1  = std(mc_pos3d_m1, 0, 1);
mean_m2  = mean(mc_pos3d_m2, 1);  std_m2  = std(mc_pos3d_m2, 0, 1);
mean_deg = mean(mc_pos3d_deg, 1); std_deg = std(mc_pos3d_deg, 0, 1);
mean_out = mean(mc_pos3d_out, 1); std_out = std(mc_pos3d_out, 0, 1);
mean_pls = mean(mc_pos3d_pls, 1); std_pls = std(mc_pos3d_pls, 0, 1);

fnames = {'EKF', 'UKF', 'CKF', 'VBKF-NG', 'VBAKF-NG', 'DCS'};
fprintf('======================== Monte Carlo Results (%d runs) ==========================\n', N_MC);
fprintf('  Format: mean +/- std\n');
fprintf('  Overall (>60s):     EKF          UKF          CKF        VBKF-NG     VBAKF-NG      DCS\n');
fprintf('----------------------------------------------------------------------------------------\n');

labels_att = {'Pitch (arcmin)', 'Roll  (arcmin)', 'Yaw   (arcmin)'};
labels_vel = {'VE    (m/s)   ', 'VN    (m/s)   ', 'VU    (m/s)   '};
labels_pos = {'Lat   (m)     ', 'Lon   (m)     ', 'Alt   (m)     '};

for i = 1:3
    fprintf('  %s', labels_att{i});
    for f = 1:6, fprintf(' %6.2f+/-%-5.2f', mean_att(i,f), std_att(i,f)); end
    fprintf('\n');
end
for i = 1:3
    fprintf('  %s', labels_vel{i});
    for f = 1:6, fprintf(' %6.3f+/-%-5.3f', mean_vel(i,f), std_vel(i,f)); end
    fprintf('\n');
end
for i = 1:3
    fprintf('  %s', labels_pos{i});
    for f = 1:6, fprintf(' %6.2f+/-%-5.2f', mean_pos(i,f), std_pos(i,f)); end
    fprintf('\n');
end

fprintf('----------------------------------------------------------------------------------------\n');
fprintf('  Anomaly 3D pos (m):  EKF          UKF          CKF        VBKF-NG     VBAKF-NG      DCS\n');
fprintf('  Multipath-1:   '); for f=1:6, fprintf(' %6.2f+/-%-5.2f', mean_m1(f), std_m1(f)); end; fprintf('\n');
fprintf('  Multipath-2:   '); for f=1:6, fprintf(' %6.2f+/-%-5.2f', mean_m2(f), std_m2(f)); end; fprintf('\n');
fprintf('  Degradation:   '); for f=1:6, fprintf(' %6.2f+/-%-5.2f', mean_deg(f), std_deg(f)); end; fprintf('\n');
fprintf('  GPS Outage:    '); for f=1:6, fprintf(' %6.2f+/-%-5.2f', mean_out(f), std_out(f)); end; fprintf('\n');
fprintf('  Pulse Outlier: '); for f=1:6, fprintf(' %6.2f+/-%-5.2f', mean_pls(f), std_pls(f)); end; fprintf('\n');
fprintf('========================================================================================\n');

% Count wins for VBAKF-NG-DCS (filter 6)
fprintf('\n  VBAKF-NG-DCS wins (mean < all others):\n');
n_overall_win = 0;
for i = 1:3
    if mean_att(i,6) == min(mean_att(i,:)), n_overall_win = n_overall_win + 1; end
    if mean_vel(i,6) == min(mean_vel(i,:)), n_overall_win = n_overall_win + 1; end
    if mean_pos(i,6) == min(mean_pos(i,:)), n_overall_win = n_overall_win + 1; end
end
n_anomaly_win = 0;
if mean_m1(6)  == min(mean_m1),  n_anomaly_win = n_anomaly_win + 1; end
if mean_m2(6)  == min(mean_m2),  n_anomaly_win = n_anomaly_win + 1; end
if mean_deg(6) == min(mean_deg), n_anomaly_win = n_anomaly_win + 1; end
if mean_out(6) == min(mean_out), n_anomaly_win = n_anomaly_win + 1; end
if mean_pls(6) == min(mean_pls), n_anomaly_win = n_anomaly_win + 1; end
fprintf('    Overall: %d / 9 metrics\n', n_overall_win);
fprintf('    Anomaly: %d / 5 metrics\n', n_anomaly_win);
fprintf('    Total:   %d / 14 metrics\n\n', n_overall_win + n_anomaly_win);

fprintf('  VB iterations: VBAKF-NG mean=%.1f, DCS mean=%.1f\n\n', ...
    mean(mc_vb_iter_mean_vba), mean(mc_vb_iter_mean_dcs));

%% ==================== Plot Results ======================================
fprintf('[4/5] Generating Monte Carlo comparison plots...\n');

set(0, 'DefaultAxesFontName', 'Times New Roman');
set(0, 'DefaultAxesFontSize', 11);
set(0, 'DefaultTextFontName', 'Times New Roman');
set(0, 'DefaultTextFontSize', 11);

c_filters = [0.000,0.447,0.741; 0.850,0.325,0.098; 0.466,0.674,0.188; ...
             0.494,0.184,0.556; 0.929,0.694,0.125; 0.800,0.100,0.200];

% ---- Figure 1: Bar chart - Overall RMS ----
figure('Name', 'MC Overall RMS', 'Position', [50,350,1400,800]);

subplot(3,1,1); hold on;
b = bar(mean_att, 'grouped');
for f = 1:6, set(b(f), 'FaceColor', c_filters(f,:), 'EdgeColor', 'k', 'LineWidth', 0.5); end
ngroups = 3; nbars = 6;
groupwidth = min(0.8, nbars/(nbars + 1.5));
for ib = 1:nbars
    x_eb = (1:ngroups) - groupwidth/2 + (2*ib-1) * groupwidth / (2*nbars);
    errorbar(x_eb, mean_att(:,ib), std_att(:,ib), 'k.', 'LineWidth', 1.0, 'CapSize', 3);
end
set(gca, 'XTickLabel', {'Pitch','Roll','Yaw'}, 'FontName', 'Times New Roman', 'FontSize', 11);
ylabel('RMS (arcmin)', 'FontName', 'Times New Roman', 'FontSize', 12);
title(sprintf('Attitude Error RMS (Monte Carlo %d runs)', N_MC), 'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold');
legend(fnames, 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 9);
grid on; box on;

subplot(3,1,2); hold on;
b = bar(mean_vel, 'grouped');
for f = 1:6, set(b(f), 'FaceColor', c_filters(f,:), 'EdgeColor', 'k', 'LineWidth', 0.5); end
for ib = 1:nbars
    x_eb = (1:ngroups) - groupwidth/2 + (2*ib-1) * groupwidth / (2*nbars);
    errorbar(x_eb, mean_vel(:,ib), std_vel(:,ib), 'k.', 'LineWidth', 1.0, 'CapSize', 3);
end
set(gca, 'XTickLabel', {'$v_E$','$v_N$','$v_U$'}, 'TickLabelInterpreter', 'latex', ...
    'FontName', 'Times New Roman', 'FontSize', 11);
ylabel('RMS (m/s)', 'FontName', 'Times New Roman', 'FontSize', 12);
title('Velocity Error RMS', 'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold');
legend(fnames, 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 9);
grid on; box on;

subplot(3,1,3); hold on;
b = bar(mean_pos, 'grouped');
for f = 1:6, set(b(f), 'FaceColor', c_filters(f,:), 'EdgeColor', 'k', 'LineWidth', 0.5); end
for ib = 1:nbars
    x_eb = (1:ngroups) - groupwidth/2 + (2*ib-1) * groupwidth / (2*nbars);
    errorbar(x_eb, mean_pos(:,ib), std_pos(:,ib), 'k.', 'LineWidth', 1.0, 'CapSize', 3);
end
set(gca, 'XTickLabel', {'Lat','Lon','Alt'}, 'FontName', 'Times New Roman', 'FontSize', 11);
ylabel('RMS (m)', 'FontName', 'Times New Roman', 'FontSize', 12);
title('Position Error RMS', 'FontName', 'Times New Roman', 'FontSize', 13, 'FontWeight', 'bold');
legend(fnames, 'Location', 'northeast', 'FontName', 'Times New Roman', 'FontSize', 9);
grid on; box on;

% ---- Figure 2: Box plots - Anomaly periods (5 scenarios) ----
figure('Name', 'MC Anomaly Box Plots', 'Position', [100,300,1400,700]);

subplot(2,3,1);
boxplot(mc_pos3d_m1, fnames, 'Colors', c_filters, 'Symbol', 'r+', 'Widths', 0.6);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('3D Pos RMS (m)', 'FontName', 'Times New Roman', 'FontSize', 11);
title(sprintf('Multipath-1 (%d$\\sim$%ds)', GPS_MULTI_START, GPS_MULTI_END), 'Interpreter', 'latex', 'FontSize', 12);
grid on; box on;

subplot(2,3,2);
boxplot(mc_pos3d_m2, fnames, 'Colors', c_filters, 'Symbol', 'r+', 'Widths', 0.6);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('3D Pos RMS (m)', 'FontName', 'Times New Roman', 'FontSize', 11);
title(sprintf('Multipath-2 (%d$\\sim$%ds)', GPS_MULTI2_START, GPS_MULTI2_END), 'Interpreter', 'latex', 'FontSize', 12);
grid on; box on;

subplot(2,3,3);
boxplot(mc_pos3d_deg, fnames, 'Colors', c_filters, 'Symbol', 'r+', 'Widths', 0.6);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('3D Pos RMS (m)', 'FontName', 'Times New Roman', 'FontSize', 11);
title(sprintf('Degradation (%d$\\sim$%ds)', GPS_DEGRAD_START, GPS_DEGRAD_END), 'Interpreter', 'latex', 'FontSize', 12);
grid on; box on;

subplot(2,3,4);
boxplot(mc_pos3d_out, fnames, 'Colors', c_filters, 'Symbol', 'r+', 'Widths', 0.6);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('3D Pos RMS (m)', 'FontName', 'Times New Roman', 'FontSize', 11);
title(sprintf('GPS Outage (%d$\\sim$%ds)', GPS_OUTAGE_START, GPS_OUTAGE_END), 'Interpreter', 'latex', 'FontSize', 12);
grid on; box on;

subplot(2,3,5);
boxplot(mc_pos3d_pls, fnames, 'Colors', c_filters, 'Symbol', 'r+', 'Widths', 0.6);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('3D Pos RMS (m)', 'FontName', 'Times New Roman', 'FontSize', 11);
title(sprintf('Pulse Outlier (%d$\\sim$%ds)', GPS_PULSE_START, GPS_PULSE_END), 'Interpreter', 'latex', 'FontSize', 12);
grid on; box on;

% subplot(2,3,6): DCS improvement bar
subplot(2,3,6); hold on;
anomaly_names = {'Multi-1','Multi-2','Degrad','Outage','Pulse'};
mean_vba_anom = [mean_m1(5), mean_m2(5), mean_deg(5), mean_out(5), mean_pls(5)];
mean_dcs_anom = [mean_m1(6), mean_m2(6), mean_deg(6), mean_out(6), mean_pls(6)];
improv_pct = (mean_vba_anom - mean_dcs_anom) ./ mean_vba_anom * 100;
b_imp = bar(improv_pct);
set(b_imp, 'FaceColor', c_filters(6,:), 'EdgeColor', 'k', 'LineWidth', 0.5);
set(gca, 'XTickLabel', anomaly_names, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('Improvement (%)', 'FontName', 'Times New Roman', 'FontSize', 11);
title('DCS vs VBAKF-NG Improvement', 'FontName', 'Times New Roman', 'FontSize', 12, 'FontWeight', 'bold');
yline(0, 'k-', 'LineWidth', 0.5); grid on; box on;

try sgtitle(sprintf('Anomaly Period 3D Position Error (Monte Carlo %d runs)', N_MC), ...
    'FontName', 'Times New Roman', 'FontSize', 14, 'FontWeight', 'bold'); catch; end

% ---- Figure 3: Box plots - Key overall metrics ----
figure('Name', 'MC Overall Box Plots', 'Position', [150,250,1300,500]);

subplot(1,3,1);
yaw_data = squeeze(mc_att(:,3,:));
boxplot(yaw_data, fnames, 'Colors', c_filters, 'Symbol', 'r+', 'Widths', 0.6);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('RMS (arcmin)', 'FontName', 'Times New Roman', 'FontSize', 11);
title('Yaw Error', 'FontName', 'Times New Roman', 'FontSize', 12, 'FontWeight', 'bold');
grid on; box on;

subplot(1,3,2);
ve_data = squeeze(mc_vel(:,1,:));
boxplot(ve_data, fnames, 'Colors', c_filters, 'Symbol', 'r+', 'Widths', 0.6);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('RMS (m/s)', 'FontName', 'Times New Roman', 'FontSize', 11);
title('East Velocity Error', 'FontName', 'Times New Roman', 'FontSize', 12, 'FontWeight', 'bold');
grid on; box on;

subplot(1,3,3);
lon_data = squeeze(mc_pos(:,2,:));
boxplot(lon_data, fnames, 'Colors', c_filters, 'Symbol', 'r+', 'Widths', 0.6);
set(gca, 'FontName', 'Times New Roman', 'FontSize', 10);
ylabel('RMS (m)', 'FontName', 'Times New Roman', 'FontSize', 11);
title('Longitude Error', 'FontName', 'Times New Roman', 'FontSize', 12, 'FontWeight', 'bold');
grid on; box on;

try sgtitle(sprintf('Key Metrics Distribution (Monte Carlo %d runs)', N_MC), ...
    'FontName', 'Times New Roman', 'FontSize', 14, 'FontWeight', 'bold'); catch; end

%% ==================== Auto-export Figures ================================
script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
fig_dir = fullfile(script_dir, 'paper_figures');
if ~exist(fig_dir, 'dir'), mkdir(fig_dir); end

mc_fig_names = {'fig_mc1_anomaly_boxplot', 'fig_mc2_overall_boxplot', ...
                'fig_mc3_metrics_boxplot'};
all_figs = findobj('Type', 'figure');
all_figs = sort(all_figs);
for fi = 1:min(length(all_figs), length(mc_fig_names))
    fig_path = fullfile(fig_dir, [mc_fig_names{fi}, '.png']);
    exportgraphics(all_figs(fi), fig_path, 'Resolution', 300);
    fprintf('   Saved: %s\n', fig_path);
end
fprintf('   MC figures exported to: %s\n\n', fig_dir);

%% ==================== Save Results ======================================
fprintf('[5/5] Saving Monte Carlo results...\n');

script_dir = fileparts(mfilename('fullpath'));
if isempty(script_dir), script_dir = pwd; end
save_path = fullfile(script_dir, 'results_6filter_MC.mat');
save(save_path, ...
    'N_MC', 'mc_att', 'mc_vel', 'mc_pos', ...
    'mc_pos3d_m1', 'mc_pos3d_m2', 'mc_pos3d_deg', 'mc_pos3d_out', 'mc_pos3d_pls', ...
    'mean_att', 'std_att', 'mean_vel', 'std_vel', 'mean_pos', 'std_pos', ...
    'mean_m1', 'std_m1', 'mean_m2', 'std_m2', ...
    'mean_deg', 'std_deg', 'mean_out', 'std_out', 'mean_pls', 'std_pls', ...
    'mc_vb_iter_mean_vba', 'mc_vb_iter_mean_dcs', 'filter_names', ...
    'GPS_OUTAGE_START', 'GPS_OUTAGE_END', 'GPS_MULTI_START', 'GPS_MULTI_END', ...
    'GPS_DEGRAD_START', 'GPS_DEGRAD_END', 'GPS_MULTI2_START', 'GPS_MULTI2_END', ...
    'GPS_PULSE_START', 'GPS_PULSE_END');
fprintf('   Results saved to: %s\n', save_path);
fprintf('\n============================================================\n');
fprintf('  Monte Carlo simulation complete!\n');
fprintf('  %d runs | %.1f s total | %.1f s/run\n', N_MC, t_mc_elapsed, t_mc_elapsed/N_MC);
fprintf('============================================================\n');

%% ======================== Helper: RMS function =======================
function r = rms_local(x)
    r = sqrt(mean(x.^2, 1));
end
