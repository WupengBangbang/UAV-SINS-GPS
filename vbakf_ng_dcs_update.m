function kf = vbakf_ng_dcs_update(kf, yk)
% Variational Bayesian Adaptive Kalman Filter with Normal-Gamma prior
% and Dynamic Covariance Scaling (DCS) robust kernel.
%
% Prototype: kf = vbakf_ng_dcs_update(kf, yk)
%
% This filter combines THREE adaptive mechanisms:
%   1. NIS-based adaptive Q: channel-specific scaling (pos only)
%   2. VB Normal-Gamma R estimation with ASYMMETRIC forgetting
%   3. DCS robust kernel: per-measurement outlier rejection
%
% DCS KERNEL (from Li, Cui, Mu, JGCD 2021):
%   - Weight = 1 when normalized residual^2 < theta
%     -> Preserves L2-optimal estimation in Gaussian environment
%   - Weight = 4*theta^2 / (theta + xi^2)^2 when xi^2 >= theta
%     -> Approaches zero for large deviations (rejects outliers)
%   - Only ONE tuning parameter: theta (optimal range [2.0, 4.0])
%
% INTEGRATION STRATEGY:
%   - DCS modifies effective R for Kalman gain: R_dcs(i) = R_hat(i)/psi(i)
%     Large residual -> small psi -> large R_dcs -> measurement ignored
%   - VB Gamma parameters update naturally (not DCS-modified)
%     Asymmetric forgetting handles R recovery after outliers
%   - NIS-adaptive Q operates before VB loop (unchanged)
%
% TWO-LAYER ROBUST MECHANISM:
%   Layer 1 (VB-NG):  Adapts R across time (learns changing noise level)
%   Layer 2 (DCS):    Protects against individual outlier measurements
%
% Additional kf fields (beyond vbakf_ng_update):
%   .dcs_theta    - DCS kernel tuning parameter (default 2.35)
%   .dcs_psi_min  - minimum DCS weight floor (default 1e-4)
%   .dcs_weights  - [output] DCS weights per channel (m x 1)
%
% Reference:
%   Li, Cui, Mu, "Dynamic-Covariance-Scaling-Based Robust Sigma-Point
%   Information Filtering," JGCD, Vol.44, No.9, 2021, pp.1677-1684.
%
% See also  vbakf_ng_update, vbkf_ng_update.

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation

    n = length(kf.xkk_1);   % state dimension
    m = length(yk);          % measurement dimension
    H = kf.Hk;
    
    %% === Phase 1: NIS-based adaptive Q (BEFORE VB update) ===
    % Compute NIS using PREDICTED quantities and CURRENT R estimate
    R_pre  = diag(max(kf.vb_b ./ max(kf.vb_a, 1e-6), kf.R_min));
    innov0 = yk - H * kf.xkk_1;
    S_pre  = H * kf.Pxkk_1 * H' + R_pre;
    S_pre  = (S_pre + S_pre') / 2 + 1e-15 * eye(m);   % regularization
    warnState = warning('off', 'MATLAB:nearlySingularMatrix');
    % NIS: normalized innovation squared
    nis = innov0' / S_pre * innov0;
    warning(warnState);
    
    % Update NIS sliding window
    kf.nis_win = [kf.nis_win(2:end); nis];
    nis_avg = mean(kf.nis_win);
    
    % Chi-square threshold and Q cap
    chi2_thresh = kf.chi2_thresh;
    q_cap       = kf.q_cap;
    
    % Adaptive Q scale factor with ASYMMETRIC learning rates
    q_scale_old = kf.q_scale;
    if nis_avg > chi2_thresh
        q_target = max(nis_avg / m, 1.0);
        q_target = min(q_target, q_cap);
        kf.q_scale = (1 - kf.q_alpha) * kf.q_scale + kf.q_alpha * q_target;
    else
        kf.q_scale = (1 - kf.q_alpha_down) * kf.q_scale + kf.q_alpha_down * 1.0;
    end
    kf.q_scale = max(kf.q_scale, 1.0);
    kf.q_scale = min(kf.q_scale, q_cap);
    
    % Build CHANNEL-SPECIFIC adapted Q
    kf.Qk = kf.Qk_base;
    q_idx = kf.q_idx;
    for ii = 1:length(q_idx)
        idx = q_idx(ii);
        kf.Qk(idx, idx) = kf.Qk_base(idx, idx) * kf.q_scale;
    end
    
    % Re-predict P with incremental dQ
    dQ = zeros(n);
    for ii = 1:length(q_idx)
        idx = q_idx(ii);
        dQ(idx, idx) = kf.Qk_base(idx, idx) * (kf.q_scale - q_scale_old);
    end
    kf.Pxkk_1 = kf.Pxkk_1 + dQ;
    kf.Pxkk_1 = (kf.Pxkk_1 + kf.Pxkk_1') / 2;
    
    %% === Phase 2: VB Normal-Gamma R estimation with DCS ===
    % Select forgetting mode based on NIS
    if nis_avg > chi2_thresh
        rho = kf.vb_rho_a;
        a_tilde = rho * kf.vb_a + (1 - rho) * kf.vb_a0;
        b_tilde = rho * kf.vb_b;
    else
        rho_r = kf.vb_rho_recovery;
        a_tilde = rho_r * kf.vb_a + (1 - rho_r) * kf.vb_a0;
        b_tilde = rho_r * kf.vb_b + (1 - rho_r) * kf.vb_b0;
    end
    
    a_hat = a_tilde;
    b_hat = b_tilde;
    
    x_pred = kf.xkk_1;
    P_pred = kf.Pxkk_1;
    
    % DCS parameters
    theta   = kf.dcs_theta;
    psi_min = max(kf.dcs_psi_min, 0.01);  % floor at 0.01 (max 100x R inflation)
    dcs_psi = ones(m, 1);   % final DCS weights (for diagnostics)
    
    %% VB iterations with DCS (adaptive: convergence-based early exit)
    vb_iter_used = kf.vb_N_a;
    for j = 1:kf.vb_N_a
        b_hat_prev = b_hat;
        
        % Current R estimate with minimum floor
        R_hat = diag(max(b_hat ./ max(a_hat, 1e-6), kf.R_min));
        
        % Innovation and innovation covariance (with VB-estimated R)
        innov = yk - H * x_pred;
        S = H * P_pred * H' + R_hat;
        S = (S + S') / 2 + 1e-15 * eye(m);
        
        % === DCS Kernel: compute per-channel weights ===
        S_diag = diag(S);
        xi_sq = innov.^2 ./ max(S_diag, 1e-20);  % normalized squared residuals
        
        psi = ones(m, 1);
        for i = 1:m
            if xi_sq(i) >= theta
                psi(i) = 4 * theta^2 / (theta + xi_sq(i))^2;
            end
            % When xi_sq(i) < theta: psi = 1 (L2 optimal, no modification)
        end
        psi = max(psi, psi_min);  % floor to prevent numerical singularity
        dcs_psi = psi;
        
        % === DCS-modified R: inflate by 1/psi per channel ===
        % Normal measurement (psi=1): R_dcs = R_hat (unchanged)
        % Outlier (psi->0): R_dcs -> infinity (measurement ignored)
        R_dcs = diag(diag(R_hat) ./ psi);
        
        % Standard Kalman update with DCS-modified R
        S_dcs = H * P_pred * H' + R_dcs;
        S_dcs = (S_dcs + S_dcs') / 2 + 1e-15 * eye(m);
        warnState = warning('off', 'MATLAB:nearlySingularMatrix');
        K = P_pred * H' / S_dcs;
        warning(warnState);
        
        x_hat = x_pred + K * innov;
        P_hat = (eye(n) - K * H) * P_pred;
        P_hat = (P_hat + P_hat') / 2;
        
        % Update Gamma parameters (NATURAL update, not DCS-modified)
        % VB learns the true noise level; DCS only protects state estimate
        residual = yk - H * x_hat;
        HPHT = diag(H * P_hat * H');
        
        a_hat = a_tilde + 0.5;
        b_hat = b_tilde + 0.5 * (residual.^2 + HPHT);
        
        % Convergence check (after minimum iterations)
        if j >= kf.vb_N_min
            rel_change = max(abs(b_hat - b_hat_prev) ./ max(abs(b_hat_prev), 1e-20));
            if rel_change < kf.vb_tol
                vb_iter_used = j;
                break;
            end
        end
    end
    
    %% Store results
    kf.xk   = x_hat;
    kf.Pxk  = P_hat;
    kf.Kk   = K;
    kf.vb_a = a_hat;
    kf.vb_b = b_hat;
    kf.Rk   = R_hat;         % VB-estimated R (without DCS modification)
    kf.innov = yk - H * x_pred;
    kf.Sk    = S_dcs;         % DCS-modified innovation covariance
    kf.vb_iter = vb_iter_used;
    kf.dcs_weights = dcs_psi; % DCS weights for diagnostics [m x 1]
end
