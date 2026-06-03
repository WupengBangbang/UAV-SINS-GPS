function kf = vbakf_ng_update(kf, yk)
% Variational Bayesian Adaptive Kalman Filter with Normal-Gamma prior
% (VBAKF-NG). Extends VBKF-NG with NIS-based adaptive Q scaling.
%
% Prototype: kf = vbakf_ng_update(kf, yk)
%
% Algorithm:
%   1. NIS-based adaptive Q: channel-specific scaling (pos only)
%   2. VB Normal-Gamma R estimation with ASYMMETRIC forgetting:
%      - Anomaly mode (high NIS): standard rho -> track changing noise
%      - Recovery mode (low NIS): faster rho_recovery + b pull-back
%        -> accelerate R return to nominal after anomaly ends
%   3. Channel-specific Q scaling: only indices kf.q_idx get scaled,
%      protecting attitude (1:3) and bias (10:15) channels
%
% CHANNEL-SPECIFIC Q SCALING:
%   - Attitude channels (1:3): NEVER scaled (protects pitch/roll/yaw)
%   - Position channels (7:9): scaled when anomaly detected
%   - Bias channels (10:15):   NEVER scaled (random constant model)
%
% ASYMMETRIC LEARNING RATES (both Q and R):
%  Q adaptation:
%   - q_alpha (slower): used when scaling UP during anomaly
%   - q_alpha_down (faster): used when decaying BACK to nominal
%  R adaptation:
%   - vb_rho_a (standard): forgetting factor during anomaly (e.g. 0.94)
%   - vb_rho_recovery (faster): forgetting during recovery (e.g. 0.85)
%   - b pull-back toward vb_b0 in recovery mode for faster R convergence
%
% Additional kf fields (beyond vbkf_ng_update):
%   .Qk_base     - base process noise covariance (15 x 15)
%   .q_scale     - current Q scale factor (scalar, >= 1.0)
%   .q_alpha     - Q scale-up learning rate (e.g. 0.35)
%   .q_alpha_down - Q decay learning rate (e.g. 0.65, faster)
%   .q_idx       - indices to scale in Q (e.g. 7:9 for pos only)
%   .nis_win     - NIS sliding window (vector)
%   .nis_winlen  - NIS window length (e.g. 5)
%   .R_min       - minimum R diagonal (m x 1), prevents near-singular S
%   .vb_rho_recovery - faster forgetting factor for R recovery mode
%   .vb_b0       - nominal b = a0 .* diag(R0), target for b pull-back
%   .vb_N_min    - minimum VB iterations before convergence check (e.g. 3)
%   .vb_tol      - relative convergence tolerance (e.g. 1e-4)
%   .vb_iter     - [output] actual VB iterations used in this step
%
% See also  vbkf_ng_update, kfupdate.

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
    
    % Chi-square threshold and Q cap (from kf parameters)
    chi2_thresh = kf.chi2_thresh;       % e.g. 16.27 for chi2inv(0.999, 3)
    q_cap       = kf.q_cap;             % e.g. 15.0
    
    % Adaptive Q scale factor with ASYMMETRIC learning rates
    q_scale_old = kf.q_scale;
    if nis_avg > chi2_thresh
        % Anomaly detected: increase Q scale (slower alpha)
        q_target = max(nis_avg / m, 1.0);      % target scale from NIS
        q_target = min(q_target, q_cap);        % cap maximum scale
        kf.q_scale = (1 - kf.q_alpha) * kf.q_scale + kf.q_alpha * q_target;
    else
        % Normal operation: decay back to 1.0 (FASTER alpha_down)
        kf.q_scale = (1 - kf.q_alpha_down) * kf.q_scale + kf.q_alpha_down * 1.0;
    end
    kf.q_scale = max(kf.q_scale, 1.0);  % never below 1
    kf.q_scale = min(kf.q_scale, q_cap); % never above q_cap
    
    % Build CHANNEL-SPECIFIC adapted Q
    kf.Qk = kf.Qk_base;               % start from base
    q_idx = kf.q_idx;                  % indices to scale (default: 4:9)
    for ii = 1:length(q_idx)
        idx = q_idx(ii);
        kf.Qk(idx, idx) = kf.Qk_base(idx, idx) * kf.q_scale;
    end
    
    % Re-predict P with incremental dQ for scaled channels
    % P_{k|k-1} was computed with old Q, correct it:
    dQ = zeros(n);
    for ii = 1:length(q_idx)
        idx = q_idx(ii);
        dQ(idx, idx) = kf.Qk_base(idx, idx) * (kf.q_scale - q_scale_old);
    end
    kf.Pxkk_1 = kf.Pxkk_1 + dQ;
    kf.Pxkk_1 = (kf.Pxkk_1 + kf.Pxkk_1') / 2;
    
    %% === Phase 2: VB Normal-Gamma R estimation (ASYMMETRIC forgetting) ===
    % Select forgetting mode based on NIS:
    %   - Anomaly (high NIS): standard rho, data-driven b (track noise)
    %   - Recovery (low NIS):  faster rho_recovery + b pull-back to nominal
    if nis_avg > chi2_thresh
        % Anomaly mode: standard forgetting, let R track elevated noise
        rho = kf.vb_rho_a;
        a_tilde = rho * kf.vb_a + (1 - rho) * kf.vb_a0;
        b_tilde = rho * kf.vb_b;                        % no pull-back
    else
        % Recovery / normal mode: faster forgetting toward nominal R
        rho_r = kf.vb_rho_recovery;
        a_tilde = rho_r * kf.vb_a + (1 - rho_r) * kf.vb_a0;
        b_tilde = rho_r * kf.vb_b + (1 - rho_r) * kf.vb_b0;  % pull b -> b0
    end
    
    a_hat = a_tilde;
    b_hat = b_tilde;
    
    x_pred = kf.xkk_1;
    P_pred = kf.Pxkk_1;
    
    %% VB iterations (adaptive: convergence-based early exit)
    vb_iter_used = kf.vb_N_a;  % default: max iterations
    for j = 1:kf.vb_N_a
        b_hat_prev = b_hat;    % save for convergence check
        
        % Current R estimate with minimum floor
        R_hat = diag(max(b_hat ./ max(a_hat, 1e-6), kf.R_min));
        
        % Standard Kalman update with regularized S
        S = H * P_pred * H' + R_hat;
        S = (S + S') / 2 + 1e-15 * eye(m);     % regularization
        warnState = warning('off', 'MATLAB:nearlySingularMatrix');
        K = P_pred * H' / S;
        warning(warnState);
        
        innov = yk - H * x_pred;
        x_hat = x_pred + K * innov;
        P_hat = (eye(n) - K * H) * P_pred;
        P_hat = (P_hat + P_hat') / 2;
        
        % Update Gamma parameters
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
    kf.Rk   = R_hat;
    kf.innov = yk - H * x_pred;
    kf.Sk    = S;
    kf.vb_iter = vb_iter_used;   % actual VB iterations used
end
