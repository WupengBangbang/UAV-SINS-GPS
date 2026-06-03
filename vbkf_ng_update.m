function kf = vbkf_ng_update(kf, yk)
% Variational Bayesian Kalman Filter with Normal-Gamma prior (VBKF-NG).
% Measurement update with online R estimation via VB iterations.
%
% Prototype: kf = vbkf_ng_update(kf, yk)
%
% Models measurement noise precision per channel as:
%   r_i ~ Gamma(a_i, b_i)
%   R = diag(b ./ a)    (expected noise variance = b_i / a_i)
%
% VB iteration (j = 1, ..., N_VB):
%   1. R_hat = diag(b_hat ./ a_hat)
%   2. Standard KF update with R_hat
%   3. Update Gamma parameters:
%        a_hat_i = a_tilde_i + 0.5
%        b_hat_i = b_tilde_i + 0.5*(innov_i^2 + [H*P*H']_ii)
%
% Forgetting mechanism (time-varying noise tracking):
%   a_tilde = rho * a_{k-1} + (1-rho) * a0
%   b_tilde = rho * b_{k-1}
%
% Required kf fields:
%   .xkk_1, .Pxkk_1       - predicted state/covariance (from time update)
%   .Hk                    - measurement matrix (m x n)
%   .vb_a, .vb_b           - Gamma parameters (m x 1)
%   .vb_a0                 - initial Gamma shape (m x 1, prior)
%   .vb_rho                - forgetting factor (scalar, e.g. 0.95)
%   .vb_N                  - number of VB iterations (e.g. 5)
%
% Output:
%   kf - updated filter with .xk, .Pxk, .vb_a, .vb_b, .Rk
%
% Reference:
%   Sarkka & Nummenmaa, "Recursive Noise Adaptive Kalman Filtering by
%   Variational Bayesian Approximations," IEEE TAC, 2009.
%   Huang et al., "A Novel Adaptive Kalman Filter with Inaccurate Process
%   and Measurement Noise Covariance Matrices," IEEE TAES, 2018.
%
% See also  vbakf_ng_update, kfupdate.

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation

    n = length(kf.xkk_1);   % state dimension
    m = length(yk);          % measurement dimension
    H = kf.Hk;
    
    %% Propagate Gamma prior with forgetting
    rho = kf.vb_rho;
    a_tilde = rho * kf.vb_a + (1 - rho) * kf.vb_a0;
    b_tilde = rho * kf.vb_b;
    
    %% Initialize VB parameters
    a_hat = a_tilde;
    b_hat = b_tilde;
    
    % Store prediction
    x_pred = kf.xkk_1;
    P_pred = kf.Pxkk_1;
    
    %% VB iterations
    for j = 1:kf.vb_N
        % Step 1: Current R estimate from Gamma parameters
        R_hat = diag(b_hat ./ a_hat);
        
        % Step 2: Standard Kalman update with R_hat
        S = H * P_pred * H' + R_hat;        % innovation covariance
        S = (S + S') / 2 + 1e-15 * eye(m);  % ensure symmetry + regularization
        warnState = warning('off', 'MATLAB:nearlySingularMatrix');
        K = P_pred * H' / S;                 % Kalman gain
        warning(warnState);
        
        innov = yk - H * x_pred;             % innovation
        x_hat = x_pred + K * innov;          % state update
        P_hat = (eye(n) - K * H) * P_pred;   % covariance update
        P_hat = (P_hat + P_hat') / 2;        % ensure symmetry
        
        % Step 3: Update Gamma parameters
        % Residual w.r.t. updated state
        residual = yk - H * x_hat;
        HPHT = diag(H * P_hat * H');         % diagonal of H*P*H'
        
        a_hat = a_tilde + 0.5;
        b_hat = b_tilde + 0.5 * (residual.^2 + HPHT);
    end
    
    %% Store results
    kf.xk  = x_hat;
    kf.Pxk = P_hat;
    kf.Kk  = K;
    kf.vb_a = a_hat;
    kf.vb_b = b_hat;
    kf.Rk  = R_hat;                   % store adapted R for diagnostics
    kf.innov = yk - H * x_pred;       % store innovation (pre-update)
    kf.Sk   = S;                       % store innovation covariance
end
