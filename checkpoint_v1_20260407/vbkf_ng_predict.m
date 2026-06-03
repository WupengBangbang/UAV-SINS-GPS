function kf = vbkf_ng_predict(kf, fx, px)
% VBKF-NG / VBAKF-NG time update for total-state SINS/GPS navigation.
% Propagates state through full nonlinear SINS mechanization,
% then uses numerical Jacobian for covariance prediction.
%
% Combines nonlinear state propagation (like UKF/CKF) with
% Jacobian-based covariance prediction (like EKF).
%
% State vector (15x1):
%   x = [pitch; roll; yaw; vE; vN; vU; pN_m; pE_m; alt_m;
%        ebx; eby; ebz; dbx; dby; dbz]
%
% Inputs:
%   kf - filter structure with .xk, .Pxk, .Qk, .n
%   fx - function handle: x_new = fx(x, px)
%   px - parameter structure passed to fx
%
% Output:
%   kf - updated with .xkk_1, .Pxkk_1, .xk, .Pxk
%
% Reference: Hu et al., Acta Automatica Sinica, 2025, 51(2): 427-444.
% See also  sins_total_propagate, ukf_tu_total, ckf_tu_total.

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation

    n = kf.n;
    x = kf.xk;

    %% 1. State prediction through nonlinear SINS mechanization
    x_pred = feval(fx, x, px);

    %% 2. Numerical Jacobian F = df/dx via central differences
    eps_j = 1e-7;
    F = zeros(n, n);
    for j = 1:n
        x_p = x;  x_p(j) = x_p(j) + eps_j;
        x_m = x;  x_m(j) = x_m(j) - eps_j;
        f_p = feval(fx, x_p, px);
        f_m = feval(fx, x_m, px);
        df = f_p - f_m;
        % Wrap attitude angle differences
        df(1:3) = mod(df(1:3) + pi, 2*pi) - pi;
        F(:, j) = df / (2 * eps_j);
    end

    %% 3. Covariance prediction: P_{k|k-1} = F * P * F' + Q
    P_pred = F * kf.Pxk * F' + kf.Qk;
    P_pred = (P_pred + P_pred') / 2;

    % Ensure positive semi-definiteness
    min_eig = min(eig(P_pred));
    if min_eig < 0
        P_pred = P_pred + (-min_eig + 1e-10) * eye(n);
    end

    %% 4. Store results
    kf.xkk_1 = x_pred;
    kf.Pxkk_1 = P_pred;
    kf.xk = x_pred;
    kf.Pxk = P_pred;
end
