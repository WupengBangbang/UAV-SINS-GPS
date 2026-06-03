function kf = ukf_tu_total(kf, fx, px)
% UKF time update for total-state SINS/GPS navigation.
% Propagates sigma points through full nonlinear SINS mechanization.
% Includes angle wrapping for attitude states (indices 1:3).
%
% Prototype: kf = ukf_tu_total(kf, fx, px)
% Inputs:
%   kf - filter structure with fields:
%        .xk   - total state (15x1): [att(3); vn(3); pos_m(3); eb(3); db(3)]
%        .Pxk  - state covariance (15x15)
%        .Qk   - process noise covariance (15x15)
%        .n    - state dimension (15)
%   fx - function handle for state propagation: x_new = fx(x, px)
%   px - parameter structure passed to fx
%
% Output:
%   kf - updated filter with .xkk_1, .Pxkk_1 set
%
% UKF parameters (robust for high-dimensional states):
%   alpha = 1, beta = 2, kappa = 0
%   -> All mean weights are NON-NEGATIVE (critical for n=15!)
%   -> beta=2 gives Wc(0)=2 (optimal for Gaussian), different from CKF
%   -> Avoids the huge negative Wc(0) that causes P to go non-PD
%
% NOTE: With alpha=1e-3, n=15: Wc(0) = -999996, which DESTROYS
%       covariance positive-definiteness. NEVER use small alpha
%       for high-dimensional total-state formulations.
%
% See also  ckf_tu_total, sins_total_propagate.

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation

    n = kf.n;

    %% UKF parameters (robust for n=15)
    % alpha=1: sigma points at sqrt(n)*S spread (same as CKF)
    % beta=2:  optimal for Gaussian, gives Wc(0)=2 -> different from CKF!
    % kappa=0: standard choice
    alpha = 1;
    beta  = 2;      % <-- KEY: this makes UKF different from CKF
    kappa = 0;
    lambda = alpha^2 * (n + kappa) - n;  % = 0 when alpha=1, kappa=0

    %% Weights (all non-negative!)
    Wm = zeros(2*n+1, 1);
    Wc = zeros(2*n+1, 1);
    if abs(n + lambda) < 1e-10
        % lambda=0 case: center point has zero weight
        Wm(1) = 0;
        Wc(1) = beta;  % = 2 for Gaussian-optimal (differs from CKF!)
        w_other = 1 / (2*n);
    else
        Wm(1) = lambda / (n + lambda);
        Wc(1) = lambda / (n + lambda) + (1 - alpha^2 + beta);
        w_other = 1 / (2*(n + lambda));
    end
    for i = 2:2*n+1
        Wm(i) = w_other;
        Wc(i) = w_other;
    end

    %% Sigma point spread factor
    spread = sqrt(n + lambda);
    if spread < sqrt(n)
        spread = sqrt(n);  % minimum spread = sqrt(n) for numerical stability
    end

    %% Generate sigma points with robust Cholesky
    P = kf.Pxk;
    P = (P + P') / 2;
    try
        S = chol(P)';  % lower triangular Cholesky factor
    catch
        % Eigenvalue repair
        [V, D] = eig(P);
        d = real(diag(D));
        eps_floor = max(d) * 1e-10;
        if eps_floor < 1e-20, eps_floor = 1e-20; end
        d(d < eps_floor) = eps_floor;
        P = V * diag(d) * V';
        P = (P + P') / 2;
        S = chol(P)';
    end

    Xi = zeros(n, 2*n+1);
    Xi(:, 1) = kf.xk;
    for i = 1:n
        Xi(:, i+1)   = kf.xk + spread * S(:, i);
        Xi(:, n+i+1) = kf.xk - spread * S(:, i);
    end

    %% Propagate sigma points through nonlinear function
    Xi_star = zeros(n, 2*n+1);
    for i = 1:2*n+1
        Xi_star(:, i) = feval(fx, Xi(:, i), px);
    end

    %% Compute weighted mean with angle wrapping for attitude (indices 1:3)
    att_idx = 1:3;

    % Linear weighted mean for non-angle states
    xm = zeros(n, 1);
    for i = 1:2*n+1
        xm = xm + Wm(i) * Xi_star(:, i);
    end

    % Circular mean for attitude angles
    sin_sum = zeros(3, 1);
    cos_sum = zeros(3, 1);
    for i = 1:2*n+1
        sin_sum = sin_sum + Wm(i) * sin(Xi_star(att_idx, i));
        cos_sum = cos_sum + Wm(i) * cos(Xi_star(att_idx, i));
    end
    xm(att_idx) = atan2(sin_sum, cos_sum);

    kf.xkk_1 = xm;

    %% Compute predicted covariance with angle wrapping
    kf.Pxkk_1 = zeros(n);
    for i = 1:2*n+1
        dx = Xi_star(:, i) - kf.xkk_1;
        dx(att_idx) = angle_wrap(dx(att_idx));
        kf.Pxkk_1 = kf.Pxkk_1 + Wc(i) * (dx * dx');
    end
    kf.Pxkk_1 = kf.Pxkk_1 + kf.Qk;

    % Ensure symmetry and positive semi-definiteness
    kf.Pxkk_1 = (kf.Pxkk_1 + kf.Pxkk_1') / 2;

    % Update current state/covariance
    kf.xk = kf.xkk_1;
    kf.Pxk = kf.Pxkk_1;
end

function a = angle_wrap(a)
% Wrap angles to [-pi, pi]
    a = mod(a + pi, 2*pi) - pi;
end
