function kf = ckf_tu_total(kf, fx, px)
% CKF time update for total-state SINS/GPS navigation.
% Propagates cubature points through full nonlinear SINS mechanization.
% Includes angle wrapping for attitude states (indices 1:3).
%
% Prototype: kf = ckf_tu_total(kf, fx, px)
% Inputs:
%   kf - filter structure with fields:
%        .xk   - total state (15x1): [att(3); vn(3); pos(3); eb(3); db(3)]
%        .Pxk  - state covariance (15x15)
%        .Qk   - process noise covariance (15x15)
%        .n    - state dimension (15)
%   fx - function handle for state propagation: x_new = fx(x, px)
%   px - parameter structure passed to fx
%
% Output:
%   kf - updated filter with .xkk_1, .Pxkk_1 set
%
% CKF uses 2n cubature points with equal weights W = 1/(2n).
%
% Reference: Arasaratnam & Haykin, IEEE TAC, 2009.
% See also  ukf_tu_total, sins_total_propagate.

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation

    n = kf.n;
    ncp = 2 * n;           % number of cubature points
    W = 1 / ncp;           % equal weight
    sqrtn = sqrt(n);       % scaling factor

    att_idx = 1:3;         % attitude angle indices

    %% Robust Cholesky decomposition with eigenvalue floor
    P = kf.Pxk;
    P = (P + P') / 2;
    try
        Sxk = chol(P)';
    catch
        % Eigenvalue repair
        [V, D] = eig(P);
        d = real(diag(D));
        eps_floor = max(d) * 1e-10;
        if eps_floor < 1e-20, eps_floor = 1e-20; end
        d(d < eps_floor) = eps_floor;
        P = V * diag(d) * V';
        P = (P + P') / 2;
        Sxk = chol(P)';
    end

    %% Generate cubature points
    Xi = zeros(n, ncp);
    for i = 1:n
        Xi(:, i)   = kf.xk + sqrtn * Sxk(:, i);
        Xi(:, n+i) = kf.xk - sqrtn * Sxk(:, i);
    end

    %% Propagate cubature points through nonlinear function
    Xi_star = zeros(n, ncp);
    for i = 1:ncp
        Xi_star(:, i) = feval(fx, Xi(:, i), px);
    end

    %% Compute weighted mean with circular mean for attitude angles
    xm = zeros(n, 1);
    for i = 1:ncp
        xm = xm + W * Xi_star(:, i);
    end

    % Circular mean for attitude angles
    sin_sum = zeros(3, 1);
    cos_sum = zeros(3, 1);
    for i = 1:ncp
        sin_sum = sin_sum + W * sin(Xi_star(att_idx, i));
        cos_sum = cos_sum + W * cos(Xi_star(att_idx, i));
    end
    xm(att_idx) = atan2(sin_sum, cos_sum);

    kf.xkk_1 = xm;

    %% Compute predicted covariance with angle wrapping
    kf.Pxkk_1 = zeros(n);
    for i = 1:ncp
        dx = Xi_star(:, i) - kf.xkk_1;
        % Wrap attitude angle differences to [-pi, pi]
        dx(att_idx) = angle_wrap(dx(att_idx));
        kf.Pxkk_1 = kf.Pxkk_1 + W * (dx * dx');
    end
    kf.Pxkk_1 = kf.Pxkk_1 + kf.Qk;

    % Ensure symmetry
    kf.Pxkk_1 = (kf.Pxkk_1 + kf.Pxkk_1') / 2;

    % Store propagated cubature points for measurement update reuse
    kf.Xi_star = Xi_star;
    kf.W = W;

    % Update current state/covariance
    kf.xk = kf.xkk_1;
    kf.Pxk = kf.Pxkk_1;
end

function a = angle_wrap(a)
% Wrap angles to [-pi, pi]
    a = mod(a + pi, 2*pi) - pi;
end
