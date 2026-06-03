function kf = ckf(kf, yk)
% Cubature Kalman Filter (CKF) for nonlinear system.
% Based on the 3rd-degree spherical-radial cubature rule.
%
% Prototype: kf = ckf(kf, yk)
% Inputs: kf - filter structure array, containing fields:
%           kf.xk    - state vector (n x 1)
%           kf.Pxk   - state covariance (n x n)
%           kf.Qk    - process noise covariance (n x n)
%           kf.Rk    - measurement noise covariance (m x m)
%           kf.fx    - handle to nonlinear state function (optional)
%           kf.px    - parameters for fx (optional)
%           kf.hx    - handle to nonlinear measurement function (optional)
%           kf.py    - parameters for hx (optional)
%           kf.Phikk_1 - state transition matrix (if linear)
%           kf.Hk    - measurement matrix (if linear)
%         yk - measurement vector (m x 1)
% Output: kf - updated filter structure array
%
% The CKF uses 2n cubature points (n = state dimension):
%   xi_i = sqrt(n) * [e_i], i = 1,...,n  (positive unit vectors)
%   xi_{n+i} = -sqrt(n) * [e_i]          (negative unit vectors)
%   Weight: W_i = 1/(2n) for all i
%
% Reference: I. Arasaratnam and S. Haykin, "Cubature Kalman Filters,"
%            IEEE Trans. Automatic Control, vol.54, no.6, 2009.
%
% See also  ekf, ukf, kfupdate.

% Copyright(c) 2026, UAV INS/GPS Simulation Example
% Compatible with PSINS toolbox interface

    n = length(kf.xk);  % state dimension
    ncp = 2 * n;         % number of cubature points
    W = 1 / ncp;         % equal weight for all cubature points
    sqrtn = sqrt(n);     % sqrt(n) scaling factor

    %% ====== Time Update (Prediction) ======
    if isfield(kf, 'fx')  % nonlinear state propagation using cubature rule
        % Cholesky decomposition of Pxk
        try
            Sxk = chol(kf.Pxk)';  % lower triangular
        catch
            kf.Pxk = (kf.Pxk + kf.Pxk') / 2 + 1e-10 * eye(n);
            Sxk = chol(kf.Pxk)';
        end
        
        % Generate cubature points
        Xi = zeros(n, ncp);
        for i = 1:n
            Xi(:, i)   = kf.xk + sqrtn * Sxk(:, i);
            Xi(:, n+i) = kf.xk - sqrtn * Sxk(:, i);
        end
        
        % Propagate cubature points through state function
        Xi_star = zeros(n, ncp);
        for i = 1:ncp
            Xi_star(:, i) = feval(kf.fx, Xi(:, i), kf.px);
        end
        
        % Compute predicted state mean
        kf.xkk_1 = zeros(n, 1);
        for i = 1:ncp
            kf.xkk_1 = kf.xkk_1 + W * Xi_star(:, i);
        end
        
        % Compute predicted state covariance
        kf.Pxkk_1 = zeros(n);
        for i = 1:ncp
            dx = Xi_star(:, i) - kf.xkk_1;
            kf.Pxkk_1 = kf.Pxkk_1 + W * (dx * dx');
        end
        kf.Pxkk_1 = kf.Pxkk_1 + kf.Qk;
        kf.Pxkk_1 = (kf.Pxkk_1 + kf.Pxkk_1') / 2;  % ensure symmetry
    else  % linear state propagation
        kf.xkk_1 = kf.Phikk_1 * kf.xk;
        kf.Pxkk_1 = kf.Phikk_1 * kf.Pxk * kf.Phikk_1' + kf.Qk;
    end
    
    if nargin < 2  % time updating only
        kf.xk = kf.xkk_1;
        kf.Pxk = kf.Pxkk_1;
        return;
    end
    
    %% ====== Measurement Update ======
    if isfield(kf, 'hx')  % nonlinear measurement function
        % Cholesky decomposition of Pxkk_1
        try
            Skk_1 = chol(kf.Pxkk_1)';
        catch
            kf.Pxkk_1 = (kf.Pxkk_1 + kf.Pxkk_1') / 2 + 1e-10 * eye(n);
            Skk_1 = chol(kf.Pxkk_1)';
        end
        
        % Generate new cubature points from predicted distribution
        Xii = zeros(n, ncp);
        for i = 1:n
            Xii(:, i)   = kf.xkk_1 + sqrtn * Skk_1(:, i);
            Xii(:, n+i) = kf.xkk_1 - sqrtn * Skk_1(:, i);
        end
        
        % Propagate through measurement function
        m = length(yk);
        Yi = zeros(m, ncp);
        for i = 1:ncp
            Yi(:, i) = feval(kf.hx, Xii(:, i), kf.py);
        end
        
        % Predicted measurement mean
        kf.ykk_1 = zeros(m, 1);
        for i = 1:ncp
            kf.ykk_1 = kf.ykk_1 + W * Yi(:, i);
        end
        
        % Innovation covariance and cross-covariance
        kf.Pykk_1 = zeros(m);
        kf.Pxykk_1 = zeros(n, m);
        for i = 1:ncp
            dy = Yi(:, i) - kf.ykk_1;
            dx = Xii(:, i) - kf.xkk_1;
            kf.Pykk_1  = kf.Pykk_1  + W * (dy * dy');
            kf.Pxykk_1 = kf.Pxykk_1 + W * (dx * dy');
        end
        kf.Pykk_1 = kf.Pykk_1 + kf.Rk;
    else  % linear measurement
        kf.ykk_1 = kf.Hk * kf.xkk_1;
        kf.Pxykk_1 = kf.Pxkk_1 * kf.Hk';
        kf.Pykk_1  = kf.Hk * kf.Pxykk_1 + kf.Rk;
    end
    
    %% ====== Kalman Gain and State Update ======
    kf.Kk = kf.Pxykk_1 / kf.Pykk_1;  % Kk = Pxy * inv(Pyy)
    kf.xk = kf.xkk_1 + kf.Kk * (yk - kf.ykk_1);
    kf.Pxk = kf.Pxkk_1 - kf.Kk * kf.Pykk_1 * kf.Kk';
    kf.Pxk = (kf.Pxk + kf.Pxk') / 2;  % ensure symmetry
end
