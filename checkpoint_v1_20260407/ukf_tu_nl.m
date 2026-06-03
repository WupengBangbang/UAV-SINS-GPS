function kf = ukf_tu_nl(kf, fx, px)
% UKF time update with nonlinear sigma point propagation.
% Uses Julier-Uhlmann parameters: alpha=1, beta=0, kappa=3-n.
%
% Prototype: kf = ukf_tu_nl(kf, fx, px)
% Inputs: kf - filter structure (requires kf.xk, kf.Pxk, kf.Qk)
%         fx - handle to nonlinear state function: x_new = fx(x, px)
%         px - parameters passed to fx
% Output: kf - updated filter structure (kf.xk, kf.Pxk predicted)
%
% Note: For n=15, uses alpha=1, kappa=3-n=-12, giving lambda=-12, 
%   gamma=sqrt(3). This yields 31 sigma points with weights:
%   W0_m = -4, W0_c = -4, Wi = 1/6 (i=1..30)
%
% See also  sinserr_nl, ckf, ekf.

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation
    n = length(kf.xk);
    
    % UKF parameters (Julier-Uhlmann)
    kappa = 3 - n;  alpha = 1;  beta = 0;
    lambda = alpha^2 * (n + kappa) - n;
    gamma = sqrt(n + lambda);
    
    % Weights
    Wm0 = lambda / (n + lambda);
    Wc0 = Wm0 + (1 - alpha^2 + beta);
    Wi  = 1 / (2 * (n + lambda));
    
    % Cholesky decomposition for sigma point generation
    try
        Sxk = gamma * chol(kf.Pxk, 'lower');
    catch
        kf.Pxk = (kf.Pxk + kf.Pxk') / 2 + 1e-10 * eye(n);
        Sxk = gamma * chol(kf.Pxk, 'lower');
    end
    
    % Generate 2n+1 sigma points
    nsp = 2*n + 1;
    Xsp = zeros(n, nsp);
    Xsp(:,1) = kf.xk;
    for j = 1:n
        Xsp(:,1+j)   = kf.xk + Sxk(:,j);
        Xsp(:,1+n+j) = kf.xk - Sxk(:,j);
    end
    
    % Propagate through nonlinear function
    Ysp = zeros(n, nsp);
    for j = 1:nsp
        Ysp(:,j) = feval(fx, Xsp(:,j), px);
    end
    
    % Weighted mean
    kf.xkk_1 = Wm0 * Ysp(:,1);
    for j = 2:nsp
        kf.xkk_1 = kf.xkk_1 + Wi * Ysp(:,j);
    end
    
    % Weighted covariance
    dy = Ysp(:,1) - kf.xkk_1;
    Pkk1 = Wc0 * (dy * dy');
    for j = 2:nsp
        dy = Ysp(:,j) - kf.xkk_1;
        Pkk1 = Pkk1 + Wi * (dy * dy');
    end
    kf.Pxkk_1 = Pkk1 + kf.Qk;
    kf.Pxkk_1 = (kf.Pxkk_1 + kf.Pxkk_1') / 2;
    
    % Save to state
    kf.xk = kf.xkk_1;
    kf.Pxk = kf.Pxkk_1;
end
