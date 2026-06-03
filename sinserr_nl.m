function x_new = sinserr_nl(x, para)
% Nonlinear 15-state SINS error propagation with second-order terms.
% Uses discrete Phi matrix for linear part, adds nonlinear velocity correction.
%
% Prototype: x_new = sinserr_nl(x, para)
% Inputs: x    - 15x1 error state [phi(3); dvn(3); dpos(3); eb(3); db(3)]
%         para - struct with fields:
%           Phi - 15x15 discrete state transition matrix (from kffk)
%           nts - navigation time step (s)
%           fn  - 3x1 specific force in n-frame (Cnb * fb)
% Output: x_new - 15x1 propagated error state
%
% The velocity error includes a second-order attitude-coupling term:
%   delta_f^n = [phi x]*f^n  +  0.5*[phi x]^2*f^n
% EKF captures only the first-order [phi x]*f^n via Phi.
% This function adds 0.5*phi x (phi x f^n) so that UKF/CKF sigma/cubature
% points explore the nonlinear manifold.
%
% See also  kffk, ukf_tu_nl, ckf.

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation

    % --- Linear part (identical to EKF): Phi * x ---
    x_new = para.Phi * x;
    
    % --- Second-order velocity correction ---
    % 0.5 * phi x (phi x f^n) * nts
    phi = x(1:3);
    fn  = para.fn;
    phi_cross_fn = cross(phi, fn);
    x_new(4:6) = x_new(4:6) + 0.5 * cross(phi, phi_cross_fn) * para.nts;
end
