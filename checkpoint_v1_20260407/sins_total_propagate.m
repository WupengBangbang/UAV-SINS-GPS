function x_new = sins_total_propagate(x, para)
% Total-state SINS mechanization propagation for UKF/CKF.
% Propagates the FULL navigation state through nonlinear SINS equations.
%
% State vector (15x1):
%   x = [pitch; roll; yaw;          % attitude (rad)
%        vE; vN; vU;                 % velocity (m/s)
%        pN_m; pE_m; alt_m;         % local position (ALL in meters!)
%        ebx; eby; ebz;             % gyro bias (rad/s)
%        dbx; dby; dbz]             % accel bias (m/s^2)
%
%   pN_m = North offset from reference point (meters)
%   pE_m = East offset from reference point (meters)
%   alt_m = altitude (meters, absolute)
%
% Input:
%   x    - 15x1 total state vector
%   para - structure with fields:
%          .wm   - accumulated gyro angular increment (3x1, rad)
%          .vm   - accumulated accel velocity increment (3x1, m/s)
%          .nts  - time step duration (s)
%          .lat0 - reference latitude (rad) for Earth param computation
%
% Output:
%   x_new - 15x1 propagated state vector
%
% NOTE: Position states use LOCAL METERS to avoid ill-conditioned P matrix.
%       lat/lon in radians cause P diagonal to span 15+ orders of magnitude,
%       leading to Cholesky failure. Local meters keeps all states well-scaled.
%
% Uses PSINS toolbox conventions (ENU frame).

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation

    %% Extract states
    att = x(1:3);       % [pitch; roll; yaw] in radians
    vn  = x(4:6);       % [vE; vN; vU] in m/s
    pN  = x(7);         % North position offset (meters)
    pE  = x(8);         % East position offset (meters)
    alt = x(9);         % altitude (meters)
    eb  = x(10:12);     % gyro bias (rad/s)
    db  = x(13:15);     % accel bias (m/s^2)

    wm   = para.wm;
    vm   = para.vm;
    nts  = para.nts;
    lat0 = para.lat0;

    %% Earth parameters (WGS-84)
    Re  = 6378137.0;
    f   = 1/298.257223563;
    e2  = 2*f - f^2;
    wie = 7.2921151467e-5;

    % Current geodetic latitude from local North offset
    lat = lat0 + pN / Re;
    h   = alt;

    sl = sin(lat); cl = cos(lat); tl = sl / cl;

    sq  = 1 - e2*sl^2;
    RMh = Re*(1-e2)/sq^1.5 + h;
    RNh = Re/sqrt(sq) + h;

    %% Compensate IMU measurements for bias
    wm_comp = wm - eb * nts;
    vm_comp = vm - db * nts;

    %% 1. Attitude update (quaternion method)
    Cnb = a2mat(att);

    wie_n = [0; wie*cl; wie*sl];
    wen_n = [-vn(2)/RMh; vn(1)/RNh; vn(1)*tl/RNh];
    win_n = wie_n + wen_n;

    phi_b  = wm_comp;
    zeta_n = win_n * nts;

    qnb = a2qua(att);

    % Body rotation quaternion
    phi_norm = norm(phi_b);
    if phi_norm > 1e-20
        qb = [cos(phi_norm/2); phi_b/phi_norm * sin(phi_norm/2)];
    else
        qb = [1; 0; 0; 0];
    end

    % n-frame counter-rotation quaternion
    zeta_norm = norm(zeta_n);
    if zeta_norm > 1e-20
        qn_conj = [cos(zeta_norm/2); -zeta_n/zeta_norm * sin(zeta_norm/2)];
    else
        qn_conj = [1; 0; 0; 0];
    end

    qnb_new = qmul(qmul(qn_conj, qnb), qb);
    qnb_new = qnb_new / norm(qnb_new);
    att_new = q2att(qnb_new);

    %% 2. Velocity update
    half_zeta = zeta_n * 0.5;
    hz_norm = norm(half_zeta);
    if hz_norm > 1e-20
        qhz_conj = [cos(hz_norm/2); -half_zeta/hz_norm * sin(hz_norm/2)];
    else
        qhz_conj = [1; 0; 0; 0];
    end
    q_mid = qmul(qhz_conj, qnb);
    q_mid = q_mid / norm(q_mid);
    Cnb_mid = q2mat(q_mid);

    fn = Cnb_mid * (vm_comp / nts);  % specific force in n-frame (m/s^2)

    % Gravity
    ge = 9.7803267714;
    g = ge * (1 + 5.27094e-3*sl^2 + 2.32718e-5*sl^4) - 3.086e-6*h;
    gn = [0; 0; -g];  % ENU: gravity points down

    % Coriolis
    omega_ien = 2*wie_n + wen_n;
    a_cor = cross(omega_ien, vn);

    vn_new = vn + (fn - a_cor + gn) * nts;

    %% 3. Position update (LOCAL METERS - simple, well-conditioned!)
    vn_avg = (vn + vn_new) / 2;

    pN_new  = pN  + vn_avg(2) * nts;   % North += vN * dt
    pE_new  = pE  + vn_avg(1) * nts;   % East  += vE * dt
    alt_new = alt + vn_avg(3) * nts;    % Alt   += vU * dt

    %% 4. Bias states (random constant, no change)
    eb_new = eb;
    db_new = db;

    %% Assemble output
    x_new = [att_new; vn_new; pN_new; pE_new; alt_new; eb_new; db_new];
end

%% ===== Local quaternion multiplication =====
function q = qmul(q1, q2)
    a = q1(1); b = q1(2); c = q1(3); d = q1(4);
    e = q2(1); f = q2(2); g = q2(3); h = q2(4);
    q = [a*e - b*f - c*g - d*h;
         a*f + b*e + c*h - d*g;
         a*g - b*h + c*e + d*f;
         a*h + b*g - c*f + d*e];
end
