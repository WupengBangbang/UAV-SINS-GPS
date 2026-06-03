function trj = UAV_trj_gen(ts)
% UAV trajectory generation for fixed-wing medium UAV reconnaissance mission.
% Generates a realistic UAV flight trajectory including:
%   takeoff climb -> cruise -> patrol (S-turn + orbit) -> return cruise -> descent
%
% Prototype: trj = UAV_trj_gen(ts)
% Input:  ts - IMU sampling interval (s), default 0.01 (100Hz)
% Output: trj - trajectory structure (same as PSINS trjsimu output)
%              trj.imu = [wm(3), vm(3), t]  - IMU data
%              trj.avp = [att(3), vn(3), pos(3), t] - reference AVP
%
% Flight profile (total ~600s):
%   Phase 1: Takeoff & climb (0-80s)
%   Phase 2: Cruise at 60m/s heading North (80-180s)
%   Phase 3: S-turn patrol maneuver (180-360s)
%   Phase 4: 360-degree orbit surveillance (360-480s)
%   Phase 5: Return cruise (480-540s)
%   Phase 6: Decelerate & level approach (540-600s)
%
% See also  trjsegment, trjsimu.

% Copyright(c) 2026, UAV INS/GPS Integrated Navigation Simulation
    if nargin < 1, ts = 0.01; end
    
    %% Initial conditions: heading North, 60 m/s, altitude 300m
    % Location: Xi'an area (34.25N, 108.92E)
    att0 = [0; 0; 0] * pi/180;          % [pitch; roll; yaw] rad, heading North
    vn0  = [0; 60; 0];                   % [vE; vN; vU] m/s, 60m/s heading North
    pos0 = [34.25; 108.92; 300] .* [pi/180; pi/180; 1];  % [lat; lon; alt]
    avp0 = [att0; vn0; pos0];
    
    %% Build trajectory segments
    initvel = 60;  % initial velocity magnitude (m/s)
    seg = trjsegment([], 'init', initvel);  % initialize with empty []
    
    % Phase 1: Climb (~80s)
    seg = trjsegment(seg, 'climb', 5, 2, 0, 30);      % climb: 5s pitch-up at 2deg/s, 30s level, 5s pitch-down
    seg = trjsegment(seg, 'uniform', 40);               % level flight stabilize
    
    % Phase 2: Cruise heading North (100s)
    seg = trjsegment(seg, 'uniform', 100);
    
    % Phase 3: S-turn patrol maneuver
    seg = trjsegment(seg, 'coturnright', 45, 4, 0, 3);  % coordinated right turn 45s at 4deg/s
    seg = trjsegment(seg, 'uniform', 20);                % straight segment
    seg = trjsegment(seg, 'coturnleft', 45, 4, 0, 3);   % coordinated left turn 45s at 4deg/s
    seg = trjsegment(seg, 'uniform', 20);                % straight segment
    
    % Phase 4: 360-degree orbit (surveillance circle)
    seg = trjsegment(seg, 'coturnleft', 90, 4, 0, 3);   % full 360deg orbit at 4deg/s = 90s
    seg = trjsegment(seg, 'uniform', 30);                % stabilize
    
    % Phase 5: Accelerate, cruise back
    seg = trjsegment(seg, 'accelerate', 10, 0, 1);       % accelerate 1m/s^2 for 10s
    seg = trjsegment(seg, 'uniform', 40);                 % cruise
    
    % Phase 6: Decelerate & level approach
    seg = trjsegment(seg, 'deaccelerate', 10, 0, 1);     % decelerate back
    seg = trjsegment(seg, 'uniform', 30);                 % final approach
    
    %% Generate trajectory
    trj = trjsimu(avp0, seg.wat, ts);
    
    fprintf('UAV trajectory generated: %.1f seconds, %d IMU samples\n', ...
        trj.imu(end,7), size(trj.imu,1));
    fprintf('  Start position: lat=%.4f deg, lon=%.4f deg, alt=%.1f m\n', ...
        pos0(1)*180/pi, pos0(2)*180/pi, pos0(3));
end
