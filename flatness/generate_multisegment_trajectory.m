%% ========================================================================
%  COPYRIGHT (C) 2026 Thanh Bao TRAN. All Rights Reserved.
%
%  Author: Thanh Bao TRAN
%          M2 MARS Master Student
%          Grenoble INP, UGA, France
%  Email:  thanh-bao.tran@grenoble-inp.org
%
%  This code is the intellectual property of Thanh Bao TRAN.
%  Unauthorized copying, modification, distribution, or publication
%  of this code, in whole or in part, is strictly prohibited without
%  prior written permission from the author.
% =========================================================================

function traj = generate_multisegment_trajectory(waypoints, segment_durations, params)
%% Generate multi-segment minimum snap trajectory for payload
% Input:
%   waypoints: Nx3 matrix, mỗi row là một waypoint [x, y, z]
%   segment_durations: (N-1)x1 vector, thời gian cho mỗi segment
%   params: system parameters
% Output:
%   traj: struct with pL, vL, aL, jL, sL (snap) for all time steps
%
% Example:
%   waypoints = [0, 0, 2;    % Take-off point
%                0, 0, 2;    % Hover point (p_L_start)
%                2, 1, 2];   % Final point (p_L_end)
%   segment_durations = [2.0; 5.0];  % 2s take-off, 5s main trajectory

% Validate inputs
N_waypoints = size(waypoints, 1);
N_segments = N_waypoints - 1;
assert(length(segment_durations) == N_segments, ...
    'segment_durations must have N_waypoints-1 elements');

% Total duration and time vector
T_total = sum(segment_durations);
dt = params.dt;
t_total = 0:dt:T_total;
n_steps = length(t_total);

% Initialize trajectory arrays
traj.pL = zeros(3, n_steps);
traj.vL = zeros(3, n_steps);
traj.aL = zeros(3, n_steps);
traj.jL = zeros(3, n_steps);
traj.sL = zeros(3, n_steps);

% Generate trajectory for each segment
t_accumulated = 0;
idx_start = 1;

for seg = 1:N_segments
    % Segment parameters
    p0 = waypoints(seg, :)';      % Start point
    pf = waypoints(seg+1, :)';    % End point
    T_seg = segment_durations(seg);

    % Time indices for this segment
    t_seg_end = t_accumulated + T_seg;
    idx_end = find(t_total <= t_seg_end, 1, 'last');
    if isempty(idx_end)
        idx_end = n_steps;
    end

    % Local time vector for this segment
    t_local = t_total(idx_start:idx_end) - t_accumulated;
    n_local = length(t_local);

    fprintf('  Segment %d: [%.2f, %.2f, %.2f] -> [%.2f, %.2f, %.2f], T=%.2fs, %d steps\n', ...
        seg, p0(1), p0(2), p0(3), pf(1), pf(2), pf(3), T_seg, n_local);

    % Generate minimum snap trajectory for each axis
    for axis = 1:3
        % Boundary conditions: p, v, a, j = 0 at t=0 and t=T
        % 8 conditions -> 8 coefficients (7th order polynomial)

        % Setup constraint matrix A (8x8)
        A = zeros(8, 8);
        b = zeros(8, 1);

        % At t=0: p(0)=p0, v(0)=0, a(0)=0, j(0)=0
        A(1, :) = [1, 0, 0, 0, 0, 0, 0, 0];
        b(1) = p0(axis);

        A(2, :) = [0, 1, 0, 0, 0, 0, 0, 0];
        b(2) = 0;

        A(3, :) = [0, 0, 2, 0, 0, 0, 0, 0];
        b(3) = 0;

        A(4, :) = [0, 0, 0, 6, 0, 0, 0, 0];
        b(4) = 0;

        % At t=T: p(T)=pf, v(T)=0, a(T)=0, j(T)=0
        T_powers = [1, T_seg, T_seg^2, T_seg^3, T_seg^4, T_seg^5, T_seg^6, T_seg^7];
        A(5, :) = T_powers;
        b(5) = pf(axis);

        A(6, :) = [0, 1, 2*T_seg, 3*T_seg^2, 4*T_seg^3, 5*T_seg^4, 6*T_seg^5, 7*T_seg^6];
        b(6) = 0;

        A(7, :) = [0, 0, 2, 6*T_seg, 12*T_seg^2, 20*T_seg^3, 30*T_seg^4, 42*T_seg^5];
        b(7) = 0;

        A(8, :) = [0, 0, 0, 6, 24*T_seg, 60*T_seg^2, 120*T_seg^3, 210*T_seg^4];
        b(8) = 0;

        % Solve for coefficients
        coeffs = A \ b;

        % Evaluate polynomial and derivatives
        for k = 1:n_local
            t_k = t_local(k);

            % Polynomial: p(t) = c0 + c1*t + c2*t^2 + ... + c7*t^7
            t_powers = [1; t_k; t_k^2; t_k^3; t_k^4; t_k^5; t_k^6; t_k^7];
            traj.pL(axis, idx_start + k - 1) = coeffs' * t_powers;

            % Velocity: v(t) = c1 + 2*c2*t + 3*c3*t^2 + ...
            if t_k == 0 && k == 1
                v_powers = [0; 1; 0; 0; 0; 0; 0; 0];
            else
                v_powers = [0; 1; 2*t_k; 3*t_k^2; 4*t_k^3; 5*t_k^4; 6*t_k^5; 7*t_k^6];
            end
            traj.vL(axis, idx_start + k - 1) = coeffs' * v_powers;

            % Acceleration: a(t) = 2*c2 + 6*c3*t + ...
            a_powers = [0; 0; 2; 6*t_k; 12*t_k^2; 20*t_k^3; 30*t_k^4; 42*t_k^5];
            traj.aL(axis, idx_start + k - 1) = coeffs' * a_powers;

            % Jerk: j(t) = 6*c3 + 24*c4*t + ...
            j_powers = [0; 0; 0; 6; 24*t_k; 60*t_k^2; 120*t_k^3; 210*t_k^4];
            traj.jL(axis, idx_start + k - 1) = coeffs' * j_powers;

            % Snap: s(t) = 24*c4 + 120*c5*t + ...
            s_powers = [0; 0; 0; 0; 24; 120*t_k; 360*t_k^2; 840*t_k^3];
            traj.sL(axis, idx_start + k - 1) = coeffs' * s_powers;
        end
    end

    % Update for next segment
    t_accumulated = t_seg_end;
    idx_start = idx_end + 1;
end

fprintf('Multi-segment trajectory generation complete: %d waypoints, %d time steps\n', ...
    N_waypoints, n_steps);

end
