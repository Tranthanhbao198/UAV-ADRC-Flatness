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

function traj = complex_trajectories(traj_type, params)
%% Generate complex trajectories for payload
% Input:
%   traj_type: 'circle', 'up_down_up', 'figure8'
%   params: system parameters
% Output:
%   traj: struct with pL, vL, aL, jL, sL (snap) for all time steps
%
% Example:
%   params = system_parameters();
%   traj = complex_trajectories('circle', params);

switch lower(traj_type)
    case 'circle'
        traj = circle_trajectory(params);
    case 'up_down_up'
        traj = up_down_up_trajectory(params);
    case 'figure8'
        traj = figure8_trajectory(params);
    otherwise
        error('Unknown trajectory type: %s. Choose: circle, up_down_up, figure8', traj_type);
end

end

%% Circle Trajectory (horizontal plane)
function traj = circle_trajectory(params)
% Circular path in XY plane at constant height
% Center: [x0, y0, z0]
% Radius: R
% Period: T

% Parameters
center = [0; 0; 2];       % Center position (m)
R = 2.0;                   % Radius (m)
T_total = params.T_traj;   % Total duration (s)
n_loops = 1;               % Number of complete circles

dt = params.dt;
t = params.t_sim;
n_steps = params.n_steps;

% Angular frequency
omega = 2*pi*n_loops / T_total;  % rad/s

% Initialize trajectory arrays
traj.pL = zeros(3, n_steps);
traj.vL = zeros(3, n_steps);
traj.aL = zeros(3, n_steps);
traj.jL = zeros(3, n_steps);
traj.sL = zeros(3, n_steps);

for i = 1:n_steps
    theta = omega * t(i);

    % Position: circular path
    traj.pL(:, i) = center + [R * cos(theta);
                               R * sin(theta);
                               0];

    % Velocity: dp/dt
    traj.vL(:, i) = [-R * omega * sin(theta);
                      R * omega * cos(theta);
                      0];

    % Acceleration: d²p/dt²
    traj.aL(:, i) = [-R * omega^2 * cos(theta);
                     -R * omega^2 * sin(theta);
                      0];

    % Jerk: d³p/dt³
    traj.jL(:, i) = [R * omega^3 * sin(theta);
                     -R * omega^3 * cos(theta);
                      0];

    % Snap: d⁴p/dt⁴
    traj.sL(:, i) = [R * omega^4 * cos(theta);
                     R * omega^4 * sin(theta);
                     0];
end

fprintf('Circle trajectory: R=%.2fm, Period=%.2fs, Loops=%d\n', R, T_total, n_loops);
fprintf('  Max velocity: %.2f m/s\n', R * omega);
fprintf('  Max acceleration: %.2f m/s²\n', R * omega^2);

end

%% Up-Down-Up Trajectory (vertical sinusoidal)
function traj = up_down_up_trajectory(params)
% Smooth up-down-up motion using cosine
% Start at z_min, go up to z_max, return to z_min

% Parameters
p_start = [0; 0; 1];       % Start position (m)
p_end = [3; 2; 1];         % End position (m)
z_amplitude = 2.0;         % Vertical amplitude (m)
n_cycles = 1;              % Number of up-down cycles

dt = params.dt;
t = params.t_sim;
n_steps = params.n_steps;
T_total = params.T_traj;

% Initialize trajectory arrays
traj.pL = zeros(3, n_steps);
traj.vL = zeros(3, n_steps);
traj.aL = zeros(3, n_steps);
traj.jL = zeros(3, n_steps);
traj.sL = zeros(3, n_steps);

% Linear interpolation for x, y
% Sinusoidal for z
omega_z = 2*pi*n_cycles / T_total;

for i = 1:n_steps
    s = t(i) / T_total;  % Normalized time [0, 1]

    % X, Y: linear interpolation
    x = p_start(1) + s * (p_end(1) - p_start(1));
    y = p_start(2) + s * (p_end(2) - p_start(2));

    % Z: base + sinusoidal (starts and ends at same height)
    z_base = p_start(3) + s * (p_end(3) - p_start(3));
    z_osc = -z_amplitude * cos(omega_z * t(i));  % Starts at -A, goes to +A, back to -A
    z = z_base + z_osc;

    traj.pL(:, i) = [x; y; z];

    % Velocity
    vx = (p_end(1) - p_start(1)) / T_total;
    vy = (p_end(2) - p_start(2)) / T_total;
    vz_base = (p_end(3) - p_start(3)) / T_total;
    vz_osc = z_amplitude * omega_z * sin(omega_z * t(i));

    traj.vL(:, i) = [vx; vy; vz_base + vz_osc];

    % Acceleration
    az = z_amplitude * omega_z^2 * cos(omega_z * t(i));
    traj.aL(:, i) = [0; 0; az];

    % Jerk
    jz = -z_amplitude * omega_z^3 * sin(omega_z * t(i));
    traj.jL(:, i) = [0; 0; jz];

    % Snap
    sz = -z_amplitude * omega_z^4 * cos(omega_z * t(i));
    traj.sL(:, i) = [0; 0; sz];
end

fprintf('Up-Down-Up trajectory: Amplitude=%.2fm, Cycles=%d\n', z_amplitude, n_cycles);
fprintf('  Start: [%.2f, %.2f, %.2f]\n', p_start(1), p_start(2), p_start(3));
fprintf('  End: [%.2f, %.2f, %.2f]\n', p_end(1), p_end(2), p_end(3));
fprintf('  Max vertical velocity: %.2f m/s\n', z_amplitude * omega_z);

end

%% Figure-8 Trajectory (Lissajous curve)
function traj = figure8_trajectory(params)
% Figure-8 pattern (Lissajous curve with 2:1 frequency ratio)
% x(t) = A * sin(ωt)
% y(t) = B * sin(2ωt)
% z(t) = constant or slight variation

% Parameters
center = [0; 0; 2];        % Center position (m)
A = 2.0;                   % X amplitude (m)
B = 1.0;                   % Y amplitude (m)
z_variation = 0.5;         % Z variation amplitude (m)
T_total = params.T_traj;   % Total duration (s)
n_loops = 1;               % Number of complete figure-8s

dt = params.dt;
t = params.t_sim;
n_steps = params.n_steps;

% Angular frequency
omega = 2*pi*n_loops / T_total;  % rad/s

% Initialize trajectory arrays
traj.pL = zeros(3, n_steps);
traj.vL = zeros(3, n_steps);
traj.aL = zeros(3, n_steps);
traj.jL = zeros(3, n_steps);
traj.sL = zeros(3, n_steps);

for i = 1:n_steps
    theta = omega * t(i);

    % Position: Figure-8 (Lissajous 2:1)
    x = A * sin(theta);
    y = B * sin(2*theta);
    z = z_variation * sin(theta);  % Slight vertical variation

    traj.pL(:, i) = center + [x; y; z];

    % Velocity: dp/dt
    vx = A * omega * cos(theta);
    vy = B * 2*omega * cos(2*theta);
    vz = z_variation * omega * cos(theta);

    traj.vL(:, i) = [vx; vy; vz];

    % Acceleration: d²p/dt²
    ax = -A * omega^2 * sin(theta);
    ay = -B * 4*omega^2 * sin(2*theta);
    az = -z_variation * omega^2 * sin(theta);

    traj.aL(:, i) = [ax; ay; az];

    % Jerk: d³p/dt³
    jx = -A * omega^3 * cos(theta);
    jy = -B * 8*omega^3 * cos(2*theta);
    jz = -z_variation * omega^3 * cos(theta);

    traj.jL(:, i) = [jx; jy; jz];

    % Snap: d⁴p/dt⁴
    sx = A * omega^4 * sin(theta);
    sy = B * 16*omega^4 * sin(2*theta);
    sz = z_variation * omega^4 * sin(theta);

    traj.sL(:, i) = [sx; sy; sz];
end

fprintf('Figure-8 trajectory: A=%.2fm, B=%.2fm, Period=%.2fs\n', A, B, T_total);
fprintf('  Max X velocity: %.2f m/s\n', A * omega);
fprintf('  Max Y velocity: %.2f m/s\n', B * 2*omega);
fprintf('  Max acceleration: %.2f m/s²\n', max(B * 4*omega^2, A * omega^2));

end
