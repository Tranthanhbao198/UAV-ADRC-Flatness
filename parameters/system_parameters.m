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

function params = system_parameters()
%% System Parameters for UAV-Payload Control with ADRC

%% Physical Parameters
% Quadrotor
params.mQ = 0.0785;              % kg - quadrotor mass
params.g = 9.81;                 % m/s^2 - gravity
params.J = diag([0.001, 0.001, 0.002]);  % kg*m^2 - inertia matrix

% Payload
params.mL = 0.0155*3;               % kg - payload mass (nominal)
% IMPORTANT: Assign mL_true immediately to avoid Coder issues
params.mL_true = 0.0155*3;          % kg - true mass (for simulation) - same as mL
params.l_cable = 1.0;            

%% Trajectory Parameters
% 'point_to_point' - Simple minimum snap trajectory
% 'circle' - Circular path in horizontal plane
% 'up_down_up' - Vertical sinusoidal motion
% 'figure8' - Figure-8 pattern (Lissajous curve)
% 'multisegment' - Multi-waypoint trajectory with take-off

params.trajectory_type = 'figure8';  % Main trajectory for reporting

params.p_L_start = [0; 0; 2];    % m - start position (for point_to_point)
params.p_L_end = [2; 1; 2];      % m - end position (for point_to_point)

% Multi-segment trajectory configuration (only if trajectory_type = 'multisegment')
params.use_multisegment = false;  % Deprecated, use trajectory_type instead

% IMPORTANT FOR CODER: Use hardcoded values, not params.field references!
params.waypoints = [
    0,    0,   0;    % Take-off from ground
    0,    0,   2;    % First waypoint (same as p_L_start)
    2,    1,   2     % Final destination (same as p_L_end)
];

% Segment durations (N_waypoints - 1 elements)
params.segment_durations = [3; 9];  % 3s take-off, 9s main trajectory

params.T_traj = 12;             % s - trajectory duration (for single segment, deprecated)
params.dt = 0.001;               % s - time step

%% Controller Gains
% Position control (outer loop)
params.omega_n = 2;              % rad/s - natural frequency (optimal)
params.zeta = 1;                 % damping ratio
params.Kp = params.omega_n^2 * eye(3);     % position gain
params.Kv = 2*params.zeta*params.omega_n * eye(3);  % velocity gain

% ESO bandwidth - tuned for disturbance tracking
% Rule: omega_o >= 3 * disturbance_bandwidth để bám tốt
% Tuned: omega_o=15 improves all trajectories (less noise amplification)
params.omega_o = 15;             % rad/s - observer bandwidth (OPTIMAL) 
params.beta1 = 3*params.omega_o * eye(3);
params.beta2 = 3*params.omega_o^2 * eye(3);
params.beta3 = params.omega_o^3 * eye(3);

% Attitude control (inner loop)
params.omega_n_R = 15;           % rad/s - attitude natural frequency
params.zeta_R = 0.7;
params.KR = params.J * params.omega_n_R^2;
params.Komega = params.J * 2*params.zeta_R*params.omega_n_R;

%% Simulation Parameters
% Calculate total trajectory duration
if params.use_multisegment
    params.T_total = sum(params.segment_durations);
else
    params.T_total = params.T_traj;
end

params.t_sim = 0:params.dt:params.T_total;  % time vector
params.n_steps = length(params.t_sim);

% Integration parameters
params.ortho_interval = 50;      % Re-orthogonalize rotation matrix every N steps
params.progress_interval = 500;  % Print progress every N steps

% Random external disturbance (for ADRC validation)
params.disturbance_magnitude = 0.15;  % N - random force magnitude (~ 20% of weight)
params.disturbance_bandwidth = 5;    % rad/s - disturbance filter bandwidth (makes d smooth)

%% Control Saturation Limits
% Hover thrust ≈ (mQ + mL) * g ≈ 1.3 N
params.f_max = 5.0;              % N - maximum thrust (generous limit for testing)
params.f_min = 0.0;              % N - minimum thrust
params.tau_max = 0.1;            % N*m - maximum moment magnitude per axis

%% Trajectory Validation
params.singularity_threshold = 1e-6;  % Minimum A_norm for flatness map

%% Control Parameters
params.psi_des = 0.0;            % rad - desired yaw angle (constant)

%% Initial Conditions
% Quadrotor position depends on trajectory mode
if params.use_multisegment
    % Multi-segment: khởi tạo tại waypoint đầu tiên (take-off point)
    p_L_init = params.waypoints(1, :)';
    params.p_Q0 = p_L_init + [0; 0; params.l_cable];
else
    % Point-to-point: khởi tạo tại p_L_start (logic cũ, giữ nguyên)
    params.p_Q0 = params.p_L_start + [0; 0; params.l_cable];
end

params.v_Q0 = [0; 0; 0];         % stationary
params.R0 = eye(3);              % level attitude
params.omega0 = [0; 0; 0];       % no rotation

% ESO initial conditions
params.xi_hat0 = [params.p_Q0; params.v_Q0; 0; 0; 0];  % [pos; vel; d_unknown]

%% EKF Parameters (for tension estimation)
% State vector (10D): [p(3), v(3), T(1), q(3)]
% Measurement vector (5D): [p(3), theta(1), phi(1)]

% Sensor noise levels (standard deviations) - DEFINE FIRST
params.sigma_position = 0.03;        % m - MoCap position noise (3 cm)
params.sigma_cable_angle = 0.5*pi/180;  % rad - Cable angle sensor noise (0.5 deg)

% IMU parameters (accelerometer) - MANDATORY SENSOR
% Three-sensor configuration: MoCap/GPS + Cable Angles + IMU (always enabled)
params.sigma_imu = 0.2;              % m/s^2 - IMU accelerometer noise (consumer grade)
params.bias_imu = [0.01; -0.02; 0.015];  % m/s^2 - IMU bias (slowly varying)

% Process noise covariance matrix Q (10x10)
% Optimized values after tuning
params.Q_ekf = diag([0.0001, 0.0001, 0.0001, ...  % position process noise (m^2)
                     0.001, 0.001, 0.001, ...      % velocity process noise (m^2/s^2)
                     0.005, ...                     % tension process noise (N^2) - TUNED (was 0.01)
                     0.0001, 0.0001, 0.0001]);     % cable direction process noise

% Measurement noise covariance matrix R (8x8)
% Three-sensor measurement: z = [p(3), theta(1), phi(1), a_imu(3)] ∈ ℝ⁸
% MoCap/GPS + Cable Angles + IMU Accelerometer
params.R_ekf = diag([params.sigma_position^2, params.sigma_position^2, params.sigma_position^2, ...  % position measurement noise - MoCap
                     params.sigma_cable_angle^2, ...        % theta angle noise
                     params.sigma_cable_angle^2, ...        % phi angle noise
                     params.sigma_imu^2, params.sigma_imu^2, params.sigma_imu^2]);  % IMU accel noise (8x8)

% EKF initial covariance (reduced since we initialize from flatness)
params.P0_ekf = diag([0.001, 0.001, 0.001, ...  % initial position uncertainty (m^2) - small, we know initial pos well
                      0.01, 0.01, 0.01, ...      % initial velocity uncertainty (m^2/s^2)
                      0.1, ...                   % initial tension uncertainty (N^2) - reduced from 1.0
                      0.001, 0.001, 0.001]);     % initial cable direction uncertainty - we know from flatness

end
