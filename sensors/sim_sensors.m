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

function z = sim_sensors(true_state, params)
%% Simulate Sensor Measurements with Realistic Noise
% Purpose: Generate noisy sensor measurements for EKF testing
%
% This function simulates the following sensors (three-sensor configuration):
%   1. GPS/Motion Capture: Position measurement
%   2. Angle Sensor: Cable direction (theta, phi angles)
%   3. IMU: Acceleration measurement (mandatory)
%
% Inputs:
%   true_state: struct with ground truth values
%       .p_Q: quadrotor position (3x1)
%       .v_Q: quadrotor velocity (3x1)
%       .a_Q: quadrotor acceleration (3x1)
%       .q: cable direction unit vector (3x1)
%       .T: cable tension (scalar)
%       .R: rotation matrix (3x3)
%   params: system parameters including sensor noise levels
%
% Output:
%   z: measurement vector (8x1) = [p_measured(3); theta_measured(1); phi_measured(1); a_IMU_measured(3)]

%% Extract ground truth
p_true = true_state.p_Q;
q_true = true_state.q;

%% 1. Position Sensor (GPS / Motion Capture)
% Realistic noise levels:
%   - GPS: ~0.5-5 m horizontal, ~1-10 m vertical
%   - Motion Capture (OptiTrack/Vicon): ~0.1-1 mm (very accurate)
%   - For UAV testing: assume MoCap in lab → low noise

sigma_pos = params.sigma_position;  % Standard deviation (m)
p_measured = p_true + sigma_pos * randn(3, 1);

%% 2. Angle Sensor (Cable Direction)
% Measures cable direction as angles (theta, phi)
% Sensor types:
%   - Encoder/Potentiometer: ~0.1-1 degree accuracy
%   - Vision-based: ~1-5 degree accuracy
%   - IMU on payload: ~0.5-2 degree accuracy

% Convert true cable direction to angles
% theta: polar angle [0, pi] - angle from vertical (z-axis)
% phi: azimuth angle [-pi, pi] - angle in xy-plane

theta_true = acos(q_true(3));           % Polar angle
phi_true = atan2(q_true(2), q_true(1)); % Azimuth angle

% Add noise
sigma_theta = params.sigma_cable_angle;  % Standard deviation (radians)
sigma_phi = params.sigma_cable_angle;

theta_measured = theta_true + sigma_theta * randn();
phi_measured = phi_true + sigma_phi * randn();

% Enforce physical constraints
theta_measured = max(0, min(pi, theta_measured));  % Clamp to [0, pi]

% Wrap phi to [-pi, pi]
if phi_measured > pi
    phi_measured = phi_measured - 2*pi;
elseif phi_measured < -pi
    phi_measured = phi_measured + 2*pi;
end

%% 3. IMU Sensor (Accelerometer) - MANDATORY
% Accelerometer measures specific force in body frame
% a_IMU = R^T * (a_true - g*ez) + noise + bias
% Three-sensor fusion: MoCap + Cable Angles + IMU (always enabled)

a_true = true_state.a_Q;
R_true = true_state.R;
g = params.g;

% Specific force (excludes gravity)
a_specific = a_true - g * [0; 0; -1];

% Transform to body frame
a_body = R_true' * a_specific;

% Add sensor noise and bias
sigma_imu = params.sigma_imu;
bias_imu = params.bias_imu;  % Slowly varying bias
a_measured = a_body + sigma_imu * randn(3, 1) + bias_imu;

% Assemble measurement vector (8x1)
z = [p_measured; theta_measured; phi_measured; a_measured];

%% Optional: Add outlier detection (for realistic sensor failures)
% Uncomment to simulate occasional sensor dropouts or outliers:
%
% outlier_prob = 0.01;  % 1% chance of outlier
% if rand() < outlier_prob
%     z = z + 10 * sigma_pos * randn(size(z));  % Large outlier
% end

end
