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

function [x_hat_next, P_next] = EKF_tension(x_hat, P, z, u_control, params, dt)
%% Extended Kalman Filter for Cable Tension Estimation
% Purpose: Estimate cable tension using three-sensor fusion
%
% State vector (10x1):
%   x = [p_Q(3); v_Q(3); T_cable(1); q(3)]
%       p_Q: quadrotor position
%       v_Q: quadrotor velocity
%       T_cable: cable tension (scalar)
%       q: cable direction unit vector (3D)
%
% Measurements (8x1) - Three-sensor configuration:
%   z = [p_measured(3); theta_measured(1); phi_measured(1); a_imu(3)]
%       p_measured: position from GPS/MoCap
%       theta_measured: cable polar angle from angle sensor
%       phi_measured: cable azimuth angle from angle sensor
%       a_imu: IMU acceleration measurement in body frame
%
% Inputs:
%   x_hat: state estimate (10x1)
%   P: state covariance matrix (10x10)
%   z: measurements (8x1) - MoCap + Cable Angles + IMU
%   u_control: control input struct with fields:
%       u_control.f: thrust (scalar)
%       u_control.R: rotation matrix (3x3)
%   params: system parameters
%   dt: time step
%
% Outputs:
%   x_hat_next: updated state estimate (10x1)
%   P_next: updated covariance matrix (10x10)

%% Input validation
assert(length(x_hat) == 10, 'State x_hat must be 10x1');
assert(all(size(P) == [10, 10]), 'Covariance P must be 10x10');
assert(length(z) == 8, 'Measurement z must be 8x1 (MoCap + Cable Angles + IMU)');
assert(isfield(u_control, 'f') && isscalar(u_control.f), 'u_control.f must be scalar');
assert(isfield(u_control, 'R') && all(size(u_control.R) == [3,3]), 'u_control.R must be 3x3');

%% Extract parameters
mQ = params.mQ;
g = params.g;
Q_ekf = params.Q_ekf;  % Process noise covariance (10x10)
R_ekf = params.R_ekf;  % Measurement noise covariance (8x8)

%% Extract state
p_hat = x_hat(1:3);
v_hat = x_hat(4:6);
T_hat = x_hat(7);
q_hat = x_hat(8:10);

% Normalize cable direction (enforce unit vector constraint)
q_hat = q_hat / norm(q_hat);

%% Extract control inputs
f = u_control.f;
R = u_control.R;

%% PREDICTION STEP

% Process model (nonlinear dynamics)
% p_k+1 = p_k + v_k * dt
% v_k+1 = v_k + a_k * dt
% T_k+1 = T_k (slow variation, random walk)
% q_k+1 = q_k (algebraic constraint from cable, slow variation)

% Compute acceleration from dynamics
% mQ * a = f*R*e3 - T*q + mQ*g*ez
thrust_force = f * R(:, 3);  % R*e3 = third column of R
cable_force = -T_hat * q_hat;
gravity_force = mQ * g * [0; 0; -1];
a_hat = (thrust_force + cable_force + gravity_force) / mQ;

% State prediction
p_pred = p_hat + v_hat * dt;
v_pred = v_hat + a_hat * dt;
T_pred = T_hat;  % Assume constant (random walk handled by Q)
q_pred = q_hat;  % Assume constant (updated by constraint)

x_pred = [p_pred; v_pred; T_pred; q_pred];

% Jacobian of process model: F = df/dx
% State: x = [p(3); v(3); T(1); q(3)]
%
% f(x) = [p + v*dt;
%         v + ((f*R*e3 - T*q)/mQ + g*ez)*dt;
%         T;
%         q]
%
% F = [I3,  I3*dt,  0,      0     ]
%     [0,   I3,     -q*dt/mQ, -T*I3*dt/mQ]
%     [0,   0,      1,      0     ]
%     [0,   0,      0,      I3    ]

F = eye(10);
F(1:3, 4:6) = eye(3) * dt;                  % dp/dv
F(4:6, 7) = -q_hat * dt / mQ;               % dv/dT
F(4:6, 8:10) = -T_hat * eye(3) * dt / mQ;   % dv/dq

% Covariance prediction
P_pred = F * P * F' + Q_ekf;

%% UPDATE STEP

% Measurement model (nonlinear) - Three-sensor configuration
% h(x) = [p; theta; phi; a_imu] ∈ ℝ⁸
% where:
%   theta = acos(q(3))           % Polar angle [0, pi]
%   phi = atan2(q(2), q(1))      % Azimuth angle [-pi, pi]
%   a_imu = R^T * (a_world - g*ez) = R^T * (f*R*e3 - T*q)/mQ

p_pred_meas = p_pred;
theta_pred = acos(q_pred(3));
phi_pred = atan2(q_pred(2), q_pred(1));

% IMU acceleration measurement prediction
% a_world = (thrust_force + cable_force + gravity_force) / mQ (already computed)
% a_specific = a_world - g*ez (specific force, excluding gravity)
a_specific_pred = a_hat - g * [0; 0; -1];

% Transform to body frame
a_imu_pred = R' * a_specific_pred;

% Complete measurement prediction (8x1)
z_pred = [p_pred_meas; theta_pred; phi_pred; a_imu_pred];

% Jacobian of measurement model: H = dh/dx (8x10)
% Three-sensor configuration:
%   H = [I3, 0, 0, 0              ]  3x10 (position - MoCap)
%       [0,  0, 0, d(acos(qz))/dq ]  1x10 (theta - cable angle)
%       [0,  0, 0, d(atan2)/dq    ]  1x10 (phi - cable angle)
%       [0,  0, da_imu/dT, da_imu/dq]  3x10 (IMU acceleration)

H = zeros(8, 10);

% Position measurement
H(1:3, 1:3) = eye(3);  % dp/dp = I

% Theta measurement: theta = acos(q_z)
% d(acos(q_z))/dq = [0; 0; -1/sqrt(1-q_z^2)]
q_z = q_pred(3);
if abs(q_z) < 0.999  % Avoid singularity at q_z = ±1
    dtheta_dqz = -1 / sqrt(1 - q_z^2);
else
    dtheta_dqz = -1e3;  % Large gradient near singularity
end
H(4, 8:10) = [0, 0, dtheta_dqz];

% Phi measurement: phi = atan2(q_y, q_x)
% d(atan2(q_y, q_x))/dq = [-q_y/(q_x^2 + q_y^2); q_x/(q_x^2 + q_y^2); 0]
q_x = q_pred(1);
q_y = q_pred(2);
r_xy = q_x^2 + q_y^2;
if r_xy > 1e-6  % Avoid division by zero
    dphi_dqx = -q_y / r_xy;
    dphi_dqy = q_x / r_xy;
else
    dphi_dqx = 0;
    dphi_dqy = 0;
end
H(5, 8:10) = [dphi_dqx, dphi_dqy, 0];

% IMU measurement Jacobian
% a_imu = R^T * (a_specific) = R^T * ((f*R*e3 - T*q)/mQ)
% da_imu/dT = R^T * (-q/mQ)
% da_imu/dq = R^T * (-T*I3/mQ) = -T/mQ * R^T

H(6:8, 7) = -R' * q_pred / mQ;           % da_imu/dT
H(6:8, 8:10) = -T_pred / mQ * R';        % da_imu/dq

% Innovation (measurement residual)
y = z - z_pred;

% Handle angle wrapping for phi (azimuth angle)
if y(5) > pi
    y(5) = y(5) - 2*pi;
elseif y(5) < -pi
    y(5) = y(5) + 2*pi;
end

% Innovation covariance
S = H * P_pred * H' + R_ekf;

% Kalman gain
K = P_pred * H' / S;  % P * H^T * inv(S)

% State update
x_hat_next = x_pred + K * y;

% Covariance update
P_next = (eye(10) - K * H) * P_pred;

% Enforce constraints
% 1. Tension must be non-negative
x_hat_next(7) = max(0, x_hat_next(7));

% 2. Cable direction must be unit vector
q_updated = x_hat_next(8:10);
x_hat_next(8:10) = q_updated / norm(q_updated);

end
