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

function state_dot = quadrotor_dynamics(state, f, tau, T_cable, q, params)
%% Quadrotor dynamics
% State: [p; v; R_vec; omega] (18x1)
%   p: position (3x1)
%   v: velocity (3x1)
%   R_vec: rotation matrix vectorized (9x1)
%   omega: angular velocity (3x1)
% Input:
%   f: total thrust
%   tau: moments (3x1)
%   T_cable: cable tension (scalar)
%   q: cable direction (3x1)
% Output:
%   state_dot: time derivative of state

% Input validation
assert(length(state) == 18, 'State must be 18x1');
assert(isscalar(f) && f >= 0, 'Thrust f must be non-negative scalar');
assert(length(tau) == 3, 'Moments tau must be 3x1');
assert(isscalar(T_cable) && T_cable >= 0, 'Tension T_cable must be non-negative scalar');
assert(length(q) == 3 && abs(norm(q) - 1) < 1e-3, 'Cable direction q must be unit 3x1 vector');

mQ = params.mQ;
g = params.g;
J = params.J;

% Extract state
p = state(1:3);
v = state(4:6);
R_vec = state(7:15);
R = reshape(R_vec, 3, 3);
omega = state(16:18);

% Translational dynamics
% mQ * a = f*R*e3 - T_cable*q + mQ*g*[0;0;-1]
% Note: q points from load to quad (upward), so cable PULLS quad down: -T*q
thrust_force = f * R(:, 3);  % R*e3 = third column of R
cable_force = -T_cable * q;  % Cable pulls quadrotor DOWN toward load
gravity_force = mQ * g * [0; 0; -1];  % Gravity points DOWN

a = (thrust_force + cable_force + gravity_force) / mQ;

% Rotational dynamics
% J * omega_dot = tau - omega x (J*omega)
omega_dot = J \ (tau - cross(omega, J * omega));

% Rotation matrix dynamics
% R_dot = R * [omega]_x
omega_skew = [0, -omega(3), omega(2);
              omega(3), 0, -omega(1);
              -omega(2), omega(1), 0];
R_dot = R * omega_skew;
R_dot_vec = R_dot(:);

% Combine derivatives
state_dot = [v; a; R_dot_vec; omega_dot];

end
