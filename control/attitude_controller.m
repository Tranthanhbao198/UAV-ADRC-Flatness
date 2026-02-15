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

function tau = attitude_controller(R, omega, R_des, params)
%% Attitude Controller on SO(3)
% Input:
%   R: current rotation matrix (3x3)
%   omega: current angular velocity in body frame (3x1)
%   R_des: desired rotation matrix (3x3)
%   params: controller gains
% Output:
%   tau: control moments (3x1)

% Input validation
assert(all(size(R) == [3, 3]), 'Current rotation R must be 3x3');
assert(norm(R'*R - eye(3), 'fro') < 0.1, 'Current rotation R must be approximately orthogonal');
assert(length(omega) == 3, 'Angular velocity omega must be 3x1');
assert(all(size(R_des) == [3, 3]), 'Desired rotation R_des must be 3x3');
assert(norm(R_des'*R_des - eye(3), 'fro') < 0.1, 'Desired rotation R_des must be approximately orthogonal');

% Rotation error matrix
E_R = R_des' * R;

% Attitude error vector (vee map)
% e_R = 0.5 * vee(E_R - E_R')
e_R = 0.5 * [E_R(3,2) - E_R(2,3);
             E_R(1,3) - E_R(3,1);
             E_R(2,1) - E_R(1,2)];

% Angular velocity error (assume omega_des = 0)
e_omega = omega;

% Control gains
KR = params.KR;
Komega = params.Komega;
J = params.J;

% Control law
tau = -KR * e_R - Komega * e_omega + cross(omega, J * omega);

% Saturate moments per axis
tau_max = params.tau_max;
tau = max(-tau_max, min(tau_max, tau));

end
