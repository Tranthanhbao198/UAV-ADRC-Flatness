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

function [f, R_des] = compute_thrust_attitude(u_des, psi_des, params)
%% Convert desired acceleration to thrust and attitude
% Input:
%   u_des: desired acceleration vector (3x1) in inertial frame
%   psi_des: desired yaw angle (scalar)
%   params: system parameters
% Output:
%   f: thrust magnitude (scalar)
%   R_des: desired rotation matrix (3x3)

% Input validation
assert(length(u_des) == 3, 'Desired acceleration u_des must be 3x1');
assert(isscalar(psi_des), 'Desired yaw psi_des must be scalar');

mQ = params.mQ;

% Desired force vector
F_des = mQ * u_des;

% Thrust magnitude (before saturation)
f = norm(F_des);

% Check if thrust is too small
if f < 1e-6
    warning('Thrust too small, using default attitude');
    R_des = eye(3);
    f = params.f_min;
    return;
end

% Saturate thrust
f = max(params.f_min, min(params.f_max, f));

% Update F_des direction for saturated thrust
if norm(F_des) > 0
    F_des = F_des / norm(F_des) * f;
end

% Body z-axis (thrust direction)
b3_des = F_des / f;

% Construct rotation matrix with desired yaw
% Intermediate vector in xy-plane
c = [cos(psi_des); sin(psi_des); 0];

% Body y-axis (perpendicular to b3 and c)
b2_temp = cross(b3_des, c);
b2_norm = norm(b2_temp);

if b2_norm < 1e-6
    % Singularity: b3 parallel to c
    % Use alternative construction
    if abs(b3_des(3)) > 0.99
        % Nearly vertical
        b2_des = [0; 1; 0];
    else
        b2_des = cross(b3_des, [0; 0; 1]);
        b2_des = b2_des / norm(b2_des);
    end
else
    b2_des = b2_temp / b2_norm;
end

% Body x-axis (complete right-hand frame)
b1_des = cross(b2_des, b3_des);

% Rotation matrix
R_des = [b1_des, b2_des, b3_des];

end
