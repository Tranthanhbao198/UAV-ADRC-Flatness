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

function u_des = position_controller(xi_hat, p_ref, v_ref, a_ref, a_known, params)
%% ADRC Position Controller (Outer Loop)
% Input:
%   xi_hat: ESO state estimate [p_hat; v_hat; d_hat]
%   p_ref, v_ref, a_ref: reference from flatness
%   a_known: feedforward known acceleration
%   params: controller gains
% Output:
%   u_des: desired acceleration (3x1)

% Input validation
assert(length(xi_hat) == 9, 'ESO state xi_hat must be 9x1');
assert(length(p_ref) == 3, 'Reference position p_ref must be 3x1');
assert(length(v_ref) == 3, 'Reference velocity v_ref must be 3x1');
assert(length(a_ref) == 3, 'Reference acceleration a_ref must be 3x1');
assert(length(a_known) == 3, 'Known acceleration a_known must be 3x1');

% Extract estimated states
p_hat = xi_hat(1:3);
v_hat = xi_hat(4:6);
d_hat = xi_hat(7:9);

% Tracking errors (using estimated states)
e_p = p_hat - p_ref;
e_v = v_hat - v_ref;

% Control gains
Kp = params.Kp;
Kv = params.Kv;

% Control law
u_des = a_ref - a_known - Kp * e_p - Kv * e_v - d_hat;

end
