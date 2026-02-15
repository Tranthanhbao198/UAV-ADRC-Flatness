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

function xi_hat_next = ESO(xi_hat, y_measured, u, a_known, params, dt)
%% Linear Extended State Observer (LESO)
% State: xi_hat = [p_hat; v_hat; d_hat] (9x1)
% Measurement: y = p_measured (3x1)
% Input: u (control acceleration), a_known (feedforward)

% Input validation
assert(length(xi_hat) == 9, 'ESO state xi_hat must be 9x1');
assert(length(y_measured) == 3, 'Measurement y_measured must be 3x1');
assert(length(u) == 3, 'Control input u must be 3x1');
assert(length(a_known) == 3, 'Known acceleration a_known must be 3x1');
assert(isscalar(dt) && dt > 0, 'Time step dt must be positive scalar');

% Extract states
p_hat = xi_hat(1:3);
v_hat = xi_hat(4:6);
d_hat = xi_hat(7:9);

% Measurement error
e_y = y_measured - p_hat;

% ESO gains
beta1 = params.beta1;
beta2 = params.beta2;
beta3 = params.beta3;

% ESO dynamics (continuous time)
p_hat_dot = v_hat + beta1 * e_y;
v_hat_dot = u + a_known + d_hat + beta2 * e_y;
d_hat_dot = beta3 * e_y;

% Euler integration (forward)
p_hat_next = p_hat + p_hat_dot * dt;
v_hat_next = v_hat + v_hat_dot * dt;
d_hat_next = d_hat + d_hat_dot * dt;

% Combine
xi_hat_next = [p_hat_next; v_hat_next; d_hat_next];

end
