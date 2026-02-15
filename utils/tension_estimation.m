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

function T_hat = tension_estimation(d_hat, q_nom, params)
%% Estimate cable tension from ESO disturbance estimate
% Input:
%   d_hat: estimated disturbance (3x1)
%   q_nom: nominal cable direction (3x1)
%   params: system parameters
% Output:
%   T_hat: estimated tension (scalar)

mQ = params.mQ;

% Project disturbance onto cable direction
% Công thức: d_cable = -delta_T * q_nom / mQ
% => delta_T = -mQ * <d_hat, q_nom>
delta_a_cable = dot(d_hat, q_nom);

% Convert to tension error (CHÚ Ý DẤU TRỪ!)
delta_T = -mQ * delta_a_cable;

% Add to nominal tension (computed separately)
% T_hat = T_nom + delta_T
% Note: T_nom should be passed in or computed

T_hat = delta_T;  % return only the correction for now

end
