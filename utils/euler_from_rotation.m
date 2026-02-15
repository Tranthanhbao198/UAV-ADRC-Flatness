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

function [phi, theta, psi] = euler_from_rotation(R)
%% Extract Euler angles from rotation matrix (ZYX convention)
% Input: rotation matrix R (3x3)
% Output: roll (phi), pitch (theta), yaw (psi) in radians

% Check for gimbal lock
if abs(R(3,1)) >= 1
    % Gimbal lock case
    psi = 0;  % set yaw to zero
    if R(3,1) < 0
        theta = pi/2;
        phi = atan2(R(1,2), R(1,3));
    else
        theta = -pi/2;
        phi = atan2(-R(1,2), -R(1,3));
    end
else
    % Normal case
    theta = asin(-R(3,1));
    phi = atan2(R(3,2), R(3,3));
    psi = atan2(R(2,1), R(1,1));
end

end
