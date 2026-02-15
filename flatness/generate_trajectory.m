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

function traj = generate_trajectory(params)
%% Generate minimum snap trajectory for payload
% Returns: struct with pL, vL, aL, jL, sL (snap) for all time steps

p0 = params.p_L_start;
pf = params.p_L_end;
T = params.T_traj;
t = params.t_sim;
n_steps = params.n_steps;

% Initialize trajectory arrays
traj.pL = zeros(3, n_steps);
traj.vL = zeros(3, n_steps);
traj.aL = zeros(3, n_steps);
traj.jL = zeros(3, n_steps);  % jerk
traj.sL = zeros(3, n_steps);  % snap

% Solve for each axis independently
for axis = 1:3
    % Boundary conditions: p, v, a, j = 0 at t=0 and t=T
    % 8 conditions -> 8 coefficients (7th order polynomial)
    
    % Setup constraint matrix A (8x8)
    A = zeros(8, 8);
    b = zeros(8, 1);
    
    % At t=0: p(0)=p0, v(0)=0, a(0)=0, j(0)=0
    A(1, :) = [1, 0, 0, 0, 0, 0, 0, 0];           % p(0)
    b(1) = p0(axis);
    
    A(2, :) = [0, 1, 0, 0, 0, 0, 0, 0];           % v(0)
    b(2) = 0;
    
    A(3, :) = [0, 0, 2, 0, 0, 0, 0, 0];           % a(0)
    b(3) = 0;
    
    A(4, :) = [0, 0, 0, 6, 0, 0, 0, 0];           % j(0)
    b(4) = 0;
    
    % At t=T: p(T)=pf, v(T)=0, a(T)=0, j(T)=0
    T_powers = [1, T, T^2, T^3, T^4, T^5, T^6, T^7];
    A(5, :) = T_powers;                            % p(T)
    b(5) = pf(axis);
    
    A(6, :) = [0, 1, 2*T, 3*T^2, 4*T^3, 5*T^4, 6*T^5, 7*T^6];  % v(T)
    b(6) = 0;
    
    A(7, :) = [0, 0, 2, 6*T, 12*T^2, 20*T^3, 30*T^4, 42*T^5];  % a(T)
    b(7) = 0;
    
    A(8, :) = [0, 0, 0, 6, 24*T, 60*T^2, 120*T^3, 210*T^4];    % j(T)
    b(8) = 0;
    
    % Solve for coefficients
    coeffs = A \ b;
    
    % Evaluate polynomial at each time step
    for i = 1:n_steps
        ti = t(i);
        
        % Position: p(t) = a0 + a1*t + a2*t^2 + ... + a7*t^7
        traj.pL(axis, i) = coeffs(1) + coeffs(2)*ti + coeffs(3)*ti^2 + ...
                           coeffs(4)*ti^3 + coeffs(5)*ti^4 + coeffs(6)*ti^5 + ...
                           coeffs(7)*ti^6 + coeffs(8)*ti^7;
        
        % Velocity: v(t) = a1 + 2*a2*t + 3*a3*t^2 + ... + 7*a7*t^6
        traj.vL(axis, i) = coeffs(2) + 2*coeffs(3)*ti + 3*coeffs(4)*ti^2 + ...
                           4*coeffs(5)*ti^3 + 5*coeffs(6)*ti^4 + 6*coeffs(7)*ti^5 + ...
                           7*coeffs(8)*ti^6;
        
        % Acceleration: a(t) = 2*a2 + 6*a3*t + 12*a4*t^2 + ...
        traj.aL(axis, i) = 2*coeffs(3) + 6*coeffs(4)*ti + 12*coeffs(5)*ti^2 + ...
                           20*coeffs(6)*ti^3 + 30*coeffs(7)*ti^4 + 42*coeffs(8)*ti^5;
        
        % Jerk: j(t) = 6*a3 + 24*a4*t + 60*a5*t^2 + ...
        traj.jL(axis, i) = 6*coeffs(4) + 24*coeffs(5)*ti + 60*coeffs(6)*ti^2 + ...
                           120*coeffs(7)*ti^3 + 210*coeffs(8)*ti^4;
        
        % Snap: s(t) = 24*a4 + 120*a5*t + 360*a6*t^2 + ...
        traj.sL(axis, i) = 24*coeffs(5) + 120*coeffs(6)*ti + 360*coeffs(7)*ti^2 + ...
                           840*coeffs(8)*ti^3;
    end
end

fprintf('Trajectory generation complete: %d time steps\n', n_steps);

end
