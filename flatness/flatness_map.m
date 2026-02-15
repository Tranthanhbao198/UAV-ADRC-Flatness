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

function ref = flatness_map(traj, params)
%% Apply differential flatness map: pL -> pQ, T, q, etc.
% Input: traj (payload trajectory)
% Output: ref (reference for quadrotor)

n_steps = params.n_steps;
g = params.g;
mL = params.mL;
mQ = params.mQ;
l = params.l_cable;

% Initialize reference arrays
ref.pQ = zeros(3, n_steps);
ref.vQ = zeros(3, n_steps);
ref.aQ = zeros(3, n_steps);
ref.T_nom = zeros(1, n_steps);
ref.q_nom = zeros(3, n_steps);
ref.a_known = zeros(3, n_steps);

for i = 1:n_steps
    % Get payload states
    pL = traj.pL(:, i);
    vL = traj.vL(:, i);
    aL = traj.aL(:, i);
    jL = traj.jL(:, i);
    sL = traj.sL(:, i);  % snap (4th derivative)

    % Step 1: Calculate A vector
    A = [0; 0; g] - aL;
    A_norm = norm(A);

    % Check singularity and compute cable direction and tension
    if A_norm < params.singularity_threshold
        warning('Singularity detected at t=%.4f s: A_norm=%.2e (threshold=%.2e)', ...
                params.t_sim(i), A_norm, params.singularity_threshold);
        % Use safe default values to continue
        q = [0; 0; 1];  % vertical cable
        T = mL * params.g;  % hover tension
    else
        % Normal calculation
        q = A / A_norm;
        T = mL * A_norm;
    end

    ref.q_nom(:, i) = q;
    ref.T_nom(i) = T;

    % Step 4: Quadrotor position
    pQ = pL + l * q;
    ref.pQ(:, i) = pQ;

    % Step 5: Cable angular velocity (q_dot)
    % Projection onto tangent space perpendicular to q
    P_perp = eye(3) - q*q';
    q_dot = P_perp * (-jL) / A_norm;

    % Step 6: Quadrotor velocity
    vQ = vL + l * q_dot;
    ref.vQ(:, i) = vQ;

    % Step 7: Quadrotor acceleration (needs snap for q_ddot)
    % Simplified: assume small cable dynamics
    % Full version would need sL (snap)
    aQ = aL;  % approximation for now
    ref.aQ(:, i) = aQ;

    % Step 8: Known acceleration (feedforward term)
    % Must match dynamics: a = (f*R*e3 - T*q + mQ*g*[0;0;-1]) / mQ
    % Known part (excluding thrust): (-T*q)/mQ + g*[0;0;-1]
    a_cable_nom = -(T * q) / mQ;  % Cable pulls DOWN: -T*q
    a_gravity = [0; 0; -g];       % Gravity points DOWN
    a_known = a_cable_nom + a_gravity;
    ref.a_known(:, i) = a_known;
end

fprintf('Flatness map computed\n');

end
