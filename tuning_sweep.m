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

%% Systematic Parameter Tuning for EKF-based Control
% Test multiple configurations to improve tracking performance

clear; close all; clc;

% Add paths
addpath('parameters', 'flatness', 'control', 'dynamics', 'utils', 'estimation', 'sensors');

%% Define Tuning Configurations
configs = [];

% Baseline (current)
configs(end+1).name = 'Baseline';
configs(end).omega_n = 2;
configs(end).omega_o = 18;
configs(end).Q_tension = 0.01;

% Configuration 1: Increase position controller bandwidth
configs(end+1).name = 'High omega_n';
configs(end).omega_n = 4;  % Double omega_n
configs(end).omega_o = 18;
configs(end).Q_tension = 0.01;

% Configuration 2: Decrease ESO bandwidth (reduce noise amplification)
configs(end+1).name = 'Low omega_o';
configs(end).omega_n = 2;
configs(end).omega_o = 12;  % Lower omega_o
configs(end).Q_tension = 0.01;

% Configuration 3: Combined - higher omega_n, lower omega_o
configs(end+1).name = 'Combined (omega_n=4, omega_o=12)';
configs(end).omega_n = 4;
configs(end).omega_o = 12;
configs(end).Q_tension = 0.01;

% Configuration 4: Tune EKF process noise
configs(end+1).name = 'Low Q_tension';
configs(end).omega_n = 2;
configs(end).omega_o = 18;
configs(end).Q_tension = 0.001;  % Trust model more

% Configuration 5: Best guess combination
configs(end+1).name = 'Best Guess (omega_n=3.5, omega_o=14)';
configs(end).omega_n = 3.5;
configs(end).omega_o = 14;
configs(end).Q_tension = 0.005;

%% Run Simulations
n_configs = length(configs);
results_summary = struct();

fprintf('=== Parameter Tuning Sweep ===\n');
fprintf('Testing %d configurations...\n\n', n_configs);

for i = 1:n_configs
    fprintf('--- Config %d/%d: %s ---\n', i, n_configs, configs(i).name);
    fprintf('  omega_n = %.1f rad/s\n', configs(i).omega_n);
    fprintf('  omega_o = %.1f rad/s\n', configs(i).omega_o);
    fprintf('  Q_tension = %.4f N^2\n', configs(i).Q_tension);

    % Load parameters and modify
    params = system_parameters();
    params.omega_n = configs(i).omega_n;
    params.zeta = 1.0;
    params.Kp = params.omega_n^2 * eye(3);
    params.Kv = 2*params.zeta*params.omega_n * eye(3);

    params.omega_o = configs(i).omega_o;
    params.beta1 = 3*params.omega_o * eye(3);
    params.beta2 = 3*params.omega_o^2 * eye(3);
    params.beta3 = params.omega_o^3 * eye(3);

    params.Q_ekf(7,7) = configs(i).Q_tension;

    % Force figure-8 trajectory for consistency
    params.trajectory_type = 'figure8';

    % Run simulation (suppress plots)
    try
        [traj, ref, sim_results] = run_simulation_silent(params);

        % Extract metrics
        results_summary(i).name = configs(i).name;
        results_summary(i).omega_n = configs(i).omega_n;
        results_summary(i).omega_o = configs(i).omega_o;
        results_summary(i).Q_tension = configs(i).Q_tension;

        % Position tracking RMSE
        error_x = sim_results.p_Q(1,:) - ref.pQ(1,:);
        error_y = sim_results.p_Q(2,:) - ref.pQ(2,:);
        error_z = sim_results.p_Q(3,:) - ref.pQ(3,:);

        results_summary(i).rmse_x = rms(error_x) * 1000;  % mm
        results_summary(i).rmse_y = rms(error_y) * 1000;  % mm
        results_summary(i).rmse_z = rms(error_z) * 1000;  % mm
        results_summary(i).rmse_total = sqrt(results_summary(i).rmse_x^2 + ...
                                             results_summary(i).rmse_y^2 + ...
                                             results_summary(i).rmse_z^2);

        % Tension estimation error
        T_true = sim_results.T_true;
        T_eso = sim_results.T_hat;
        T_ekf = sim_results.T_hat_ekf;

        results_summary(i).tension_eso_rmse = rms(T_eso - T_true) / mean(T_true) * 100;  % %
        results_summary(i).tension_ekf_rmse = rms(T_ekf - T_true) / mean(T_true) * 100;  % %

        % Control effort
        results_summary(i).mean_thrust = mean(sim_results.f);
        results_summary(i).max_thrust = max(sim_results.f);

        fprintf('  Results:\n');
        fprintf('    Tracking RMSE: %.2f mm\n', results_summary(i).rmse_total);
        fprintf('    ESO tension error: %.2f%%\n', results_summary(i).tension_eso_rmse);
        fprintf('    EKF tension error: %.2f%%\n', results_summary(i).tension_ekf_rmse);
        fprintf('    Mean thrust: %.3f N\n', results_summary(i).mean_thrust);

    catch ME
        fprintf('  ERROR: %s\n', ME.message);
        results_summary(i).rmse_total = inf;
        results_summary(i).tension_eso_rmse = inf;
        results_summary(i).tension_ekf_rmse = inf;
    end

    fprintf('\n');
end

%% Summary Table
fprintf('\n=== SUMMARY TABLE ===\n');
fprintf('%-30s | omega_n | omega_o | Q_T    | RMSE (mm) | ESO (%%) | EKF (%%) |\n', 'Configuration');
fprintf('%s\n', repmat('-', 95, 1));

for i = 1:n_configs
    fprintf('%-30s | %7.1f | %7.1f | %6.3f | %9.2f | %7.2f | %7.2f |\n', ...
        results_summary(i).name, ...
        results_summary(i).omega_n, ...
        results_summary(i).omega_o, ...
        results_summary(i).Q_tension, ...
        results_summary(i).rmse_total, ...
        results_summary(i).tension_eso_rmse, ...
        results_summary(i).tension_ekf_rmse);
end

%% Find Best Configuration
[~, best_idx] = min([results_summary.rmse_total]);
fprintf('\n=== BEST CONFIGURATION ===\n');
fprintf('Name: %s\n', results_summary(best_idx).name);
fprintf('omega_n = %.1f rad/s\n', results_summary(best_idx).omega_n);
fprintf('omega_o = %.1f rad/s\n', results_summary(best_idx).omega_o);
fprintf('Q_tension = %.4f N^2\n', results_summary(best_idx).Q_tension);
fprintf('Tracking RMSE: %.2f mm (improvement: %.1f%%)\n', ...
    results_summary(best_idx).rmse_total, ...
    (results_summary(1).rmse_total - results_summary(best_idx).rmse_total) / results_summary(1).rmse_total * 100);

%% Save Results
save('tuning_results.mat', 'results_summary', 'configs');
fprintf('\nResults saved to: tuning_results.mat\n');

%% Helper Function
function [traj, ref, results] = run_simulation_silent(params)
    % Run simulation without plots

    % Generate trajectory
    switch params.trajectory_type
        case 'figure8'
            traj = complex_trajectories('figure8', params);
        otherwise
            traj = generate_trajectory(params);
    end

    % Apply flatness map
    ref = flatness_map(traj, params);

    % Initialize states
    p_Q = params.p_Q0;
    v_Q = params.v_Q0;
    R = params.R0;
    omega = params.omega0;
    state_quad = [p_Q; v_Q; R(:); omega];

    q_init = [0; 0; 1];
    p_L = p_Q - params.l_cable * q_init;
    v_L = [0; 0; 0];

    xi_hat = params.xi_hat0;

    q_init_ekf = ref.q_nom(:, 1);
    T_init = ref.T_nom(1);
    x_ekf = [params.p_Q0; params.v_Q0; T_init; q_init_ekf];
    P_ekf = params.P0_ekf;

    F_dist_filtered = [0; 0; 0];
    delta_T_noise_filtered = 0;

    f_prev = params.mQ * params.g;
    R_prev = params.R0;

    % Storage
    n_steps = params.n_steps;
    results.t = params.t_sim;
    results.p_Q = zeros(3, n_steps);
    results.v_Q = zeros(3, n_steps);
    results.p_L = zeros(3, n_steps);
    results.T_hat = zeros(1, n_steps);
    results.T_hat_ekf = zeros(1, n_steps);
    results.T_true = zeros(1, n_steps);
    results.f = zeros(1, n_steps);

    % Main loop (simplified)
    for i = 1:n_steps
        p_Q = state_quad(1:3);
        v_Q = state_quad(4:6);
        R = reshape(state_quad(7:15), 3, 3);
        omega = state_quad(16:18);

        p_ref = ref.pQ(:, i);
        v_ref = ref.vQ(:, i);
        a_ref = ref.aQ(:, i);
        a_known = ref.a_known(:, i);
        q_nom = ref.q_nom(:, i);
        T_nom = ref.T_nom(i);

        % Cable direction
        if i == 1
            q_actual = (p_Q - p_L) / norm(p_Q - p_L);
        else
            p_L_prev = results.p_L(:, i-1);
            q_actual = (p_Q - p_L_prev) / norm(p_Q - p_L_prev);
        end

        % Tension
        aL_ref = traj.aL(:, i);
        A_ref = [0; 0; params.g] - aL_ref;
        T_nominal = params.mL_true * norm(A_ref);

        delta_T_white = 0.5 * randn();
        omega_cable = params.disturbance_bandwidth;
        alpha_cable = params.dt * omega_cable / (params.dt * omega_cable + 1);
        delta_T_noise_filtered = alpha_cable * delta_T_white + (1 - alpha_cable) * delta_T_noise_filtered;
        delta_T_true = delta_T_noise_filtered;

        T_cable_true = T_nominal + delta_T_true;
        q_true = q_actual;

        % Sensors
        true_state_sensor.p_Q = p_Q;
        true_state_sensor.v_Q = v_Q;
        true_state_sensor.q = q_actual;
        true_state_sensor.T = T_cable_true;
        z_meas = sim_sensors(true_state_sensor, params);

        % EKF
        u_control.f = f_prev;
        u_control.R = R_prev;
        [x_ekf, P_ekf] = EKF_tension(x_ekf, P_ekf, z_meas, u_control, params, params.dt);
        p_est = x_ekf(1:3);
        T_est = x_ekf(7);

        % Controller
        y_measured = p_est;
        u_prev_ctrl = zeros(3,1);
        if i > 1
            u_prev_ctrl = (results.v_Q(:, i-1) - results.v_Q(:, max(1,i-2))) / params.dt;
        end
        xi_hat = ESO(xi_hat, y_measured, u_prev_ctrl, a_known, params, params.dt);
        u_des = position_controller(xi_hat, p_ref, v_ref, a_ref, a_known, params);
        [f, R_des] = compute_thrust_attitude(u_des, params.psi_des, params);
        tau = attitude_controller(R, omega, R_des, params);

        % Disturbance
        F_dist_white = params.disturbance_magnitude * randn(3, 1);
        omega_dist = params.disturbance_bandwidth;
        alpha = params.dt * omega_dist / (params.dt * omega_dist + 1);
        F_dist_filtered = alpha * F_dist_white + (1 - alpha) * F_dist_filtered;
        F_dist = F_dist_filtered;

        % Dynamics
        state_dot = quadrotor_dynamics(state_quad, f, tau, T_cable_true, q_true, params);
        state_dot(4:6) = state_dot(4:6) + F_dist / params.mQ;
        state_quad = state_quad + state_dot * params.dt;

        R = reshape(state_quad(7:15), 3, 3);
        [U, ~, V] = svd(R);
        R = U * V';
        state_quad(7:15) = R(:);

        p_Q = state_quad(1:3);
        v_Q = state_quad(4:6);
        p_L = p_Q - params.l_cable * q_actual;

        % Tension estimation
        d_hat = xi_hat(7:9);
        delta_T_hat = tension_estimation(d_hat, q_nom, params);
        T_hat = T_nom + delta_T_hat;
        T_hat_ekf = T_est;

        % Store
        results.p_Q(:, i) = p_Q;
        results.v_Q(:, i) = v_Q;
        results.p_L(:, i) = p_L;
        results.T_hat(i) = T_hat;
        results.T_hat_ekf(i) = T_hat_ekf;
        results.T_true(i) = T_cable_true;
        results.f(i) = f;

        f_prev = f;
        R_prev = R;
    end
end
