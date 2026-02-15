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

%% Main Simulation: UAV-Payload Control with ADRC

clear; close all; clc;

% Add paths
addpath('parameters', 'flatness', 'control', 'dynamics', 'utils', 'estimation', 'sensors');

%% 1. Load Parameters
fprintf('=== UAV-Payload ADRC Simulation ===\n\n');
fprintf('Loading parameters...\n');
params = system_parameters();

% Display disturbance configuration
fprintf('\n--- Disturbance Configuration ---\n');
fprintf('Cable noise (delta_T):        yes (0.5 N, filtered white noise)\n');
fprintf('External disturbance (F_ext): yes (%.2f N, filtered white noise)\n', params.disturbance_magnitude);
fprintf('Disturbance bandwidth:        %.2f rad/s\n', params.disturbance_bandwidth);
fprintf('--------------------------------\n');

%% 2. Generate Flatness Trajectory
fprintf('Generating flatness trajectory...\n');

% Select trajectory based on trajectory_type parameter
switch params.trajectory_type
    case 'point_to_point'
        fprintf('  Using point-to-point trajectory: [%.2f, %.2f, %.2f] -> [%.2f, %.2f, %.2f]\n', ...
            params.p_L_start(1), params.p_L_start(2), params.p_L_start(3), ...
            params.p_L_end(1), params.p_L_end(2), params.p_L_end(3));
        traj = generate_trajectory(params);

    case {'circle', 'up_down_up', 'figure8'}
        fprintf('  Using complex trajectory: %s\n', params.trajectory_type);
        traj = complex_trajectories(params.trajectory_type, params);

    case 'multisegment'
        fprintf('  Using multi-segment trajectory with %d waypoints\n', size(params.waypoints, 1));
        traj = generate_multisegment_trajectory(params.waypoints, params.segment_durations, params);

    otherwise
        error('Unknown trajectory_type: %s. Valid options: point_to_point, circle, up_down_up, figure8, multisegment', ...
            params.trajectory_type);
end

%% 3. Apply Flatness Map
fprintf('Computing flatness inverse map...\n');
ref = flatness_map(traj, params);

%% 4. Setup Disturbance (for ADRC validation)
params.mL_true = params.mL;

fprintf('   Payload mass: %.4f kg\n', params.mL);
fprintf('   Disturbance:  %.3f N (random external force)\n', ...
        params.disturbance_magnitude);

%% 5. Initialize State Variables
fprintf('\nInitializing states...\n');

% Quadrotor state: [p; v; R_vec; omega]
p_Q = params.p_Q0;
v_Q = params.v_Q0;
R = params.R0;
omega = params.omega0;
state_quad = [p_Q; v_Q; R(:); omega];

% Payload state: [p_L; v_L] - với RIGID CABLE, payload không có state riêng
% p_L được tính từ cable constraint: p_L = p_Q - l_cable * q
% Initialize: giả sử q_0 = [0; 0; 1] (dây thẳng đứng)
q_init = [0; 0; 1];
p_L = p_Q - params.l_cable * q_init;  % Should equal p_L_start
v_L = [0; 0; 0];  % Initial payload velocity

% ESO state: [p_hat; v_hat; d_hat]
xi_hat = params.xi_hat0;

% EKF state: [p_Q; v_Q; T_cable; q] (10x1)
% Initialize with reasonable guess from trajectory
q_init_ekf = ref.q_nom(:, 1);  % Use reference cable direction at t=0
T_init = ref.T_nom(1);  % Use reference tension from flatness at t=0 (more accurate!)
x_ekf = [params.p_Q0; params.v_Q0; T_init; q_init_ekf];
P_ekf = params.P0_ekf;

% Disturbance filter state (for band-limited noise)
F_dist_filtered = [0; 0; 0];  % Initial filtered disturbance

% Cable noise filter state (for cable tension disturbance)
delta_T_noise_filtered = 0;  % Initial filtered cable tension noise

% Control history (for EKF which needs control from PREVIOUS timestep)
f_prev = params.mQ * params.g;  % Initial thrust (hover)
R_prev = params.R0;              % Initial rotation matrix
v_Q_prev = [0; 0; 0];            % Initial velocity (for IMU accel computation)

% Storage arrays
n_steps = params.n_steps;
results.t = params.t_sim;
results.p_Q = zeros(3, n_steps);
results.v_Q = zeros(3, n_steps);
results.R = zeros(3, 3, n_steps);
results.omega = zeros(3, n_steps);
results.p_L = zeros(3, n_steps);  % Actual payload position
results.v_L = zeros(3, n_steps);  % Actual payload velocity
results.xi_hat = zeros(9, n_steps);
results.T_nom = ref.T_nom;
results.T_hat = zeros(1, n_steps);  % ESO-based tension estimate
results.T_hat_ekf = zeros(1, n_steps);  % EKF-based tension estimate
results.T_true = zeros(1, n_steps);  % True cable tension (with noise)
results.x_ekf = zeros(10, n_steps);  % EKF state estimates
% Sensor measurements: 8x1 (three-sensor fusion: MoCap + Cable Angles + IMU)
results.z_measured = zeros(8, n_steps);  % [p(3); theta; phi; a_imu(3)]
results.u_des = zeros(3, n_steps);
results.f = zeros(1, n_steps);
results.tau = zeros(3, n_steps);
results.euler = zeros(3, n_steps);
results.d_true = zeros(3, n_steps);  % True total disturbance for ADRC validation
results.T_cable = zeros(1, n_steps);  % Actual cable tension (redundant)

% Cable disturbance tracking (for ADRC validation)
results.delta_T_true = zeros(1, n_steps);  % Nhiễu tension thực tế (ground truth)
results.delta_T_hat = zeros(1, n_steps);   % Nhiễu tension ESO ước lượng

% Disturbance components (for debugging)
results.d_cable = zeros(3, n_steps);    % Cable disturbance component
results.d_external = zeros(3, n_steps); % External disturbance component

%% 6. Main Simulation Loop
fprintf('\nRunning simulation...\n');
fprintf('Time steps: %d, Duration: %.1f s, dt: %.4f s\n', ...
        n_steps, params.T_traj, params.dt);

tic;
for i = 1:n_steps
    t = params.t_sim(i);

    % Progress indicator
    if mod(i, params.progress_interval) == 0
        fprintf('  t = %.2f s (%.1f%%)\n', t, 100*i/n_steps);
    end

    % =====================================================================
    % EXTRACT CURRENT TRUE STATE (chỉ dùng cho dynamics và sensor sim)
    % =====================================================================
    p_Q = state_quad(1:3);
    v_Q = state_quad(4:6);
    R = reshape(state_quad(7:15), 3, 3);
    omega = state_quad(16:18);

    % =====================================================================
    % GET REFERENCE TRAJECTORY
    % =====================================================================
    p_ref = ref.pQ(:, i);
    v_ref = ref.vQ(:, i);
    a_ref = ref.aQ(:, i);
    a_known = ref.a_known(:, i);
    q_nom = ref.q_nom(:, i);
    T_nom = ref.T_nom(i);

    % =====================================================================
    % COMPUTE CABLE DIRECTION (for dynamics and sensor simulation)
    % =====================================================================
    if i == 1
        % First timestep: dùng initial positions
        cable_vec_init = p_Q - p_L;
        q_actual = cable_vec_init / norm(cable_vec_init);
    else
        % Subsequent timesteps: dùng p_L từ timestep trước
        p_L_prev = results.p_L(:, i-1);
        cable_vec = p_Q - p_L_prev;
        q_actual = cable_vec / norm(cable_vec);
    end

    % =====================================================================
    % COMPUTE CABLE TENSION (for dynamics)
    % =====================================================================
    aL_ref = traj.aL(:, i);
    A_ref = [0; 0; params.g] - aL_ref;
    T_nominal = params.mL_true * norm(A_ref);

    % Add cable noise (band-limited)
    enable_cable_noise = true;
    if enable_cable_noise
        delta_T_white = 0.5 * randn();
        omega_cable_noise = params.disturbance_bandwidth;
        alpha_cable = params.dt * omega_cable_noise / (params.dt * omega_cable_noise + 1);
        delta_T_noise_filtered = alpha_cable * delta_T_white + (1 - alpha_cable) * delta_T_noise_filtered;
        delta_T_true = delta_T_noise_filtered;
    else
        delta_T_true = 0;
    end
    T_cable_true = T_nominal + delta_T_true;
    q_true = q_actual;

    % =====================================================================
    % SENSOR SIMULATION (NOISY - giống hardware thật!)
    % =====================================================================
    true_state_sensor.p_Q = p_Q;
    true_state_sensor.v_Q = v_Q;
    true_state_sensor.q = q_actual;
    true_state_sensor.T = T_cable_true;
    true_state_sensor.R = R;  % Rotation matrix for IMU body frame

    % Compute acceleration for IMU (from previous control + current state)
    if i == 1
        % First timestep: assume zero acceleration
        a_Q = [0; 0; 0];
    else
        % Numerical differentiation from velocity
        a_Q = (v_Q - v_Q_prev) / params.dt;
    end
    true_state_sensor.a_Q = a_Q;

    z_meas = sim_sensors(true_state_sensor, params);
    % z_meas = [p_noisy(3); theta_noisy(1); phi_noisy(1)] or [p; theta; phi; a_imu(3)]

    % =====================================================================
    % EKF STATE ESTIMATION (từ noisy sensors)
    % =====================================================================
    u_control.f = f_prev;  % Use control from PREVIOUS timestep
    u_control.R = R_prev;
    [x_ekf, P_ekf] = EKF_tension(x_ekf, P_ekf, z_meas, u_control, params, params.dt);

    % Extract EKF estimates
    p_est = x_ekf(1:3);   % Estimated position
    v_est = x_ekf(4:6);   % Estimated velocity
    T_est = x_ekf(7);     % Estimated tension
    q_est = x_ekf(8:10);  % Estimated cable direction

    % =====================================================================
    % CONTROLLER (dùng EKF estimates - KHÔNG dùng true state!)
    % =====================================================================

    % ESO update - measurement từ EKF estimate (NOT true p_Q!)
    y_measured = p_est;  % ✅ SỬA: Dùng EKF estimate thay vì p_Q true
    u_prev = results.u_des(:, max(1, i-1));
    xi_hat = ESO(xi_hat, y_measured, u_prev, a_known, params, params.dt);

    % Position controller
    u_des = position_controller(xi_hat, p_ref, v_ref, a_ref, a_known, params);

    % Compute thrust and desired attitude
    [f, R_des] = compute_thrust_attitude(u_des, params.psi_des, params);

    % Attitude controller
    tau = attitude_controller(R, omega, R_des, params);
    
    % === Apply Random Disturbance (for ADRC validation) ===

    % BẬT/TẮT NHIỄU NGOẠI: Đặt enable_external_disturbance = true để bật, false để tắt
    enable_external_disturbance = true;  % ← BẬT/TẮT nhiễu gió, turbulence

    if enable_external_disturbance
        % Generate random external force (wind, turbulence, etc.)
        % Use first-order low-pass filter to make disturbance smooth (band-limited)
        % This ensures d_dot is bounded, which is required for ESO convergence
        F_dist_white = params.disturbance_magnitude * randn(3, 1);

        % Low-pass filter: tau * dF/dt + F = F_white
        % Discretized: F[k+1] = alpha * F_white[k] + (1-alpha) * F[k]
        omega_dist = params.disturbance_bandwidth;
        alpha = params.dt * omega_dist / (params.dt * omega_dist + 1);
        F_dist_filtered = alpha * F_dist_white + (1 - alpha) * F_dist_filtered;

        F_dist = F_dist_filtered;  % Use filtered (smooth) disturbance
    else
        F_dist = [0; 0; 0];  % Tắt nhiễu ngoại
    end

    % === Integrate Dynamics ===

    % QUAN TRỌNG: Với RIGID CABLE, chỉ cần integrate QUADROTOR dynamics!
    % Payload position được tính từ cable constraint: p_L = p_Q - l_cable * q

    % Quadrotor dynamics (nominal, without disturbance)
    state_dot = quadrotor_dynamics(state_quad, f, tau, T_cable_true, ...
                                   q_true, params);

    % Add disturbance to acceleration
    % state_dot = [v; a; R_dot; omega_dot], so indices 4:6 are acceleration
    state_dot(4:6) = state_dot(4:6) + F_dist / params.mQ;

    % Euler integration
    state_quad = state_quad + state_dot * params.dt;

    % Re-orthogonalize rotation matrix (prevent drift)
    R = reshape(state_quad(7:15), 3, 3);
    [U, ~, V] = svd(R);
    R = U * V';
    state_quad(7:15) = R(:);

    % Extract updated quadrotor position
    p_Q = state_quad(1:3);
    v_Q = state_quad(4:6);

    % ENFORCE RIGID CABLE CONSTRAINT: Payload không có dynamics riêng!
    % Algebraic constraint: p_L = p_Q - l_cable * q_actual
    %
    % Dùng q_actual đã tính ở line 141-150 (từ p_Q đầu loop và p_L[i-1])
    % QUAN TRỌNG: Dùng CÙNG q_actual cho cả dynamics integration VÀ constraint!
    % Điều này đảm bảo consistency giữa force và position

    % Update p_L với cable constraint
    p_L = p_Q - params.l_cable * q_actual;

    % Tính vận tốc payload từ constraint
    % dp_L/dt = dp_Q/dt - l_cable * dq/dt
    % Simplified: v_L = v_Q (giả sử q thay đổi chậm)
    % Hoặc chính xác hơn, tính từ p_L[k] và p_L[k-1]
    if i > 1
        p_L_prev = results.p_L(:, i-1);
        v_L = (p_L - p_L_prev) / params.dt;
    else
        v_L = v_Q;  % Initial velocity
    end
    
    % =====================================================================
    % TENSION ESTIMATION
    % =====================================================================

    % Method 1: ESO-based (implicit, from disturbance estimate)
    d_hat = xi_hat(7:9);
    delta_T_hat = tension_estimation(d_hat, q_nom, params);
    T_hat = T_nom + delta_T_hat;

    % Method 2: EKF-based (explicit, already computed above)
    T_hat_ekf = T_est;  % From EKF state estimate

    % === Compute True Disturbance (for ADRC validation) ===
    % QUAN TRỌNG: d_true phải bao gồm TẤT CẢ disturbance, không chỉ F_dist!
    %
    % Phương trình thực tế:
    %   m_Q * a_Q = f*R*e3 - T_cable_true*q_true + m_Q*g*ez + F_dist
    %
    % Model ADRC giả định:
    %   m_Q * a_Q = m_Q*(u + a_known) + m_Q*d
    % với:
    %   u = u_des (control)
    %   a_known = -T_nom*q_nom/m_Q + g*ez (known part)
    %   d = unknown disturbance (ESO ước lượng)
    %
    % Từ đó:
    %   m_Q*d = [f*R*e3 - T_cable_true*q_true + m_Q*g*ez + F_dist] - m_Q*(u_des + a_known)
    %         = f*R*e3 - T_cable_true*q_true + F_dist - m_Q*u_des - m_Q*a_known
    %         = f*R*e3 - T_cable_true*q_true + F_dist - m_Q*u_des - (-T_nom*q_nom + m_Q*g*ez)
    %         = f*R*e3 - T_cable_true*q_true + F_dist - m_Q*u_des + T_nom*q_nom - m_Q*g*ez
    %
    % Rút gọn (vì f*R*e3 ≈ m_Q*u_des + T_nom*q_nom - m_Q*g*ez theo flatness):
    %   m_Q*d ≈ -T_cable_true*q_true + T_nom*q_nom + F_dist
    %         = -(T_nom + delta_T_true)*q_true + T_nom*q_nom + F_dist
    %         = -delta_T_true*q_true - T_nom*(q_true - q_nom) + F_dist
    %
    % Nếu q_true ≈ q_nom (tracking tốt):
    %   m_Q*d ≈ -delta_T_true*q_nom + F_dist
    %
    % Vậy:
    %   d_true = -delta_T_true*q_nom/m_Q + F_dist/m_Q

    % Tính d_true ĐÚNG (bao gồm cả cable disturbance + external disturbance)
    d_cable = -delta_T_true * q_nom / params.mQ;  % Cable disturbance component
    d_external = F_dist / params.mQ;              % External disturbance component
    d_true = d_cable + d_external;                % Total disturbance

    % === Store Results ===

    results.p_Q(:, i) = p_Q;
    results.v_Q(:, i) = v_Q;
    results.R(:, :, i) = R;
    results.omega(:, i) = omega;
    results.p_L(:, i) = p_L;  % Store actual payload position
    results.v_L(:, i) = v_L;  % Store actual payload velocity
    results.xi_hat(:, i) = xi_hat;
    results.T_hat(i) = T_hat;  % ESO-based estimate
    results.T_hat_ekf(i) = T_hat_ekf;  % EKF-based estimate
    results.x_ekf(:, i) = x_ekf;  % EKF full state
    results.z_measured(:, i) = z_meas;  % Sensor measurements
    results.u_des(:, i) = u_des;
    results.f(i) = f;
    results.tau(:, i) = tau;

    % Lưu cable tension thực tế (CÓ nhiễu) - Đây là ground truth!
    results.T_true(i) = T_cable_true;   % T thực tế = T_nominal + delta_T_true
    results.T_cable(i) = T_cable_true;  % Redundant nhưng giữ lại cho tương thích

    % Lưu nhiễu cable để plot so sánh ADRC performance
    results.delta_T_true(i) = delta_T_true;  % Nhiễu thực tế thêm vào
    results.delta_T_hat(i) = delta_T_hat;    % Nhiễu ESO ước lượng được

    % Lưu disturbance components (for debugging)
    results.d_cable(:, i) = d_cable;       % Cable disturbance component
    results.d_external(:, i) = d_external; % External disturbance component
    results.d_true(:, i) = d_true;         % Total disturbance
    
    % Extract Euler angles
    [phi, theta, psi] = euler_from_rotation(R);
    results.euler(:, i) = [phi; theta; psi];

    % =====================================================================
    % UPDATE CONTROL HISTORY (for next timestep's EKF and IMU)
    % =====================================================================
    f_prev = f;
    R_prev = R;
    v_Q_prev = v_Q;  % For IMU acceleration computation
end

elapsed = toc;
fprintf('Simulation completed in %.2f seconds\n', elapsed);
fprintf('Average: %.2f ms per step\n', elapsed/n_steps*1000);

%% 7. Save Results
fprintf('\nSaving results...\n');
save('simulation_results.mat', 'results', 'traj', 'ref', 'params');
fprintf('Results saved to: simulation_results.mat\n');

%% 8. Plotting
fprintf('\nGenerating plots...\n');
plot_results(results, traj, ref, params);

% EKF Diagnostics (uncomment to debug)
% fprintf('\nRunning EKF diagnostics...\n');
% diagnose_ekf(results, params);

fprintf('\n=== Simulation Complete ===\n');
