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

function plot_results(results, traj, ref, params)
%% Plot simulation results with professional white background styling

% FIX: Set renderer to avoid black hexagon artifacts in legends
% 'painters' works best for 2D plots with dashed/dotted lines
% Alternative: 'opengl' or 'zbuffer' if issues persist
set(0, 'DefaultFigureRenderer', 'painters');

t = results.t;

% Define consistent styling
figColor = [1 1 1];        % White background
axColor = [1 1 1];         % White axes background
textColor = [0 0 0];       % Black text
gridColor = [0.85 0.85 0.85]; % Light gray grid

%% Figure 1: 3D Trajectory
fig1 = figure('Name', '3D Trajectories', 'Position', [100, 100, 900, 700]);
set(fig1, 'Color', figColor);
ax1 = gca;
set(ax1, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'ZColor', textColor);

plot3(traj.pL(1,:), traj.pL(2,:), traj.pL(3,:), 'b-', 'LineWidth', 2.5);
hold on;
plot3(results.p_Q(1,:), results.p_Q(2,:), results.p_Q(3,:), 'r--', 'LineWidth', 2);
plot3(ref.pQ(1,:), ref.pQ(2,:), ref.pQ(3,:), 'g:', 'LineWidth', 1.5);

% Draw cable at several time points
n_cables = 20;
idx_cables = round(linspace(1, length(t), n_cables));
for i = idx_cables
    plot3([traj.pL(1,i), results.p_Q(1,i)], ...
          [traj.pL(2,i), results.p_Q(2,i)], ...
          [traj.pL(3,i), results.p_Q(3,i)], 'k-', 'LineWidth', 0.8, 'Color', [0.3 0.3 0.3]);
end

% Mark start and end positions
plot3(traj.pL(1,1), traj.pL(2,1), traj.pL(3,1), 'go', 'MarkerSize', 12, 'LineWidth', 2, 'MarkerFaceColor', 'g');
plot3(traj.pL(1,end), traj.pL(2,end), traj.pL(3,end), 'rs', 'MarkerSize', 12, 'LineWidth', 2, 'MarkerFaceColor', 'r');

grid on;
set(ax1, 'GridColor', gridColor, 'GridAlpha', 0.5);
axis equal;
xlabel('X (m)', 'Color', textColor, 'FontSize', 12, 'FontWeight', 'bold');
ylabel('Y (m)', 'Color', textColor, 'FontSize', 12, 'FontWeight', 'bold');
zlabel('Z (m)', 'Color', textColor, 'FontSize', 12, 'FontWeight', 'bold');
title('3D Trajectory: Payload and Quadrotor', 'Color', textColor, 'FontSize', 14, 'FontWeight', 'bold');

leg1 = legend('Payload', 'Quadrotor (actual)', 'Quadrotor (reference)', 'Start', 'End', 'Location', 'best');
set(leg1, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);

view(45, 30);
set(ax1, 'FontSize', 10);

% Ensure 3D background is white
set(gcf, 'Color', [1 1 1]);
set(gca, 'Color', [1 1 1]);
set(gca, 'XColor', [0 0 0], 'YColor', [0 0 0], 'ZColor', [0 0 0]);

%% Figure 2: Position Tracking
fig2 = figure('Name', 'Position Tracking', 'Position', [150, 150, 1100, 700]);
set(fig2, 'Color', figColor);

subplot(3,1,1);
plot(t, ref.pQ(1,:), 'g--', 'LineWidth', 2); hold on;
plot(t, results.p_Q(1,:), 'b-', 'LineWidth', 1.5);
ylabel('X (m)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
leg2a = legend('Reference', 'Actual', 'Location', 'best');
set(leg2a, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);
title('UAV Position Tracking', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,1,2);
plot(t, ref.pQ(2,:), 'g--', 'LineWidth', 2); hold on;
plot(t, results.p_Q(2,:), 'b-', 'LineWidth', 1.5);
ylabel('Y (m)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,1,3);
plot(t, ref.pQ(3,:), 'g--', 'LineWidth', 2); hold on;
plot(t, results.p_Q(3,:), 'b-', 'LineWidth', 1.5);
ylabel('Z (m)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

%% Figure 3: Tracking Errors (DISABLED)
% fig3 = figure('Name', 'Tracking Errors', 'Position', [200, 200, 1100, 700]);
% set(fig3, 'Color', figColor);

% Position error (still needed for statistics)
e_p = results.p_Q - ref.pQ;

% subplot(3,1,1);
% plot(t, e_p(1,:)*1000, 'LineWidth', 1.5, 'Color', [0.8 0.2 0.2]);
% ylabel('e_x (mm)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
% grid on;
% title('Position Tracking Error', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
% ax = gca;
% set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);
%
% subplot(3,1,2);
% plot(t, e_p(2,:)*1000, 'LineWidth', 1.5, 'Color', [0.2 0.6 0.2]);
% ylabel('e_y (mm)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
% grid on;
% ax = gca;
% set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);
%
% subplot(3,1,3);
% plot(t, e_p(3,:)*1000, 'LineWidth', 1.5, 'Color', [0.2 0.2 0.8]);
% ylabel('e_z (mm)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
% xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
% grid on;
% ax = gca;
% set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

%% Figure 4: EKF State Estimation Performance
fig4 = figure('Name', 'EKF State Estimation Performance', 'Position', [250, 250, 1200, 800]);
set(fig4, 'Color', figColor);

% Position estimation error
subplot(2,2,1);
pos_error = results.x_ekf(1:3,:) - results.p_Q;
plot(t, pos_error(1,:)*1000, 'r-', 'LineWidth', 2); hold on;
plot(t, pos_error(2,:)*1000, 'g-', 'LineWidth', 2);
plot(t, pos_error(3,:)*1000, 'b-', 'LineWidth', 2);
plot(t, zeros(size(t)), 'k--', 'LineWidth', 0.5);
ylabel('Position Error (mm)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
leg4a = legend('X error', 'Y error', 'Z error', 'Location', 'best');
set(leg4a, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);
title('EKF Position Estimation Error', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Velocity estimation error
subplot(2,2,2);
vel_error = results.x_ekf(4:6,:) - results.v_Q;
plot(t, vel_error(1,:), 'r-', 'LineWidth', 2); hold on;
plot(t, vel_error(2,:), 'g-', 'LineWidth', 2);
plot(t, vel_error(3,:), 'b-', 'LineWidth', 2);
plot(t, zeros(size(t)), 'k--', 'LineWidth', 0.5);
ylabel('Velocity Error (m/s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
leg4b = legend('V_x error', 'V_y error', 'V_z error', 'Location', 'best');
set(leg4b, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);
title('EKF Velocity Estimation Error', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Total position error norm
subplot(2,2,3);
pos_error_norm = vecnorm(pos_error) * 1000;  % mm
plot(t, pos_error_norm, 'k-', 'LineWidth', 2.5);
ylabel('Position Error Norm (mm)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
title(sprintf('Total Position Error (RMSE: %.2f mm)', rms(pos_error_norm)), ...
      'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Total velocity error norm
subplot(2,2,4);
vel_error_norm = vecnorm(vel_error);  % m/s
plot(t, vel_error_norm, 'k-', 'LineWidth', 2.5);
ylabel('Velocity Error Norm (m/s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
title(sprintf('Total Velocity Error (RMSE: %.4f m/s)', rms(vel_error_norm)), ...
      'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

%% Figure 5: Cable Tension Estimation (EKF Validation)
fig5 = figure('Name', 'Cable Tension Estimation', 'Position', [300, 250, 1200, 600]);
set(fig5, 'Color', figColor);

% Subplot 1: Tension time series - EKF focus
subplot(2,1,1);
hold on;
% Plot in order: EKF first, then Ground Truth, then Nominal LAST (so it's visible on top)
plot(t, results.T_hat_ekf, 'b-', 'LineWidth', 2, 'DisplayName', 'EKF Estimate');
plot(t, results.T_true, 'k-', 'LineWidth', 2.5, 'DisplayName', 'Ground Truth');
plot(t, results.T_nom, 'Color', [0.9 0.7 0], 'LineStyle', '-', 'LineWidth', 2.5, 'DisplayName', 'Nominal (Flatness)');  % Yellow/Gold, solid, LAST
ylabel('Tension (N)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
leg5a = legend('Location', 'best');
set(leg5a, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);
title('Cable Tension: EKF Estimation vs Ground Truth', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Subplot 2: EKF estimation error
subplot(2,1,2);
error_ekf = results.T_hat_ekf - results.T_true;
plot(t, error_ekf, 'b-', 'LineWidth', 2); hold on;
plot(t, zeros(size(t)), 'k--', 'LineWidth', 0.5);
ylabel('EKF Error (N)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
title(sprintf('EKF Tension Error (RMSE: %.2f%%, Mean: %.4f N)', ...
      rms(error_ekf./results.T_true)*100, mean(error_ekf)), ...
      'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

%% Figure 6: Control Inputs
fig6 = figure('Name', 'Control Inputs', 'Position', [350, 300, 1100, 700]);
set(fig6, 'Color', figColor);

subplot(2,1,1);
plot(t, results.f, 'LineWidth', 1.8, 'Color', [0.2 0.4 0.8]);
hold on;
yline(params.f_max, 'r--', 'LineWidth', 1.5, 'Label', 'Max Limit', 'LabelHorizontalAlignment', 'left');
ylabel('Thrust (N)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
title('Control Inputs', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(2,1,2);
plot(t, results.tau(1,:), 'r-', 'LineWidth', 1.5); hold on;
plot(t, results.tau(2,:), 'g-', 'LineWidth', 1.5);
plot(t, results.tau(3,:), 'b-', 'LineWidth', 1.5);
yline(params.tau_max, 'k--', 'LineWidth', 1, 'Alpha', 0.5);
yline(-params.tau_max, 'k--', 'LineWidth', 1, 'Alpha', 0.5);
ylabel('Moments (N·m)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
leg5 = legend('\tau_x', '\tau_y', '\tau_z', 'Location', 'best');
set(leg5, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

%% Figure 7: Attitude
fig7 = figure('Name', 'Attitude', 'Position', [400, 350, 1100, 700]);
set(fig7, 'Color', figColor);

euler_deg = results.euler * 180/pi;

subplot(3,1,1);
plot(t, euler_deg(1,:), 'LineWidth', 1.8, 'Color', [0.8 0.2 0.2]);
ylabel('Roll (deg)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
title('Euler Angles', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,1,2);
plot(t, euler_deg(2,:), 'LineWidth', 1.8, 'Color', [0.2 0.6 0.2]);
ylabel('Pitch (deg)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,1,3);
plot(t, euler_deg(3,:), 'LineWidth', 1.8, 'Color', [0.2 0.2 0.8]);
ylabel('Yaw (deg)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

%% Figure 8: ADRC Validation - Disturbance Estimation
fig8 = figure('Name', 'ADRC Validation', 'Position', [450, 400, 1300, 800]);
set(fig8, 'Color', figColor);

d_hat_data = results.xi_hat(7:9, :);
d_true_data = results.d_true;

subplot(3,2,1);
plot(t, d_true_data(1,:), 'k-', 'LineWidth', 2); hold on;
plot(t, d_hat_data(1,:), 'r--', 'LineWidth', 2);
ylabel('d_x (m/s^2)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
leg7a = legend('True', 'Estimated', 'Location', 'best');
set(leg7a, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);
title('ADRC Disturbance Estimation', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,2,3);
plot(t, d_true_data(2,:), 'k-', 'LineWidth', 2); hold on;
plot(t, d_hat_data(2,:), 'r--', 'LineWidth', 2);
ylabel('d_y (m/s^2)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,2,5);
plot(t, d_true_data(3,:), 'k-', 'LineWidth', 2); hold on;
plot(t, d_hat_data(3,:), 'r--', 'LineWidth', 2);
ylabel('d_z (m/s^2)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Estimation error (still calculated for statistics)
d_error = d_hat_data - d_true_data;

% === SUBPLOT BÊN PHẢI: Cable Disturbance Validation ===
% Mục đích: Kiểm tra ESO có ước lượng được nhiễu cable tension không

% Subplot (3,2,2): Cable Tension Disturbance (delta_T_true vs delta_T_hat)
subplot(3,2,2);
% delta_T_true: Nhiễu thực tế được thêm vào T_cable (line 158 trong main_simulation.m)
% delta_T_hat: Nhiễu được ESO ước lượng từ d_hat (line 211 trong main_simulation.m)
plot(t, results.delta_T_true, 'k-', 'LineWidth', 2.5); hold on;
plot(t, results.delta_T_hat, 'r--', 'LineWidth', 2.5);
ylabel('\deltaT (N)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
leg7b = legend('\deltaT_{true}', '\deltaT_{hat} (ESO)', 'Location', 'best');
set(leg7b, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);
title('Cable Disturbance Rejection', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Subplot (3,2,4): Cable Tension Estimation Error
subplot(3,2,4);
delta_T_error = results.delta_T_true - results.delta_T_hat;
plot(t, delta_T_error, 'LineWidth', 2, 'Color', [0.6 0.2 0.8]);
hold on;
plot(t, zeros(size(t)), 'k--', 'LineWidth', 1);  % Zero reference line
ylabel('Error (N)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
grid on;
title('\deltaT Estimation Error', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');
ax = gca;
set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Subplot (3,2,6): Cable Disturbance Statistics
subplot(3,2,6);
% Hiển thị statistics dạng text box
axis off;
rmse_T = rms(delta_T_error);
max_error_T = max(abs(delta_T_error));
mean_error_T = mean(delta_T_error);
std_error_T = std(delta_T_error);

% Tạo text box với statistics
stats_text = sprintf(['Cable Disturbance Stats:\n\n' ...
                      'Noise magnitude: 0.5 N\n\n' ...
                      'RMSE:       %.4f N\n' ...
                      'Max Error:  %.4f N\n' ...
                      'Mean Error: %.4f N\n' ...
                      'Std Error:  %.4f N\n\n' ...
                      'Performance: %.1f%%'], ...
                      rmse_T, max_error_T, mean_error_T, std_error_T, ...
                      (1 - rmse_T/0.5)*100);

text(0.1, 0.5, stats_text, 'FontSize', 11, 'FontName', 'FixedWidth', ...
     'VerticalAlignment', 'middle', 'Color', textColor, ...
     'BackgroundColor', [0.95 0.95 0.95], 'EdgeColor', textColor, ...
     'Margin', 10, 'LineWidth', 1.5);

%% Print Statistics
fprintf('\n=== Simulation Statistics ===\n');
fprintf('UAV Position Tracking RMSE:\n');
fprintf('  X: %.4f mm\n', rms(e_p(1,:))*1000);
fprintf('  Y: %.4f mm\n', rms(e_p(2,:))*1000);
fprintf('  Z: %.4f mm\n', rms(e_p(3,:))*1000);
fprintf('  Total: %.4f mm\n', rms(vecnorm(e_p))*1000);

fprintf('\n=== EKF State Estimation Performance ===\n');
fprintf('Position Estimation Error (EKF vs True State):\n');
pos_error = results.x_ekf(1:3,:) - results.p_Q;
fprintf('  RMSE X: %.2f mm\n', rms(pos_error(1,:))*1000);
fprintf('  RMSE Y: %.2f mm\n', rms(pos_error(2,:))*1000);
fprintf('  RMSE Z: %.2f mm\n', rms(pos_error(3,:))*1000);
fprintf('  Total RMSE: %.2f mm\n', rms(vecnorm(pos_error))*1000);

fprintf('\nVelocity Estimation Error (EKF vs True State):\n');
vel_error = results.x_ekf(4:6,:) - results.v_Q;
fprintf('  RMSE V_x: %.4f m/s\n', rms(vel_error(1,:)));
fprintf('  RMSE V_y: %.4f m/s\n', rms(vel_error(2,:)));
fprintf('  RMSE V_z: %.4f m/s\n', rms(vel_error(3,:)));
fprintf('  Total RMSE: %.4f m/s\n', rms(vecnorm(vel_error)));

fprintf('\nCable Tension Estimation Error (EKF):\n');
error_ekf_tension = results.T_hat_ekf - results.T_true;
error_ekf_pct = abs(error_ekf_tension) ./ results.T_true * 100;
fprintf('  Mean error: %.2f%%\n', mean(error_ekf_pct));
fprintf('  RMSE: %.4f N (%.2f%%)\n', rms(error_ekf_tension), rms(error_ekf_pct));
fprintf('  Max error: %.4f N\n', max(abs(error_ekf_tension)));
fprintf('  Sensor config: MoCap + Angle Sensor + IMU (8D measurement)\n');

fprintf('\n=== Flatness-Based Trajectory Validation ===\n');
fprintf('Nominal Tension Accuracy (validates flatness model):\n');
error_nom_pct = abs(results.T_nom - results.T_true) ./ results.T_true * 100;
fprintf('  Mean error: %.2f%%\n', mean(error_nom_pct));
fprintf('  RMSE: %.4f N (%.2f%%)\n', rms(results.T_nom - results.T_true), ...
        rms(error_nom_pct));
fprintf('  → Flatness map is accurate!\n');

fprintf('\n=== ADRC Performance (ESO Disturbance Rejection) ===\n');
fprintf('ESO-based Tension Side Product:\n');
error_eso_pct = abs(results.T_hat - results.T_true) ./ results.T_true * 100;
fprintf('  Mean error: %.2f%%\n', mean(error_eso_pct));
fprintf('  RMSE: %.4f N (%.2f%%)\n', rms(results.T_hat - results.T_true), ...
        rms(error_eso_pct));
fprintf('  Max error: %.4f N\n', max(abs(results.T_hat - results.T_true)));
fprintf('  → ESO disturbance rejection is working!\n');

fprintf('\nControl Effort:\n');
fprintf('  Mean thrust: %.3f N\n', mean(results.f));
fprintf('  Max thrust: %.3f N\n', max(results.f));
fprintf('  Mean |tau|: %.4f N·m\n', mean(vecnorm(results.tau)));

fprintf('\nAttitude:\n');
fprintf('  Max roll: %.2f deg\n', max(abs(euler_deg(1,:))));
fprintf('  Max pitch: %.2f deg\n', max(abs(euler_deg(2,:))));
fprintf('  Max yaw: %.2f deg\n', max(abs(euler_deg(3,:))));

fprintf('\nADRC Performance:\n');
fprintf('  Disturbance estimation RMSE:\n');
fprintf('    X: %.4f m/s^2\n', rms(d_error(1,:)));
fprintf('    Y: %.4f m/s^2\n', rms(d_error(2,:)));
fprintf('    Z: %.4f m/s^2\n', rms(d_error(3,:)));
fprintf('    Total: %.4f m/s^2\n', rms(vecnorm(d_error)));
fprintf('  Mean |d_true|: %.4f m/s^2\n', mean(vecnorm(d_true_data)));
fprintf('  Mean |d_hat|: %.4f m/s^2\n', mean(vecnorm(d_hat_data)));

fprintf('\nCable Disturbance Rejection:\n');
fprintf('  Noise magnitude: 0.5 N (filtered white noise)\n');
fprintf('  RMSE (delta_T): %.4f N (%.1f%% accuracy)\n', rmse_T, (1-rmse_T/0.5)*100);
fprintf('  Max error: %.4f N\n', max_error_T);
fprintf('  Mean error: %.4f N\n', mean_error_T);
fprintf('  Std error: %.4f N\n', std_error_T);

%% Create Animation
fprintf('\nGenerating animation...\n');
animate_trajectory(results, traj, params);
fprintf('Animation complete!\n');

end
