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

function diagnose_ekf(results, params)
%% EKF Diagnostic Analysis
% Purpose: Understand why EKF performance is poor
%
% This script plots:
%   1. State estimation errors (position, velocity, tension, cable direction)
%   2. Innovation sequence (should be zero-mean white noise if filter is optimal)
%   3. Covariance evolution (check if filter is overconfident or underconfident)
%   4. Measurement residuals

t = results.t;

% Define styling
figColor = [1 1 1];
axColor = [1 1 1];
textColor = [0 0 0];
gridColor = [0.85 0.85 0.85];

%% Figure 1: State Estimation Errors
fig1 = figure('Name', 'EKF State Estimation Errors', 'Position', [100, 100, 1400, 900]);
set(fig1, 'Color', figColor);

% Position errors
subplot(3,3,1);
pos_error = results.x_ekf(1:3,:) - results.p_Q;
plot(t, pos_error(1,:)*1000, 'LineWidth', 2);
ylabel('X error (mm)', 'Color', textColor, 'FontWeight', 'bold');
grid on; title('Position Estimation Error', 'Color', textColor, 'FontWeight', 'bold');
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,3,4);
plot(t, pos_error(2,:)*1000, 'LineWidth', 2);
ylabel('Y error (mm)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,3,7);
plot(t, pos_error(3,:)*1000, 'LineWidth', 2);
ylabel('Z error (mm)', 'Color', textColor, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Velocity errors
subplot(3,3,2);
vel_error = results.x_ekf(4:6,:) - results.v_Q;
plot(t, vel_error(1,:), 'LineWidth', 2);
ylabel('V_x error (m/s)', 'Color', textColor, 'FontWeight', 'bold');
grid on; title('Velocity Estimation Error', 'Color', textColor, 'FontWeight', 'bold');
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,3,5);
plot(t, vel_error(2,:), 'LineWidth', 2);
ylabel('V_y error (m/s)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,3,8);
plot(t, vel_error(3,:), 'LineWidth', 2);
ylabel('V_z error (m/s)', 'Color', textColor, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Tension error (main interest!)
subplot(3,3,3);
T_error = results.x_ekf(7,:) - results.T_true;
plot(t, T_error, 'LineWidth', 2.5, 'Color', [0.8 0.2 0.2]);
hold on;
plot(t, zeros(size(t)), 'k--', 'LineWidth', 1);
ylabel('Tension error (N)', 'Color', textColor, 'FontWeight', 'bold');
grid on; title('Tension Estimation Error', 'Color', textColor, 'FontWeight', 'bold');
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Cable direction errors
subplot(3,3,6);
% Compute true cable direction from results
q_true = zeros(3, length(t));
for i = 1:length(t)
    cable_vec = results.p_Q(:,i) - results.p_L(:,i);
    q_true(:,i) = cable_vec / norm(cable_vec);
end
q_error = results.x_ekf(8:10,:) - q_true;
plot(t, vecnorm(q_error), 'LineWidth', 2);
ylabel('||q error||', 'Color', textColor, 'FontWeight', 'bold');
grid on; title('Cable Direction Error', 'Color', textColor, 'FontWeight', 'bold');
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Statistics box
subplot(3,3,9);
axis off;
rmse_pos = rms(vecnorm(pos_error));
rmse_vel = rms(vecnorm(vel_error));
rmse_T = rms(T_error);
rmse_q = rms(vecnorm(q_error));

stats_text = sprintf(['EKF Estimation RMSE:\n\n' ...
                      'Position:  %.2f mm\n' ...
                      'Velocity:  %.4f m/s\n' ...
                      'Tension:   %.4f N (%.1f%%)\n' ...
                      'Cable dir: %.4f\n\n' ...
                      'Initial T: %.4f N\n' ...
                      'True T avg: %.4f N'], ...
                      rmse_pos*1000, rmse_vel, rmse_T, ...
                      rmse_T/mean(results.T_true)*100, rmse_q, ...
                      results.x_ekf(7,1), mean(results.T_true));

text(0.1, 0.5, stats_text, 'FontSize', 11, 'FontName', 'FixedWidth', ...
     'VerticalAlignment', 'middle', 'Color', textColor, ...
     'BackgroundColor', [0.95 0.95 0.95], 'EdgeColor', textColor, ...
     'Margin', 10, 'LineWidth', 1.5);

%% Figure 2: Innovation Analysis
fig2 = figure('Name', 'EKF Innovation Sequence', 'Position', [150, 150, 1200, 700]);
set(fig2, 'Color', figColor);

% Compute innovation (measurement residual)
% z = [p_measured; theta; phi]
% z_pred would need to be saved in the main loop, for now approximate:
innovation = zeros(5, length(t));
for i = 1:length(t)
    % Position innovation
    innovation(1:3, i) = results.z_measured(1:3, i) - results.x_ekf(1:3, i);

    % Angle innovation
    q_ekf = results.x_ekf(8:10, i);
    theta_ekf = acos(q_ekf(3));
    phi_ekf = atan2(q_ekf(2), q_ekf(1));
    innovation(4, i) = results.z_measured(4, i) - theta_ekf;
    innovation(5, i) = results.z_measured(5, i) - phi_ekf;

    % Wrap phi innovation
    if innovation(5, i) > pi
        innovation(5, i) = innovation(5, i) - 2*pi;
    elseif innovation(5, i) < -pi
        innovation(5, i) = innovation(5, i) + 2*pi;
    end
end

% Plot innovations
subplot(3,2,1);
plot(t, innovation(1,:)*1000, 'LineWidth', 1.5); hold on;
plot(t, zeros(size(t)), 'k--', 'LineWidth', 1);
ylabel('X innov (mm)', 'Color', textColor, 'FontWeight', 'bold');
title('Innovation Sequence (should be zero-mean)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,2,3);
plot(t, innovation(2,:)*1000, 'LineWidth', 1.5); hold on;
plot(t, zeros(size(t)), 'k--', 'LineWidth', 1);
ylabel('Y innov (mm)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,2,5);
plot(t, innovation(3,:)*1000, 'LineWidth', 1.5); hold on;
plot(t, zeros(size(t)), 'k--', 'LineWidth', 1);
ylabel('Z innov (mm)', 'Color', textColor, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,2,2);
plot(t, innovation(4,:)*180/pi, 'LineWidth', 1.5); hold on;
plot(t, zeros(size(t)), 'k--', 'LineWidth', 1);
ylabel('\theta innov (deg)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

subplot(3,2,4);
plot(t, innovation(5,:)*180/pi, 'LineWidth', 1.5); hold on;
plot(t, zeros(size(t)), 'k--', 'LineWidth', 1);
ylabel('\phi innov (deg)', 'Color', textColor, 'FontWeight', 'bold');
xlabel('Time (s)', 'Color', textColor, 'FontWeight', 'bold');
grid on;
ax = gca; set(ax, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'GridColor', gridColor);

% Statistics
subplot(3,2,6);
axis off;
innov_stats = sprintf(['Innovation Statistics:\n\n' ...
                       'Mean (should be ~0):\n' ...
                       '  pos: [%.2f, %.2f, %.2f] mm\n' ...
                       '  angles: [%.2f, %.2f] deg\n\n' ...
                       'Std Dev:\n' ...
                       '  pos: [%.2f, %.2f, %.2f] mm\n' ...
                       '  angles: [%.2f, %.2f] deg'], ...
                       mean(innovation(1,:))*1000, mean(innovation(2,:))*1000, mean(innovation(3,:))*1000, ...
                       mean(innovation(4,:))*180/pi, mean(innovation(5,:))*180/pi, ...
                       std(innovation(1,:))*1000, std(innovation(2,:))*1000, std(innovation(3,:))*1000, ...
                       std(innovation(4,:))*180/pi, std(innovation(5,:))*180/pi);

text(0.1, 0.5, innov_stats, 'FontSize', 10, 'FontName', 'FixedWidth', ...
     'VerticalAlignment', 'middle', 'Color', textColor, ...
     'BackgroundColor', [0.95 0.95 0.95], 'EdgeColor', textColor, ...
     'Margin', 10, 'LineWidth', 1.5);

%% Print Console Diagnostics
fprintf('\n=== EKF Diagnostic Analysis ===\n');
fprintf('Initial State:\n');
fprintf('  T_init: %.4f N (true: %.4f N, error: %.4f N)\n', ...
        results.x_ekf(7,1), results.T_true(1), results.x_ekf(7,1) - results.T_true(1));

fprintf('\nEstimation Errors (RMSE):\n');
fprintf('  Position: %.2f mm\n', rmse_pos*1000);
fprintf('  Velocity: %.4f m/s\n', rmse_vel);
fprintf('  Tension: %.4f N (%.1f%% of mean true tension)\n', rmse_T, rmse_T/mean(results.T_true)*100);
fprintf('  Cable direction: %.4f\n', rmse_q);

fprintf('\nInnovation Statistics (should be zero-mean):\n');
fprintf('  Position mean: [%.3f, %.3f, %.3f] mm\n', ...
        mean(innovation(1,:))*1000, mean(innovation(2,:))*1000, mean(innovation(3,:))*1000);
fprintf('  Angle mean: [%.3f, %.3f] deg\n', ...
        mean(innovation(4,:))*180/pi, mean(innovation(5,:))*180/pi);

fprintf('\nPotential Issues:\n');
if abs(results.x_ekf(7,1) - results.T_true(1)) > 0.1
    fprintf('  ⚠ Large initial tension error (%.4f N)\n', results.x_ekf(7,1) - results.T_true(1));
end
if rmse_T > 0.05
    fprintf('  ⚠ High tension estimation RMSE\n');
end
if abs(mean(innovation(4,:))) > 0.01 || abs(mean(innovation(5,:))) > 0.01
    fprintf('  ⚠ Innovation not zero-mean (filter may be biased)\n');
end

end
