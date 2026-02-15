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

function animate_trajectory(results, traj, params)
%% Animate UAV-Payload trajectory with professional styling
% Creates a smooth animation of the quadrotor carrying the payload

% Styling
figColor = [1 1 1];
axColor = [1 1 1];
textColor = [0 0 0];
gridColor = [0.85 0.85 0.85];

% Animation parameters
skip = 20;  % Frame skip for smoother playback (1 = show every frame)
speed = 0.5;  % Playback speed multiplier

% Extract data
t = results.t;
p_Q = results.p_Q;  % Actual UAV position
p_L = results.p_L;  % Actual payload position (from dynamics simulation)
n_steps = length(t);

% Create figure
fig = figure('Name', 'UAV-Payload Animation', 'Position', [100, 100, 1200, 800]);
set(fig, 'Color', figColor);
set(fig, 'InvertHardcopy', 'off');  % Preserve colors when saving

%% Main animation subplot
subplot(1, 2, 1);
ax_main = gca;
set(ax_main, 'Color', axColor, 'XColor', textColor, 'YColor', textColor, 'ZColor', textColor);
set(gcf, 'Color', figColor);  % Ensure figure background is white

% Plot full trajectories (reference paths)
plot3(p_L(1,:), p_L(2,:), p_L(3,:), 'b-', 'LineWidth', 0.5, 'Color', [0.5 0.5 1, 0.1]);
hold on;
plot3(p_Q(1,:), p_Q(2,:), p_Q(3,:), 'r--', 'LineWidth', 1.5, 'Color', [1 0.5 0.5, 0.1]);

% Initialize animated objects
h_quad = plot3(p_Q(1,1), p_Q(2,1), p_Q(3,1), 'ro', 'MarkerSize', 18, ...
                'LineWidth', 3, 'MarkerFaceColor', 'r');
h_load = plot3(p_L(1,1), p_L(2,1), p_L(3,1), 'bs', 'MarkerSize', 15, ...
               'LineWidth', 3, 'MarkerFaceColor', 'b');
h_cable = plot3([p_L(1,1), p_Q(1,1)], [p_L(2,1), p_Q(2,1)], ...
                [p_L(3,1), p_Q(3,1)], 'k-', 'LineWidth', 2);

% Trail behind (recent history) - INCREASED to show motion clearly
trail_length = 200;  % Longer trail to see movement better
h_trail_Q = plot3(p_Q(1,1), p_Q(2,1), p_Q(3,1), 'r-', 'LineWidth', 2.5);  % Thicker, more visible
h_trail_L = plot3(p_L(1,1), p_L(2,1), p_L(3,1), 'b-', 'LineWidth', 2.5);  % Thicker, more visible

% Mark start and end
plot3(p_L(1,1), p_L(2,1), p_L(3,1), 'go', 'MarkerSize', 12, 'LineWidth', 2, 'MarkerFaceColor', 'g');
plot3(p_L(1,end), p_L(2,end), p_L(3,end), 'mo', 'MarkerSize', 12, 'LineWidth', 2, 'MarkerFaceColor', 'm');

grid on;
set(ax_main, 'GridColor', gridColor, 'GridAlpha', 0.5);
axis equal;
xlabel('X (m)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
ylabel('Y (m)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
zlabel('Z (m)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
title('UAV-Payload Animation', 'Color', textColor, 'FontSize', 13, 'FontWeight', 'bold');

leg_main = legend('Payload Path (ref)', 'Quadrotor Path (ref)', 'Quadrotor', 'Payload', ...
                  'Cable', 'Quad Trail (actual)', 'Load Trail (actual)', 'Start', 'End', ...
                  'Location', 'northeast');
set(leg_main, 'Color', [1 1 1], 'EdgeColor', textColor, 'TextColor', textColor);
set(leg_main, 'FontSize', 8);  % Smaller font for cleaner look

view(45, 30);
set(ax_main, 'FontSize', 10);

% Ensure white background for 3D plot (must be set AFTER view())
set(ax_main, 'Color', [1 1 1]);
set(ax_main, 'XColor', [0 0 0], 'YColor', [0 0 0], 'ZColor', [0 0 0]);
set(gcf, 'Color', [1 1 1]);

% Add time text
h_time = text(min(p_L(1,:)), max(p_L(2,:)), max(p_L(3,:))*1.1, ...
              sprintf('t = %.2f s', 0), 'FontSize', 12, 'FontWeight', 'bold', ...
              'Color', textColor, 'BackgroundColor', [1 1 1 0.7], 'EdgeColor', textColor);

%% Side view subplots showing XY and XZ projections
subplot(2, 2, 2);
ax_xy = gca;
set(ax_xy, 'Color', axColor, 'XColor', textColor, 'YColor', textColor);
set(gcf, 'Color', figColor);  % Ensure white background

plot(p_L(1,:), p_L(2,:), 'b-', 'LineWidth', 0.5, 'Color', [0.5 0.5 1, 0.1]); hold on;
plot(p_Q(1,:), p_Q(2,:), 'r--', 'LineWidth', 0.5, 'Color', [1 0.5 0.5, 0.1]);
h_quad_xy = plot(p_Q(1,1), p_Q(2,1), 'ro', 'MarkerSize', 12, 'LineWidth', 2, 'MarkerFaceColor', 'r');
h_load_xy = plot(p_L(1,1), p_L(2,1), 'bs', 'MarkerSize', 10, 'LineWidth', 2, 'MarkerFaceColor', 'b');
h_trail_xy_Q = plot(p_Q(1,1), p_Q(2,1), 'r-', 'LineWidth', 2.5);
h_trail_xy_L = plot(p_L(1,1), p_L(2,1), 'b-', 'LineWidth', 2.5);

grid on;
set(ax_xy, 'GridColor', gridColor);
xlabel('X (m)', 'Color', textColor, 'FontSize', 10, 'FontWeight', 'bold');
ylabel('Y (m)', 'Color', textColor, 'FontSize', 10, 'FontWeight', 'bold');
title('Top View (XY)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
axis equal;
set(ax_xy, 'FontSize', 9);

% Ensure white background (set AFTER axis equal)
set(ax_xy, 'Color', [1 1 1], 'XColor', [0 0 0], 'YColor', [0 0 0]);

subplot(2, 2, 4);
ax_xz = gca;
set(ax_xz, 'Color', axColor, 'XColor', textColor, 'YColor', textColor);
set(gcf, 'Color', figColor);  % Ensure white background

plot(p_L(1,:), p_L(3,:), 'b-', 'LineWidth', 0.5, 'Color', [0.5 0.5 1, 0.1]); hold on;
plot(p_Q(1,:), p_Q(3,:), 'r--', 'LineWidth', 0.5, 'Color', [1 0.5 0.5, 0.1]);
h_quad_xz = plot(p_Q(1,1), p_Q(3,1), 'ro', 'MarkerSize', 12, 'LineWidth', 2, 'MarkerFaceColor', 'r');
h_load_xz = plot(p_L(1,1), p_L(3,1), 'bs', 'MarkerSize', 10, 'LineWidth', 2, 'MarkerFaceColor', 'b');
h_cable_xz = plot([p_L(1,1), p_Q(1,1)], [p_L(3,1), p_Q(3,1)], 'k-', 'LineWidth', 2);
h_trail_xz_Q = plot(p_Q(1,1), p_Q(3,1), 'r-', 'LineWidth', 2.5);
h_trail_xz_L = plot(p_L(1,1), p_L(3,1), 'b-', 'LineWidth', 2.5);

grid on;
set(ax_xz, 'GridColor', gridColor);
xlabel('X (m)', 'Color', textColor, 'FontSize', 10, 'FontWeight', 'bold');
ylabel('Z (m)', 'Color', textColor, 'FontSize', 10, 'FontWeight', 'bold');
title('Side View (XZ)', 'Color', textColor, 'FontSize', 11, 'FontWeight', 'bold');
axis equal;
set(ax_xz, 'FontSize', 9);

% Ensure white background (set AFTER axis equal)
set(ax_xz, 'Color', [1 1 1], 'XColor', [0 0 0], 'YColor', [0 0 0]);

%% Animation loop
fprintf('  Animating %d frames...\n', floor(n_steps/skip));

for i = 1:skip:n_steps
    % Check if figure still exists
    if ~isvalid(fig) || ~ishghandle(h_quad)
        warning('Animation figure was closed. Stopping animation.');
        break;
    end

    % Update 3D view
    set(h_quad, 'XData', p_Q(1,i), 'YData', p_Q(2,i), 'ZData', p_Q(3,i));
    set(h_load, 'XData', p_L(1,i), 'YData', p_L(2,i), 'ZData', p_L(3,i));
    set(h_cable, 'XData', [p_L(1,i), p_Q(1,i)], ...
                 'YData', [p_L(2,i), p_Q(2,i)], ...
                 'ZData', [p_L(3,i), p_Q(3,i)]);

    % Update trails (last N points)
    trail_start = max(1, i - trail_length);
    set(h_trail_Q, 'XData', p_Q(1,trail_start:i), ...
                   'YData', p_Q(2,trail_start:i), ...
                   'ZData', p_Q(3,trail_start:i));
    set(h_trail_L, 'XData', p_L(1,trail_start:i), ...
                   'YData', p_L(2,trail_start:i), ...
                   'ZData', p_L(3,trail_start:i));

    % Update XY view
    set(h_quad_xy, 'XData', p_Q(1,i), 'YData', p_Q(2,i));
    set(h_load_xy, 'XData', p_L(1,i), 'YData', p_L(2,i));
    set(h_trail_xy_Q, 'XData', p_Q(1,trail_start:i), 'YData', p_Q(2,trail_start:i));
    set(h_trail_xy_L, 'XData', p_L(1,trail_start:i), 'YData', p_L(2,trail_start:i));

    % Update XZ view
    set(h_quad_xz, 'XData', p_Q(1,i), 'YData', p_Q(3,i));
    set(h_load_xz, 'XData', p_L(1,i), 'YData', p_L(3,i));
    set(h_cable_xz, 'XData', [p_L(1,i), p_Q(1,i)], 'YData', [p_L(3,i), p_Q(3,i)]);
    set(h_trail_xz_Q, 'XData', p_Q(1,trail_start:i), 'YData', p_Q(3,trail_start:i));
    set(h_trail_xz_L, 'XData', p_L(1,trail_start:i), 'YData', p_L(3,trail_start:i));

    % Update time
    set(h_time, 'String', sprintf('t = %.2f s', t(i)));

    % Rotate view slightly for better visualization
    subplot(1, 2, 1);
    view_angle = 45 + 10*sin(2*pi*i/n_steps);  % Gentle rotation
    view(view_angle, 30);

    % Force draw
    drawnow;

    % Control playback speed
    pause(params.dt * skip * speed);
end

end
