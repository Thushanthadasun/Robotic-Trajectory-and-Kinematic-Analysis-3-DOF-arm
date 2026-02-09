%% ROBOTIC TRAJECTORY GENERATION & KINEMATIC ANALYSIS
% Final Production Script for LinkedIn Showcase
clc; clear; close all;

% --- 1. Robot Parameters ---
L1 = 1.0; L2 = 0.5; L3 = 0.5;

% --- 2. Trajectory Timing ---
T = 20; dt = 0.05; t = 0:dt:T; n = length(t);

% --- 3. Cubic Time Scaling ---
% Ensures zero velocity at start and end for industrial safety
s_vals = 3*(t/T).^2 - 2*(t/T).^3;
theta_path = s_vals * 2 * pi;

% --- 4. Workspace Path (YZ Circle) ---
R = 0.4; x_f = 0.4; y_c = 0.5; z_c = 1.0;
x_coords = x_f * ones(size(theta_path));
y_coords = y_c + R * cos(theta_path);
z_coords = z_c + R * sin(theta_path);

% --- 5. Inverse Kinematics Engine ---
theta1 = []; theta2 = []; theta3 = []; t_valid = [];
for i = 1:n
    x = x_coords(i); y = y_coords(i); z = z_coords(i);
    r = sqrt(x^2 + y^2); z_p = z - L1;
    D = (r^2 + z_p^2 - L2^2 - L3^2) / (2 * L2 * L3);
    if abs(D) <= 1
        t3 = atan2(sqrt(1 - D^2), D);
        t2 = atan2(z_p, r) - atan2(L3*sin(t3), L2 + L3*cos(t3));
        t1 = atan2(y, x);
        theta1(end+1) = t1; theta2(end+1) = t2; theta3(end+1) = t3;
        t_valid(end+1) = t(i);
    end
end

% --- 6. Dynamics Calculation ---
q1_dot = [diff(theta1)/dt, 0];
q2_dot = [diff(theta2)/dt, 0];
q3_dot = [diff(theta3)/dt, 0];

% --- 7. Visualization Setup ---
fig = figure('Color', 'w', 'Position', [100, 100, 1200, 600]);
tlo = tiledlayout(2,2, 'Padding', 'compact');
sgtitle('High-Precision Robotic Path Tracking: 3-DOF Kinematic Analysis', 'FontSize', 14, 'FontWeight', 'bold');

% 3D View Plot
ax1 = nexttile([2 1]); 
grid on; hold on; axis equal; view(45, 20);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');

% ENHANCED MANIPULATOR VISUALIZATION
% Base platform
[X_base, Y_base, Z_base] = cylinder(0.15, 30);
Z_base = Z_base * 0.05;
h_base = surface(X_base, Y_base, Z_base, 'FaceColor', [0.3 0.3 0.3], ...
                 'EdgeColor', 'none', 'FaceAlpha', 0.9);

% Robot links with gradient blue colors
h_link1 = plot3([0 0], [0 0], [0 0], 'LineWidth', 12, 'Color', [0.2 0.4 0.8]);
h_link2 = plot3([0 0], [0 0], [0 0], 'LineWidth', 10, 'Color', [0.3 0.6 0.9]);
h_link3 = plot3([0 0], [0 0], [0 0], 'LineWidth', 8, 'Color', [0.4 0.7 1.0]);

% Joint markers with gradient colors
h_joint0 = plot3(0, 0, 0, 'o', 'MarkerSize', 16, 'MarkerFaceColor', [0.8 0.3 0.2], ...
                 'MarkerEdgeColor', 'k', 'LineWidth', 2);
h_joint1 = plot3(0, 0, 0, 'o', 'MarkerSize', 14, 'MarkerFaceColor', [0.9 0.5 0.3], ...
                 'MarkerEdgeColor', 'k', 'LineWidth', 2);
h_joint2 = plot3(0, 0, 0, 'o', 'MarkerSize', 12, 'MarkerFaceColor', [1.0 0.7 0.4], ...
                 'MarkerEdgeColor', 'k', 'LineWidth', 2);
h_joint3 = plot3(0, 0, 0, 'o', 'MarkerSize', 10, 'MarkerFaceColor', [0.2 0.8 0.3], ...
                 'MarkerEdgeColor', 'k', 'LineWidth', 2);

% Path trace
plot3(x_coords, y_coords, z_coords, 'r:', 'LineWidth', 1.5);

% Joint Positions Plot
ax2 = nexttile; hold on;
h_p1 = plot(NaN, NaN, 'b', 'LineWidth', 1.5);
h_p2 = plot(NaN, NaN, 'g', 'LineWidth', 1.5);
h_p3 = plot(NaN, NaN, 'r', 'LineWidth', 1.5);
title('Joint States (Position)'); ylabel('Rad'); grid on;
legend('\theta_1', '\theta_2', '\theta_3', 'Location', 'northeast');

% Joint Velocities Plot
ax3 = nexttile; hold on;
h_v1 = plot(NaN, NaN, 'b', 'LineWidth', 1.5);
h_v2 = plot(NaN, NaN, 'g', 'LineWidth', 1.5);
h_v3 = plot(NaN, NaN, 'r', 'LineWidth', 1.5);
title('Joint States (Velocity)'); ylabel('Rad/s'); grid on;

% --- 8. INFINITE LOOP Animation ---
fprintf('Starting infinite loop animation... (Press Ctrl+C to stop)\n');

cycle_count = 0;

while true  % Infinite loop
    cycle_count = cycle_count + 1;
    fprintf('Cycle %d running...\n', cycle_count);
    
    for i = 1:2:length(theta1)
        % Check if figure is still open
        if ~isvalid(fig)
            fprintf('Figure closed. Exiting loop.\n');
            return;
        end
        
        % Forward Kinematics for Visuals
        x1 = 0; y1 = 0; z1 = L1;
        x2 = L2*cos(theta2(i))*cos(theta1(i));
        y2 = L2*cos(theta2(i))*sin(theta1(i));
        z2 = z1 + L2*sin(theta2(i));
        x3 = x2 + L3*cos(theta2(i)+theta3(i))*cos(theta1(i));
        y3 = y2 + L3*cos(theta2(i)+theta3(i))*sin(theta1(i));
        z3 = z2 + L3*sin(theta2(i)+theta3(i));
        
        % Update Robot Links
        set(h_link1, 'XData', [0 x1], 'YData', [0 y1], 'ZData', [0 z1]);
        set(h_link2, 'XData', [x1 x2], 'YData', [y1 y2], 'ZData', [z1 z2]);
        set(h_link3, 'XData', [x2 x3], 'YData', [y2 y3], 'ZData', [z2 z3]);
        
        % Update Joint Positions
        set(h_joint0, 'XData', 0, 'YData', 0, 'ZData', 0);
        set(h_joint1, 'XData', x1, 'YData', y1, 'ZData', z1);
        set(h_joint2, 'XData', x2, 'YData', y2, 'ZData', z2);
        set(h_joint3, 'XData', x3, 'YData', y3, 'ZData', z3);
        
        % Update Graphs
        set(h_p1, 'XData', t_valid(1:i), 'YData', theta1(1:i));
        set(h_p2, 'XData', t_valid(1:i), 'YData', theta2(1:i));
        set(h_p3, 'XData', t_valid(1:i), 'YData', theta3(1:i));
        set(h_v1, 'XData', t_valid(1:i), 'YData', q1_dot(1:i));
        set(h_v2, 'XData', t_valid(1:i), 'YData', q2_dot(1:i));
        set(h_v3, 'XData', t_valid(1:i), 'YData', q3_dot(1:i));
        
        drawnow;
    end
    
    % Reset graphs at the end of each cycle
    set(h_p1, 'XData', NaN, 'YData', NaN);
    set(h_p2, 'XData', NaN, 'YData', NaN);
    set(h_p3, 'XData', NaN, 'YData', NaN);
    set(h_v1, 'XData', NaN, 'YData', NaN);
    set(h_v2, 'XData', NaN, 'YData', NaN);
    set(h_v3, 'XData', NaN, 'YData', NaN);
    
end