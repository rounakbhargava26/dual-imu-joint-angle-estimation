clc; clear; close all;

% Serial Setup
teensyObj = serialport('COM11', 115200);
configureTerminator(teensyObj, "LF");

% Link Lengths
L1 = 1;
L2 = 1;

% Config 
N_CAL = 20;

% Quaternion helpers
qmul  = @(p,q) [ p(1)*q(1)-p(2)*q(2)-p(3)*q(3)-p(4)*q(4), ...
                  p(1)*q(2)+p(2)*q(1)+p(3)*q(4)-p(4)*q(3), ...
                  p(1)*q(3)-p(2)*q(4)+p(3)*q(1)+p(4)*q(2), ...
                  p(1)*q(4)+p(2)*q(3)-p(3)*q(2)+p(4)*q(1) ];
qconj = @(q) [q(1), -q(2), -q(3), -q(4)];

% CALIBRATION 
fprintf('\nPlace both links in the REFERENCE POSE (0 degrees between them).\n');
input('Press Enter to calibrate...');
flush(teensyObj);

q1_accum = zeros(1,4);  q1_sign_ref = [];
q2_accum = zeros(1,4);  q2_sign_ref = [];
n = 0;

while n < N_CAL
    fromTeensy = readline(teensyObj);
    quat = str2double(split(fromTeensy, ','));
    if numel(quat) < 8 || any(isnan(quat)), continue; end

    q1 = [quat(4), quat(1), quat(2), quat(3)];
    q2 = [quat(8), quat(5), quat(6), quat(7)];
    if norm(q1) < 0.5 || norm(q2) < 0.5, continue; end
    q1 = q1 / norm(q1);
    q2 = q2 / norm(q2);

    % Sign-resolve so NLERP average is valid
    if isempty(q1_sign_ref), q1_sign_ref = q1;
    elseif dot(q1, q1_sign_ref) < 0, q1 = -q1; end

    if isempty(q2_sign_ref), q2_sign_ref = q2;
    elseif dot(q2, q2_sign_ref) < 0, q2 = -q2; end

    q1_accum = q1_accum + q1;
    q2_accum = q2_accum + q2;
    n = n + 1;
end

% NLERP average -> reference quaternions (used for invariant deltas)
q1_ref = q1_accum / norm(q1_accum);   
q2_ref = q2_accum / norm(q2_accum);

% Rotation matrices at calibration pose (used for Rrel formula)
R1_cal = quat2rotm(q1_ref);
R2_cal = quat2rotm(q2_ref);

fprintf('Calibration done over %d frames. R1_cal and R2_cal recorded.\n\n', N_CAL);

% JOINT AXIS — average N_CAL frames for a stable axis estimate
fprintf('Now rotate link 2 a few degrees in the POSITIVE direction.\n');
input('Press Enter when held there...');
flush(teensyObj);

axis_accum = zeros(1,3);
n_ax = 0;

while n_ax < N_CAL
    fromTeensy = readline(teensyObj);
    quat_ax = str2double(split(fromTeensy, ','));
    if numel(quat_ax) < 8 || any(isnan(quat_ax)), continue; end

    q1_ax = [quat_ax(4), quat_ax(1), quat_ax(2), quat_ax(3)];
    q2_ax = [quat_ax(8), quat_ax(5), quat_ax(6), quat_ax(7)];
    if norm(q1_ax) < 0.5 || norm(q2_ax) < 0.5, continue; end
    q1_ax = q1_ax / norm(q1_ax);
    q2_ax = q2_ax / norm(q2_ax);

    % Sign-resolve against calibration references
    if dot(q1_ax, q1_ref) < 0, q1_ax = -q1_ax; end
    if dot(q2_ax, q2_ref) < 0, q2_ax = -q2_ax; end

    % Invariant-delta approach to get a clean relative nudge quaternion
    dq1_ax = qmul(qconj(q1_ref), q1_ax);
    dq2_ax = qmul(qconj(q2_ref), q2_ax);
    q_rn   = qmul(qconj(dq1_ax), dq2_ax);
    q_rn   = q_rn / norm(q_rn);

    vec = q_rn(2:4);
    if norm(vec) > 1e-6
        axis_accum = axis_accum + vec / norm(vec);
        n_ax = n_ax + 1;
    end
end

if norm(axis_accum) > 1e-6
    joint_axis = (axis_accum / norm(axis_accum))';   % 3×1 column
else
    joint_axis = [0; 0; 1];
end
fprintf('Joint axis captured (averaged): [%.3f, %.3f, %.3f]\n\n', ...
        joint_axis(1), joint_axis(2), joint_axis(3));

% FIGURE SETUP
% Colour palette
CLR_BG      = [0.10 0.10 0.14];   
CLR_GRID    = [0.22 0.22 0.28];   
CLR_LINK1   = [0.25 0.72 0.98];   
CLR_LINK2   = [0.98 0.45 0.25];   
CLR_JOINT   = [1.00 0.90 0.20];   
CLR_ARC     = [0.55 0.98 0.55];   
CLR_LABEL   = [1.00 0.90 0.20];   
CLR_ANGLE   = [0.55 0.98 0.55];   
CLR_HTM     = [0.75 0.88 1.00];   
CLR_HTMHEAD = [0.50 0.65 0.85];   

hFig = figure('Position', [50 50 1200 560], ...
              'Color', CLR_BG, ...
              'Name', 'IMU Joint Angle + HTM', ...
              'NumberTitle', 'off');

% Left panel 
ax1 = subplot(1, 2, 1);
set(ax1, ...
    'Color',          CLR_BG, ...
    'XColor',         CLR_GRID, ...
    'YColor',         CLR_GRID, ...
    'GridColor',      CLR_GRID, ...
    'GridAlpha',      0.6, ...
    'XLim', [-2 2],   'YLim', [-2 2], ...
    'DataAspectRatio', [1 1 1], ...
    'Box', 'on', 'XGrid', 'on', 'YGrid', 'on');
hold(ax1, 'on');
xlabel(ax1, 'X  (m)', 'Color', [0.70 0.70 0.70], 'FontSize', 11, 'FontWeight', 'normal');
ylabel(ax1, 'Y  (m)', 'Color', [0.70 0.70 0.70], 'FontSize', 11, 'FontWeight', 'normal');
title(ax1, 'Simulation of Planar Links', ...
    'Color', [0.90 0.90 0.90], 'FontSize', 13, 'FontWeight', 'bold');

% Origin dot
plot(ax1, 0, 0, 'o', 'MarkerSize', 6, ...
    'MarkerFaceColor', [0.5 0.5 0.5], 'MarkerEdgeColor', 'none');

% Links
h1      = plot(ax1, [0 0], [0 0], '-', ...
               'Color', CLR_LINK1, 'LineWidth', 4);
h2      = plot(ax1, [0 0], [0 0], '-', ...
               'Color', CLR_LINK2, 'LineWidth', 4);

% Joint
h_joint = plot(ax1, 0, 0, 'o', 'MarkerSize', 12, ...
               'MarkerFaceColor', CLR_JOINT, 'MarkerEdgeColor', 'none');

% Tip dot
h_tip   = plot(ax1, 0, 0, 'o', 'MarkerSize', 8, ...
               'MarkerFaceColor', CLR_LINK2, 'MarkerEdgeColor', 'none');

% Arc
h_arc   = plot(ax1, NaN, NaN, '-', 'Color', CLR_ARC, 'LineWidth', 1.8);

% Angle label 
h_angle_label = text(ax1, 0.15, 0.12, '', ...
    'FontSize', 12, 'FontWeight', 'bold', ...
    'Color',           CLR_LABEL, ...
    'HorizontalAlignment', 'center', ...
    'BackgroundColor', [0.10 0.10 0.14 0.75], ...  
    'EdgeColor',       CLR_LABEL, ...
    'Margin', 4, 'LineStyle', '-', 'LineWidth', 1);

% Right panel
ax2 = subplot(1, 2, 2);
set(ax2, 'Color', CLR_BG, 'Visible', 'off', 'XLim', [0 1], 'YLim', [0 1]);

% θ readout
text(ax2, 0.05, 0.94, 'JOINT ANGLE', ...
    'FontSize', 13, 'Color', [0.55 0.55 0.55], ...
    'FontName', 'Courier', 'FontWeight', 'bold');
hInfoAngle = text(ax2, 0.05, 0.84, '\theta = 0.00°', ...
    'FontSize', 18, 'FontWeight', 'bold', 'Color', CLR_ANGLE);

% HTM header + matrix
text(ax2, 0.05, 0.62, 'HOMOGENEOUS TRANSFORM  H  (4x4)', ...
    'FontSize', 13, 'Color', CLR_HTMHEAD, ...
    'FontName', 'Courier', 'FontWeight', 'bold');
hInfoHTM = text(ax2, 0.05, 0.54, '', ...
    'FontSize', 13, 'FontName', 'Courier', ...
    'VerticalAlignment', 'top', 'Color', CLR_HTM);

% MAIN LOOP
t0          = tic;
panel_count = 0;        
PANEL_EVERY = 8;        

while ishandle(hFig)
    flush(teensyObj);
    fromTeensy = readline(teensyObj);
    quat = str2double(split(fromTeensy, ','));
    if length(quat) ~= 8 || any(isnan(quat))
        continue;
    end

    % Extract + normalize quaternions
    q1 = [quat(4), quat(1), quat(2), quat(3)];
    q2 = [quat(8), quat(5), quat(6), quat(7)];
    q1 = q1 / norm(q1);
    q2 = q2 / norm(q2);

    % Sign-resolve against calibration references 
    if dot(q1, q1_ref) < 0, q1 = -q1; end
    if dot(q2, q2_ref) < 0, q2 = -q2; end

% INVARIANT ANGLE
    dq1   = qmul(qconj(q1_ref), q1);
    dq2   = qmul(qconj(q2_ref), q2);
    q_rel = qmul(qconj(dq1), dq2);
    q_rel = q_rel / norm(q_rel);

    % Signed angle projected onto joint axis
    theta_rad = 2 * atan2(dot(q_rel(2:4), joint_axis), q_rel(1));
    theta_deg = rad2deg(theta_rad);

% HTM  (Homogeneous Transformation Matrix)
    Rrel = quat2rotm(q_rel);

    % HTM: translation is tip of link 2 expressed in link-1 frame
    t = Rrel * [0; 0; L2];
    H = [Rrel, t; 0 0 0 1];

% 2D SIMULATION
    theta1 = 0;
    theta2 = theta_rad;   
    
    x1 = L1 * cos(theta1);
    y1 = L1 * sin(theta1);
    x2 = x1 - L2 * cos(theta1 + theta2);
    y2 = y1 - L2 * sin(theta1 + theta2);

    % Update links
    set(h1,      'XData', [0 x1],   'YData', [0 y1]);
    set(h2,      'XData', [x1 x2],  'YData', [y1 y2]);
    set(h_joint, 'XData', x1,       'YData', y1);
    set(h_tip,   'XData', x2,       'YData', y2);

    % Angle arc between the two links 
    ARC_R = 0.25;
    if abs(theta_rad) > deg2rad(1)
        arc_t   = linspace(0, theta_rad, max(abs(round(theta_deg)), 12));
        arc_x   = x1 + ARC_R * cos(pi + arc_t);   
        arc_y   = y1 + ARC_R * sin(pi + arc_t);
        set(h_arc, 'XData', arc_x, 'YData', arc_y);
    else
        set(h_arc, 'XData', NaN, 'YData', NaN);
    end

    % Angle label
    dir1 = [x1, y1];          dir1 = dir1 / max(norm(dir1), 1e-9);
    dir2 = [x2-x1, y2-y1];    dir2 = dir2 / max(norm(dir2), 1e-9);
    bis  = dir1 + dir2;
    if norm(bis) > 1e-6
        bis = bis / norm(bis);
    else
        bis = [0, 1];          
    end
    LABEL_R = 0.45;            
    lx = x1 + LABEL_R * bis(1);
    ly = y1 + LABEL_R * bis(2);
    set(h_angle_label, ...
        'Position', [lx, ly, 0], ...
        'String',   sprintf(' %+.1f° ', theta_deg));

% RIGHT PANEL
    panel_count = panel_count + 1;
    if panel_count >= PANEL_EVERY
        panel_count = 0;

        set(hInfoAngle, 'String', sprintf('\\theta = %+.2f°', theta_deg));

        set(hInfoHTM, 'String', sprintf( ...
            ['%+8.4f  %+8.4f  %+8.4f  %+8.4f\n' ...
             '%+8.4f  %+8.4f  %+8.4f  %+8.4f\n' ...
             '%+8.4f  %+8.4f  %+8.4f  %+8.4f\n' ...
             '%+8.4f  %+8.4f  %+8.4f  %+8.4f'], H'));
    end

    drawnow limitrate;
end