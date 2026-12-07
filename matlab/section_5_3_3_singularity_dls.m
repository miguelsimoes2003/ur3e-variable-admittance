% =========================================================================
% section_5_3_3_singularity_dls.m
% Thesis Section 5.3.3 -- admittance near a singularity, DLS damping
%
% Generates : Figure_5_3_3_Singularity_DLS_Analysis (Fig. 5.16)
% Data read : data/raw/Singularity_Tests/NormalInercia_Teste_Singularidade_DLS_perfect.csv
%             (recorded with src/apps/Test_singularity.cpp)
% Outputs   : matlab/figures/sec_5_3_3/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.3.3 - Singularity DLS Double-Cycle Figure
% Uses w_threshold = 0.02 (chosen in preliminary tests, Section 3.2.1)
% Revised 02/11/2026: panel (a) line order/styles; neutral shading in (b).
% Revised 04/12/2026: legends of (a) and (d) moved outside the axes (they covered the data).
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

csv_file = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Singularity_Tests', 'NormalInercia_Teste_Singularidade_DLS_perfect.csv');
out_dir  = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_3_3');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

dt_nom      = 0.002;
w_threshold = 0.02;  % chosen in preliminary (unlogged) tests, see Section 3.2.1
lambda_max  = 0.10;

T = readtable(csv_file);

t = get_col(T, 'Time_s_');
if all(t == 0), t = get_col(T, 'Time(s)'); end
if all(t == 0), t = get_col(T, 'Time'); end
if all(t == 0), t = (0:height(T)-1)' * dt_nom; end

% Cartesian deviations [cm]
err_x = (get_col(T, 'Actual_X') - get_col(T, 'Target_X')) * 1e2;
err_y = (get_col(T, 'Actual_Y') - get_col(T, 'Target_Y')) * 1e2;
err_z = (get_col(T, 'Actual_Z') - get_col(T, 'Target_Z')) * 1e2;
pos_dev_norm = sqrt(err_x.^2 + err_y.^2 + err_z.^2);

% Static deflection expected from the virtual spring, ||F|| / K_p [cm] (K_p = 200 N/m in Test_singularity.cpp)
Kp_test = 200;
F_norm  = sqrt(get_col(T, 'CorrectedForce_X').^2 + get_col(T, 'CorrectedForce_Y').^2 + get_col(T, 'CorrectedForce_Z').^2);
spring_defl = F_norm / Kp_test * 1e2;

% Manipulability and dynamic damping
manip = get_col(T, 'manipulability');
if all(manip == 0), manip = get_col(T, 'Manipulability'); end

lambda = zeros(size(manip));
sing_active = manip < w_threshold;
lambda(sing_active) = lambda_max * (1.0 - (manip(sing_active) / w_threshold));
lambda(lambda < 0) = 0;

% Joint velocities
q_dot = zeros(height(T), 6);
for j = 1:6
    % logged joint speeds: Act_Qd_0..5 (measured); fall back to the commanded ones
    val = get_col(T, sprintf('Act_Qd_%d', j-1));
    if all(val == 0), val = get_col(T, sprintf('Cmd_Qd_%d', j-1)); end
    if all(val == 0), val = get_col(T, sprintf('qd%d', j-1)); end
    if all(val == 0), warning('Joint speed column for joint %d not found.', j); end
    q_dot(:, j) = val;
end
qd_clamp = 3.0;   % joint speed clamp used in Test_singularity.cpp (max_joint_vel)

% -------------------------------------------------------------------------
% PLOT
% -------------------------------------------------------------------------
fig = figure('Name', 'Singularity Mitigation via Dynamic DLS', ...
             'Position', [60, 40, 1150, 880], 'Color', 'w');

% (a) Cartesian Drift
ax1 = subplot(4, 1, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
% Revision 02/11/2026: ||e|| is drawn first (thick, light grey) and the components on top,
% with different line styles, so that e_x (first push) and e_z (second push) are no longer
% hidden under the norm when one component dominates.
plot(ax1, t, pos_dev_norm, '-', 'Color', [0.70 0.70 0.70], 'LineWidth', 1.6, 'DisplayName', '||e||');
plot(ax1, t, spring_defl, ':', 'Color', [0.20 0.20 0.20], 'LineWidth', 1.4, 'DisplayName', '||F|| / K_p');
plot(ax1, t, err_x, '-',  'Color', [0.00 0.45 0.74], 'LineWidth', 1.2, 'DisplayName', 'e_x');
plot(ax1, t, err_y, '--', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.2, 'DisplayName', 'e_y');
plot(ax1, t, err_z, '-.', 'Color', [0.47 0.67 0.19], 'LineWidth', 1.2, 'DisplayName', 'e_z');
yline(ax1, 0, 'k--', 'HandleVisibility', 'off');
ylabel(ax1, 'Deviation [cm]', 'FontWeight', 'bold');
title(ax1, '(a) Deviation from the reference (components and norm) and spring deflection ||F||/K_p', 'FontWeight', 'bold');
legend(ax1, 'Location', 'eastoutside', 'NumColumns', 1);   % Revision 04/12/2026: outside, it covered e_x and ||F||/K_p
uistack(findobj(ax1, 'DisplayName', '||e||'), 'bottom');   % norm behind the components

% (b) Manipulability
ax2 = subplot(4, 1, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
t_lim = [t(1), t(end)];
fill(ax2, [t_lim(1), t_lim(2), t_lim(2), t_lim(1)], [0, 0, w_threshold, w_threshold], ...
     [0.93, 0.93, 0.93], 'EdgeColor', 'none', 'DisplayName', sprintf('w < %.2f (DLS damping > 0)', w_threshold));
plot(ax2, t, manip, 'Color', [0.0, 0.45, 0.74], 'LineWidth', 1.6, 'DisplayName', 'Manipulability w');
yline(ax2, w_threshold, ':r', sprintf('w_{threshold} = %.2f', w_threshold), ...
      'LineWidth', 1.4, 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
ylabel(ax2, 'Index w', 'FontWeight', 'bold');
title(ax2, '(b) Manipulability w = \surd|det(J J^T)|  (shaded: DLS active, w < 0.02)', 'FontWeight', 'bold');
ylim(ax2, [0, 0.022]);
legend(ax2, 'Location', 'northeast', 'FontSize', 8);

% (c) Dynamic Damping Factor
ax3 = subplot(4, 1, 3); hold(ax3, 'on'); grid(ax3, 'on'); box(ax3, 'on');
plot(ax3, t, lambda, 'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.8, 'DisplayName', '\lambda(w)');
yline(ax3, lambda_max, ':k', '\lambda_{max} = 0.10', 'LineWidth', 1.2, ...
      'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
ylabel(ax3, 'Damping \lambda', 'FontWeight', 'bold');
title(ax3, '(c) DLS damping factor \lambda(w)', 'FontWeight', 'bold');
ylim(ax3, [-0.01, lambda_max * 1.25]);
legend(ax3, 'Location', 'northeast', 'FontSize', 8);

% (d) Joint Velocities
ax4 = subplot(4, 1, 4); hold(ax4, 'on'); grid(ax4, 'on'); box(ax4, 'on');
j_colors = lines(6);
for j = 1:6
    plot(ax4, t, q_dot(:, j), 'Color', j_colors(j, :), 'LineWidth', 1.1, ...
         'DisplayName', sprintf('Joint %d', j));
end
yline(ax4,  qd_clamp, '--r', sprintf('+%.1f rad/s (clamp)', qd_clamp), 'LineWidth', 1.2, ...
      'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
yline(ax4, -qd_clamp, '--r', sprintf('-%.1f rad/s (clamp)', qd_clamp), 'LineWidth', 1.2, ...
      'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
xlabel(ax4, 'Time [s]', 'FontWeight', 'bold');
ylabel(ax4, 'Speed [rad/s]', 'FontWeight', 'bold');
title(ax4, sprintf('(d) Measured joint velocities (clamp \\pm%.1f rad/s in this test)', qd_clamp), 'FontWeight', 'bold');
ylim(ax4, [-1.15, 1.15] * qd_clamp);
legend(ax4, 'Location', 'eastoutside', 'NumColumns', 1);   % Revision 04/12/2026: outside, it covered the joint speeds

linkaxes([ax1, ax2, ax3, ax4], 'x');
xlim(ax1, [t(1), t(end)]);

sgtitle(fig, 'Approach to the elbow singularity with the manipulability-dependent DLS', ...
        'FontSize', 12, 'FontWeight', 'bold');

legend(ax2, 'off'); legend(ax3, 'off');   % single-series panels: the y label is enough
thesis_save(fig, fullfile(out_dir, 'Figure_5_3_3_Singularity_DLS_Analysis.png'), 17, 'legend', 'right');   % legends outside on the right; all four panels get the same width
function vec = get_col(T, col_name)
    vars = T.Properties.VariableNames;
    if ismember(col_name, vars)
        vec = T.(col_name);
    else
        clean_target = regexprep(col_name, '[^a-zA-Z0-9]', '');
        matched = false;
        for i = 1:length(vars)
            if strcmpi(regexprep(vars{i}, '[^a-zA-Z0-9]', ''), clean_target)
                vec = T{:, i};
                matched = true;
                break;
            end
        end
        if ~matched, vec = zeros(height(T), 1); end
    end
end