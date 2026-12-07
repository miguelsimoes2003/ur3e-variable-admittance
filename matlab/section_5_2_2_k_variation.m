% =========================================================================
% section_5_2_2_k_variation.m
% Thesis Section 5.2.2 -- stiffness (K) sweep and virtual-mass scaling
%
% Generates : Figure_5_2_2_Virtual_Mass_Scaling, Recovery_Step_Trans_<axis>, Recovery_Step_Rot_<axis>,
%             Velocity_Noise_Stability_Curves, Stability_Heatmaps
% Data read : data/raw/Limit_testing_K_Recovery_finalizado/*RecoveryTest_<axis>_K<K>_Wn<wn>_Xi100.csv
%             (recorded with src/apps/Limit_testing_K_HandForce.cpp, K sweep settings)
% Outputs   : matlab/figures/sec_5_2_2/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.2.2 - Virtual Mass Scaling, Stability & Step Recovery
% Generates:
%   Figure 1: Virtual Mass Scaling (Mp vs K and Mo vs Ko across Wn)
%   Figure 2: Step Recovery Transient Overlays across K and Ko (for each Wn)
%   Figure 3: Steady-State Velocity Noise Std. Dev. (Instability Boundary)
%   Figure 4: 2D Stability Heatmaps (Cartesian Velocity Noise / Chattering)
%
% File pattern matching:
%   NormalInercia_RecoveryTest_<Axis>_K<Val>_Wn<Val>_Xi100.csv
%   (e.g., NormalInercia_RecoveryTest_Rx_K1_5_Wn6_Xi100.csv)
%   (e.g., NormalInercia_RecoveryTest_Z_K2000_Wn4_Xi100.csv)
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

% -------------------------------------------------------------------------
% 1. USER CONFIGURATION
% -------------------------------------------------------------------------
data_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Limit_testing_K_Recovery_finalizado');            % Folder containing your CSV trials
out_dir     = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_2_2');   % figures go to a folder next to this script
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

dt_nom          = 0.002;      % 500 Hz RTDE loop period [s]
recovery_window = 3.5;        % Duration displayed after release [s]
quiescent_tail  = 1.5;        % Final window used for steady-state noise [s]
noise_highpass  = true;       % true: remove the slow motion (moving mean over 0.25 s) before computing sigma,
                              % so that a robot that has not yet settled (wn = 2) is not counted as chatter

% Parameter sweeps
k_trans_list = [50, 75, 100, 120, 140, 180, 200, 220, 300, 500, 700, 900, 1000, 1500, 2000];
ko_rot_list  = [1.0, 1.5, 2.0, 2.5, 3.0, 3.5, 4.0, 4.5, 6.0, 10.0, 15.0];
wn_list      = [2, 4, 6, 8];

% Select target axes to evaluate (e.g., 'Z' for translation, 'Rx' for rotation)
target_axis_p = 'Z';   % recovery plot (Figure 5.11 in the thesis uses the Z axis)
noise_axis_p  = 'X';   % axis used for the translational noise curves / heatmap (sigma_v)
target_axis_o = 'Rx';

% -------------------------------------------------------------------------
% 2. FIGURE 1: ANALYTICAL VIRTUAL MASS SCALING (M = K / Wn^2)
% -------------------------------------------------------------------------
fig1 = figure('Name', 'Section 5.2.2 - Virtual Mass Parameter Map', ...
              'Position', [60, 60, 1250, 520], 'Color', 'w');

% (a) Translational Virtual Mass
ax1_1 = subplot(1, 2, 1); hold(ax1_1, 'on'); grid(ax1_1, 'on'); box(ax1_1, 'on');
c_wn = lines(length(wn_list));

% Instability chatter boundary (e.g. M < 3 kg) and sluggish threshold (M > 40 kg)
yregion_chatter = [0, 3.5];
fill(ax1_1, [min(k_trans_list), max(k_trans_list), max(k_trans_list), min(k_trans_list)], ...
     [yregion_chatter(1), yregion_chatter(1), yregion_chatter(2), yregion_chatter(2)], ...
     [1.0, 0.88, 0.88], 'EdgeColor', 'none', 'DisplayName', 'Chatter Risk (M_p < 3.5 kg)');

k_dense = linspace(min(k_trans_list), max(k_trans_list), 300);
for j = 1:length(wn_list)
    wn = wn_list(j);
    m_calc = k_dense / (wn^2);
    plot(ax1_1, k_dense, m_calc, 'LineWidth', 1.8, 'Color', c_wn(j, :), ...
         'DisplayName', sprintf('\\omega_n = %d rad/s', wn));
end
xlabel(ax1_1, 'Virtual Stiffness K_p [N/m]', 'FontWeight', 'bold');
ylabel(ax1_1, 'Virtual Mass M_p [kg]', 'FontWeight', 'bold');
title(ax1_1, '(a) Translational Virtual Mass M_p = K_p / \omega_n^2', 'FontSize', 11, 'FontWeight', 'bold');
xlim(ax1_1, [min(k_trans_list), max(k_trans_list)]);
legend(ax1_1, 'Location', 'northwest');

% (b) Rotational Virtual Mass
ax1_2 = subplot(1, 2, 2); hold(ax1_2, 'on'); grid(ax1_2, 'on'); box(ax1_2, 'on');
ko_dense = linspace(min(ko_rot_list), max(ko_rot_list), 300);

fill(ax1_2, [min(ko_rot_list), max(ko_rot_list), max(ko_rot_list), min(ko_rot_list)], ...
     [0, 0, 0.05, 0.05], [1.0, 0.88, 0.88], 'EdgeColor', 'none', ...
     'DisplayName', 'Chatter Risk (M_o < 0.05 kg\cdotm^2)');

for j = 1:length(wn_list)
    wn = wn_list(j);
    mo_calc = ko_dense / (wn^2);
    plot(ax1_2, ko_dense, mo_calc, 'LineWidth', 1.8, 'Color', c_wn(j, :), ...
         'DisplayName', sprintf('\\omega_n = %d rad/s', wn));
end
xlabel(ax1_2, 'Rotational Stiffness K_o [Nm/rad]', 'FontWeight', 'bold');
ylabel(ax1_2, 'Virtual Inertia M_o [kg\cdotm^2]', 'FontWeight', 'bold');
title(ax1_2, '(b) Rotational Virtual Inertia M_o = K_o / \omega_n^2', 'FontSize', 11, 'FontWeight', 'bold');
xlim(ax1_2, [min(ko_rot_list), max(ko_rot_list)]);
legend(ax1_2, 'Location', 'northwest');

sgtitle(fig1, 'Section 5.2.2: Virtual Inertia Parameter Space Across Natural Frequencies', ...
        'FontSize', 13, 'FontWeight', 'bold');
thesis_save(fig1, fullfile(out_dir, 'Figure_5_2_2_Virtual_Mass_Scaling.png'), 17);
% -------------------------------------------------------------------------
% 3. LOAD DATA & COMPUTE STABILITY METRICS (TRANSLATION & ROTATION)
% -------------------------------------------------------------------------
noise_grid_p = nan(length(wn_list), length(k_trans_list));
noise_grid_o = nan(length(wn_list), length(ko_rot_list));

% Figure 2: Step Recovery Overlays for Translation across Wn
fig2_p = figure('Name', 'Translational Recovery Step Responses', ...
                'Position', [50, 50, 1300, 750], 'Color', 'w');

colors_k = turbo(length(k_trans_list));

for j = 1:length(wn_list)
    wn = wn_list(j);
    ax_sub = subplot(2, 2, j); hold(ax_sub, 'on'); grid(ax_sub, 'on'); box(ax_sub, 'on');
    
    for i = 1:length(k_trans_list)
        k_val = k_trans_list(i);
        fn = find_trial_file(data_folder, target_axis_p, k_val, wn);
        
        if ~isempty(fn)
            T = readtable(fn);
            [t_rec, p_rec, v_ss] = process_recovery(T, target_axis_p, dt_nom, recovery_window, quiescent_tail, noise_highpass);
            
            if ~isempty(t_rec)
                plot(ax_sub, t_rec, p_rec * 1e3, 'Color', colors_k(i, :), 'LineWidth', 1.2, ...
                     'DisplayName', sprintf('K = %d', k_val));
            end
        end
        % translational noise (sigma_v) taken from the noise axis (may differ from the plotted axis)
        fn_n = find_trial_file(data_folder, noise_axis_p, k_val, wn);
        if ~isempty(fn_n)
            [~, ~, v_ss] = process_recovery(readtable(fn_n), noise_axis_p, dt_nom, recovery_window, quiescent_tail, noise_highpass);
            if ~isempty(v_ss), noise_grid_p(j, i) = std(v_ss); end
        end
    end
    yline(ax_sub, 0, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    if j > 2, xlabel(ax_sub, 'Time after release [s]', 'FontWeight', 'bold'); end   % bottom row only (the label collided with the titles below)
    ylabel(ax_sub, sprintf('%s Deflection [mm]', target_axis_p), 'FontWeight', 'bold');
    title(ax_sub, sprintf('\\omega_n = %d rad/s (M_p \\in [%.1f, %.1f] kg)', ...
          wn, min(k_trans_list)/(wn^2), max(k_trans_list)/(wn^2)), 'FontWeight', 'bold');
    xlim(ax_sub, [0, recovery_window]);
    if j == 1
        legend(ax_sub, 'Location', 'northeast', 'NumColumns', 3, 'FontSize', 7);
    end
end
sgtitle(fig2_p, sprintf('Translational Recovery Transients across Stiffness K (%s Axis)', target_axis_p), ...
        'FontSize', 13, 'FontWeight', 'bold');
thesis_save(fig2_p, fullfile(out_dir, sprintf('Figure_5_2_2_Recovery_Step_Trans_%s.png', target_axis_p)), 17, 'legend', 'shared', 'ncol', 8);
% Step Recovery Overlays for Rotation across Wn
fig2_o = figure('Name', 'Rotational Recovery Step Responses', ...
                'Position', [70, 70, 1300, 750], 'Color', 'w');
colors_ko = turbo(length(ko_rot_list));

for j = 1:length(wn_list)
    wn = wn_list(j);
    ax_sub = subplot(2, 2, j); hold(ax_sub, 'on'); grid(ax_sub, 'on'); box(ax_sub, 'on');
    
    for i = 1:length(ko_rot_list)
        ko_val = ko_rot_list(i);
        fn = find_trial_file(data_folder, target_axis_o, ko_val, wn);
        
        if ~isempty(fn)
            T = readtable(fn);
            [t_rec, o_rec, vo_ss] = process_recovery(T, target_axis_o, dt_nom, recovery_window, quiescent_tail, noise_highpass);
            
            if ~isempty(t_rec)
                plot(ax_sub, t_rec, o_rec, 'Color', colors_ko(i, :), 'LineWidth', 1.2, ...
                     'DisplayName', sprintf('K_o = %.1f', ko_val));
            end
            if ~isempty(vo_ss)
                noise_grid_o(j, i) = std(vo_ss);
            end
        end
    end
    yline(ax_sub, 0, 'k--', 'LineWidth', 1.0, 'HandleVisibility', 'off');
    if j > 2, xlabel(ax_sub, 'Time after release [s]', 'FontWeight', 'bold'); end   % bottom row only (the label collided with the titles below)
    ylabel(ax_sub, sprintf('%s Deflection [rad]', target_axis_o), 'FontWeight', 'bold');
    title(ax_sub, sprintf('\\omega_n = %d rad/s (M_o \\in [%.3f, %.2f] kg\\cdotm^2)', ...
          wn, min(ko_rot_list)/(wn^2), max(ko_rot_list)/(wn^2)), 'FontWeight', 'bold');
    xlim(ax_sub, [0, recovery_window]);
    if j == 1
        legend(ax_sub, 'Location', 'northeast', 'NumColumns', 3, 'FontSize', 7);
    end
end
sgtitle(fig2_o, sprintf('Rotational Recovery Transients across Stiffness K_o (%s Axis)', target_axis_o), ...
        'FontSize', 13, 'FontWeight', 'bold');
thesis_save(fig2_o, fullfile(out_dir, sprintf('Figure_5_2_2_Recovery_Step_Rot_%s.png', target_axis_o)), 17, 'legend', 'shared', 'ncol', 6);
% -------------------------------------------------------------------------
% 4. FIGURE 3: STEADY-STATE VELOCITY NOISE VS STIFFNESS (STABILITY BOUNDARY)
% -------------------------------------------------------------------------
fig3 = figure('Name', 'Section 5.2.2 - Steady-State Noise vs Stiffness', ...
              'Position', [80, 80, 1250, 520], 'Color', 'w');

% (a) Translation Velocity Noise
subplot(1, 2, 1); hold on; grid on; box on;
markers = {'o-', 's--', '^-', 'd--'};
for j = 1:length(wn_list)
    plot(k_trans_list, noise_grid_p(j, :), markers{j}, 'LineWidth', 1.6, ...
         'MarkerSize', 5, 'DisplayName', sprintf('\\omega_n = %d rad/s', wn_list(j)));
end
xlabel('Translational Stiffness K_p [N/m]', 'FontWeight', 'bold');
ylabel('Quiescent Velocity Std. Dev. \sigma_v [m/s]', 'FontWeight', 'bold');
title(sprintf('(a) Velocity ripple along %s vs K_p', noise_axis_p), 'FontSize', 11, 'FontWeight', 'bold');
set(gca, 'XScale', 'log', 'YScale', 'log');
xticks([50, 100, 200, 500, 1000, 2000]);
xlim([40, 2500]);
legend('Location', 'northeast');

% (b) Rotational Velocity Noise
subplot(1, 2, 2); hold on; grid on; box on;
for j = 1:length(wn_list)
    plot(ko_rot_list, noise_grid_o(j, :), markers{j}, 'LineWidth', 1.6, ...
         'MarkerSize', 5, 'DisplayName', sprintf('\\omega_n = %d rad/s', wn_list(j)));
end
xlabel('Rotational Stiffness K_o [Nm/rad]', 'FontWeight', 'bold');
ylabel('Quiescent Velocity Std. Dev. \sigma_{\omega} [rad/s]', 'FontWeight', 'bold');
title(sprintf('(b) Angular velocity ripple about %s vs K_o', target_axis_o), 'FontSize', 11, 'FontWeight', 'bold');
set(gca, 'XScale', 'log', 'YScale', 'log');
xticks([1, 1.5, 2, 3, 4, 6, 10, 15]);
xlim([0.9, 17]);
legend('Location', 'northeast');

sgtitle(fig3, 'Steady-State Velocity Noise Identifying Lower Mass / Chatter Instability Limits', ...
        'FontSize', 13, 'FontWeight', 'bold');
thesis_save(fig3, fullfile(out_dir, 'Figure_5_2_2_Velocity_Noise_Stability_Curves.png'), 17);
% -------------------------------------------------------------------------
% 5. FIGURE 4: 2D STABILITY HEATMAPS (K vs. Wn)
% -------------------------------------------------------------------------
fig4 = figure('Name', 'Section 5.2.2 - 2D Stability Envelope Heatmaps', ...
              'Position', [100, 100, 1250, 480], 'Color', 'w');

% (a) Translation Heatmap
subplot(1, 2, 1);
imagesc(1:length(k_trans_list), 1:length(wn_list), noise_grid_p);
set(gca, 'YDir', 'normal');
colormap(gca, S.seq);
set(gca, 'ColorScale', 'log');   % log colour scale: a single chattering case does not hide the rest
colorbar;
xticks(1:length(k_trans_list));
xticklabels(string(k_trans_list));
xtickangle(45);
yticks(1:length(wn_list));
yticklabels(string(wn_list));
xlabel('Stiffness K_p [N/m]', 'FontWeight', 'bold');
ylabel('Natural Frequency \omega_n [rad/s]', 'FontWeight', 'bold');
title(sprintf('(a) Translation jitter \\sigma_v along %s [m/s]', noise_axis_p), 'FontWeight', 'bold');

% (b) Rotation Heatmap
subplot(1, 2, 2);
imagesc(1:length(ko_rot_list), 1:length(wn_list), noise_grid_o);
set(gca, 'YDir', 'normal');
colormap(gca, S.seq);
set(gca, 'ColorScale', 'log');   % log colour scale: a single chattering case does not hide the rest
colorbar;
xticks(1:length(ko_rot_list));
xticklabels(string(ko_rot_list));
xtickangle(45);
yticks(1:length(wn_list));
yticklabels(string(wn_list));
xlabel('Stiffness K_o [Nm/rad]', 'FontWeight', 'bold');
ylabel('Natural Frequency \omega_n [rad/s]', 'FontWeight', 'bold');
title(sprintf('(b) Rotation jitter \\sigma_{\\omega} about %s [rad/s]', target_axis_o), 'FontWeight', 'bold');

sgtitle(fig4, 'Admittance Stability Envelope: Higher Noise Denotes Low-Mass Chattering Boundaries', ...
        'FontSize', 13, 'FontWeight', 'bold');
thesis_save(fig4, fullfile(out_dir, 'Figure_5_2_2_Stability_Heatmaps.png'), 17);
fprintf('All Section 5.2.2 figures generated and saved to "%s".\n', out_dir);


% =========================================================================
% LOCAL HELPER FUNCTIONS
% =========================================================================

function fpath = find_trial_file(folder, axis_name, k_val, wn_val)
    fpath = '';
    
    % Handles integer and decimal stiffness in filenames (e.g., K1_5 vs K2000)
    if mod(k_val, 1) == 0
        k_str = sprintf('K%d', round(k_val));
    else
        k_str = sprintf('K%s', strrep(sprintf('%.1f', k_val), '.', '_'));
    end
    
    % Pattern: NormalInercia_RecoveryTest_<axis>_<k_str>_Wn<wn>_Xi100.csv
    pat1 = sprintf('*RecoveryTest_%s_%s_Wn%d_Xi100.csv', axis_name, k_str, wn_val);
    pat2 = sprintf('*RecoveryTest_%s_%s_Wn%d_*.csv', axis_name, k_str, wn_val);
    
    d = dir(fullfile(folder, pat1));
    if isempty(d)
        d = dir(fullfile(folder, '**', pat1));
    end
    if isempty(d)
        d = dir(fullfile(folder, pat2));
    end
    if isempty(d)
        d = dir(fullfile(folder, '**', pat2));
    end
    
    if ~isempty(d)
        fpath = fullfile(d(1).folder, d(1).name);
    end
end

function [t_out, p_out, v_ss] = process_recovery(T, axis_name, dt_nom, window_sec, tail_sec, highpass)
    if nargin < 6, highpass = false; end
    t_out = []; p_out = []; v_ss = [];
    vars = T.Properties.VariableNames;
    
    % Time vector
    t_idx = find(contains(lower(vars), 'time'), 1);
    if ~isempty(t_idx)
        t = T{:, t_idx};
    else
        t = (0:height(T)-1)' * dt_nom;
    end
    
    % Position / Orientation column
    pos_col = sprintf('Actual_%s', axis_name);
    if ~ismember(pos_col, vars), return; end
    p = T.(pos_col);
    
    % Velocity column
    vel_col = sprintf('Actual_V%s', axis_name);
    if ismember(vel_col, vars)
        v = T.(vel_col);
    else
        v = [0; diff(p)] ./ [dt_nom; diff(t)];
    end
    
    % Equilibrium reference from resting tail
    dt_act = mean(diff(t));
    if isnan(dt_act) || dt_act <= 0, dt_act = dt_nom; end
    n_tail = min(round(tail_sec / dt_act), length(p));
    
    p_eq = mean(p(end - n_tail + 1 : end));
    err = p - p_eq;
    
    % Extract steady-state velocity noise
    v_ss = v(end - n_tail + 1 : end);
    if highpass
        v_ss = v_ss - movmean(v_ss, max(3, round(0.25 / dt_act)));   % keep only the jitter
    end
    
    % Release detection:
    % 1. Try wrench/torque drop if column exists
    trq_candidates = {sprintf('Torque_%s', axis_name), sprintf('Force_%s', axis_name), ...
                      sprintf('CorrectedForce_%s', axis_name)};
    w_idx = find(ismember(trq_candidates, vars), 1);
    
    [~, max_disp_idx] = max(abs(err));
    rel_idx = [];
    
    if ~isempty(w_idx)
        w = abs(T.(trq_candidates{w_idx}));
        w_smooth = movmean(w, 20);
        w_peak = max(w_smooth(max(1, max_disp_idx-400) : min(length(w), max_disp_idx+400)));
        if w_peak > 0.1
            % Release fix (30/10/2026): the drop must last 0.3 s, so a momentary
            % drop inside the per-axis dead zone during the hold is not taken as
            % the release.
            below   = w_smooth(max_disp_idx:end) < 0.25 * w_peak;
            n_hold  = round(0.3 / dt_act);
            sustain = movsum(double(below), [0 n_hold-1]) >= n_hold;
            drop_idx = find(sustain, 1, 'first');
            if ~isempty(drop_idx)
                rel_idx = max_disp_idx + drop_idx - 1;
            end
        end
    end
    
    % 2. Fallback: drop in deflection from plateau
    if isempty(rel_idx)
        d_err = [0; diff(abs(err))];
        fall_idx = find(d_err(max_disp_idx:end) < -0.0005, 1, 'first');
        if ~isempty(fall_idx)
            rel_idx = max_disp_idx + fall_idx - 1;
        else
            rel_idx = max_disp_idx;
        end
    end
    
    % Segment window
    n_pts = min(round(window_sec / dt_act), length(t) - rel_idx);
    end_idx = rel_idx + n_pts;
    
    t_out = t(rel_idx:end_idx) - t(rel_idx);
    p_out = err(rel_idx:end_idx);
end