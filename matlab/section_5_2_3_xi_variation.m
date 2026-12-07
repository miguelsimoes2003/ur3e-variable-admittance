% =========================================================================
% section_5_2_3_xi_variation.m
% Thesis Section 5.2.3 -- damping ratio (xi) sweep
%
% Generates : Figure_5_2_3_Full_Displacement_Timeline_<axis>, Damping_Overlay_<axis>, Damping_Metrics_<axis>
% Data read : data/raw/Xi_Teste/*_<axis>_*_Xi<100*xi>.csv
%             (recorded with src/apps/Limit_testing_K_HandForce.cpp)
% Outputs   : matlab/figures/sec_5_2_3/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.2.3 - Influence of the Damping Ratio (Xi) on Step Recovery
% Generates:
%   Figure 0: Full Displacement Timeline Over Time (Hold -> Release -> Recovery)
%   Figure 1: Aligned Recovery Step Response Overlaid Across Xi (t = 0 at release)
%   Figure 2: Peak Overshoot (%) and Settling Time (s) vs. Xi
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

% -------------------------------------------------------------------------
% 1. USER CONFIGURATION
% -------------------------------------------------------------------------
data_folder     = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Xi_Teste'); % Folder containing trial CSVs
axis_list       = {'Rx', 'Rz', 'Y', 'Z'};   % all axes are processed in one run
xi_range        = [70, 80, 85, 90, 100, 110, 120, 140]; % Evaluated Xi*100 values
prompt_time     = 7.0;        % Prompt release reference time [s]
recovery_window = 3;        % Plotted window length after release [s]
dt_nom          = 0.002;      % 500 Hz RTDE nominal timestep

out_dir = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_2_3');   % figures go to a folder next to this script
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

for ia = 1:numel(axis_list)          % every axis in one run, so all figures share the same style
    target_axis = axis_list{ia};
    fprintf('--- Axis %s ---\n', target_axis);
    % Coordinate labels and units
    if ismember(target_axis, {'Rx', 'Ry', 'Rz'})
        pos_col   = sprintf('Actual_%s', target_axis);
        pos_unit  = '[rad]';
        pos_label = sprintf('Orientation Tracking Error %s', target_axis);
    else
        pos_col   = sprintf('Actual_%s', target_axis);
        pos_unit  = '[m]';
        pos_label = sprintf('Position Tracking Error %s', target_axis);
    end

    colors = turbo(length(xi_range));
    xi_actual = xi_range / 100.0;

    % Storage for summary metrics
    overshoot_vals = nan(1, length(xi_range));
    settling_vals  = nan(1, length(xi_range));

    % -------------------------------------------------------------------------
    % 2. FIGURE 0: FULL DISPLACEMENT TIMELINE OVER TIME (RAW RUNS)
    % -------------------------------------------------------------------------
    fig0 = figure('Name', 'Section 5.2.3 - Full Displacement Timeline', ...
                  'Position', [60, 60, 1050, 520], 'Color', 'w');
    ax0 = axes('Parent', fig0); hold(ax0, 'on'); grid(ax0, 'on'); box(ax0, 'on');

    % -------------------------------------------------------------------------
    % 3. FIGURE 1: ALIGNED RECOVERY STEP RESPONSE (t = 0 AT RELEASE)
    % -------------------------------------------------------------------------
    fig1 = figure('Name', 'Section 5.2.3 - Damping Ratio Step Response', ...
                  'Position', [80, 80, 1000, 560], 'Color', 'w');
    ax1 = axes('Parent', fig1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');

    % -------------------------------------------------------------------------
    % 4. PROCESS FILES & PLOT DATA
    % -------------------------------------------------------------------------
    loaded_count = 0;

    for i = 1:length(xi_range)
        xi_int = xi_range(i);
        col = colors(i, :);
    
        fn = find_xi_csv(data_folder, target_axis, xi_int);
        if ~isempty(fn)
            T = readtable(fn);
        
            % Linestyle: Dashed for underdamped, solid for critically/overdamped
            if xi_actual(i) < 1.0
                l_style = '--';
                l_width = 1.6;
            else
                l_style = '-';
                l_width = 1.4;
            end
        
            % --- A. Plot Complete Timeline (Figure 0) ---
            [t_raw, p_raw] = extract_full_timeline(T, pos_col, dt_nom);
            if ~isempty(t_raw)
                plot(ax0, t_raw, p_raw, 'Color', col, 'LineStyle', l_style, ...
                     'LineWidth', l_width, 'DisplayName', sprintf('\\xi = %.2f', xi_actual(i)));
            end
        
            % --- B. Plot Aligned Recovery Segment (Figure 1) ---
            [t_rel, p_rel] = extract_robust_recovery(T, pos_col, dt_nom, prompt_time, recovery_window);
            if ~isempty(t_rel)
                plot(ax1, t_rel, p_rel, 'Color', col, 'LineStyle', l_style, ...
                     'LineWidth', l_width, 'DisplayName', sprintf('\\xi = %.2f', xi_actual(i)));
            
                % Compute Metrics: Overshoot and Settling Time (2% band)
                init_val = p_rel(1);
                if abs(init_val) > 1e-4
                    norm_p = p_rel / init_val;
                
                    % Overshoot: crossing below reference 0
                    min_norm = min(norm_p);
                    if min_norm < 0
                        overshoot_vals(i) = abs(min_norm) * 100.0; % in %
                    else
                        overshoot_vals(i) = 0.0;
                    end
                
                    % Settling Time (within 2% band of initial deflection)
                    settle_idx = find(abs(norm_p) > 0.02, 1, 'last');
                    if ~isempty(settle_idx) && settle_idx < length(t_rel)
                        settling_vals(i) = t_rel(settle_idx + 1);
                    else
                        settling_vals(i) = t_rel(end);
                    end
                end
                loaded_count = loaded_count + 1;
            end
        else
            fprintf('[Warning] File not found for axis %s with Xi = %d\n', target_axis, xi_int);
        end
    end

    % --- Format Figure 0 (Full Timeline) ---
    yline(ax0, 0, 'k--', 'LineWidth', 1.1, 'DisplayName', 'Reference (0)');
    xlabel(ax0, 'Time [s]', 'FontWeight', 'bold');
    ylabel(ax0, sprintf('%s %s', pos_label, pos_unit), 'FontWeight', 'bold');
    xlim(ax0, [0,12]);
    title(ax0, sprintf('Full Displacement Timeline Across Entire Trial (%s)', target_axis), ...
          'FontSize', 12, 'FontWeight', 'bold');
    legend(ax0, 'Location', 'northeast', 'FontSize', 9);
    thesis_save(fig0, fullfile(out_dir, sprintf('Figure_5_2_3_Full_Displacement_Timeline_%s.png', target_axis)), 16);
    % --- Format Figure 1 (Aligned Recovery) ---
    yline(ax1, 0, 'k--', 'LineWidth', 1.1, 'DisplayName', 'Reference (0)');
    xlabel(ax1, 'Time after release [s]', 'FontWeight', 'bold');
    ylabel(ax1, sprintf('%s %s', pos_label, pos_unit), 'FontWeight', 'bold');
    title(ax1, sprintf('Recovery after release (%s)', target_axis), ...
          'FontSize', 12, 'FontWeight', 'bold');
    xlim(ax1, [0, recovery_window]);
    legend(ax1, 'Location', 'northeast', 'FontSize', 9);
    thesis_save(fig1, fullfile(out_dir, sprintf('Figure_5_2_3_Damping_Overlay_%s.png', target_axis)), 8.5);
    % -------------------------------------------------------------------------
    % 5. FIGURE 2: PERFORMANCE METRICS (OVERSHOOT & SETTLING TIME VS Xi)
    % -------------------------------------------------------------------------
    fig2 = figure('Name', 'Section 5.2.3 - Damping Metrics Analysis', ...
                  'Position', [100, 100, 700, 800], 'Color', 'w');

    % Subplot 1: Maximum Percent Overshoot vs. Xi
    subplot(2, 1, 1); hold on; grid on; box on;
    stem(xi_actual, overshoot_vals, 'filled', 'Color', [0.85, 0.33, 0.10], 'LineWidth', 1.8, 'MarkerSize', 7);
    xline(1.0, ':k', '\xi = 1', 'LineWidth', 1.3, 'LabelOrientation', 'horizontal');
    ylabel('Overshoot OS [%]', 'FontWeight', 'bold');
    title('Overshoot vs. damping ratio', 'FontWeight', 'bold');
    xticks([0.7 0.8 0.9 1.0 1.1 1.2 1.4]);   % 0.85 omitted: its label overlaps 0.8 and 0.9 at 8.5 cm
    xlim([min(xi_actual) - 0.05, max(xi_actual) + 0.05]);
    ylim([0, max([overshoot_vals, 10]) * 1.25]);

    % Subplot 2: Settling Time (ts) vs. Xi
    subplot(2, 1, 2); hold on; grid on; box on;
    plot(xi_actual, settling_vals, 's-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 2, 'MarkerSize', 7);
    xline(1.0, ':k', '\xi = 1', 'LineWidth', 1.3, 'LabelOrientation', 'horizontal');
    xlabel('Damping Ratio \xi', 'FontWeight', 'bold');
    ylabel('Settling Time t_s (2%) [s]', 'FontWeight', 'bold');
    title('Settling time vs. damping ratio', 'FontWeight', 'bold');
    xticks([0.7 0.8 0.9 1.0 1.1 1.2 1.4]);   % 0.85 omitted: its label overlaps 0.8 and 0.9 at 8.5 cm
    xlim([min(xi_actual) - 0.05, max(xi_actual) + 0.05]);
    if max(settling_vals) > 0
        ylim([0, max(settling_vals) * 1.2]);
    end

    sgtitle(fig2, sprintf('Section 5.2.3: Quantitative Damping Analysis (%s)', target_axis), ...
            'FontSize', 13, 'FontWeight', 'bold');
    thesis_save(fig2, fullfile(out_dir, sprintf('Figure_5_2_3_Damping_Metrics_%s.png', target_axis)), 8.5);
    fprintf('Processing complete. Figures saved in "%s".\n', out_dir);
end   % axis loop

% =========================================================================
% LOCAL HELPER FUNCTIONS
% =========================================================================

function [t_out, p_out] = extract_full_timeline(T, p_col, dt_nom)
    t_out = []; p_out = [];
    vars = T.Properties.VariableNames;
    if ~ismember(p_col, vars), return; end
    
    time_idx = find(contains(lower(vars), 'time'), 1);
    if ~isempty(time_idx), t_out = T{:, time_idx};
    else, t_out = (0:height(T)-1)' * dt_nom; end
    
    p = T.(p_col);
    n_tail = min(round(1.5 / dt_nom), length(p));
    p_eq = mean(p(end - n_tail + 1 : end));
    p_out = p - p_eq;
end

function [t_out, p_out] = extract_robust_recovery(T, p_col, dt_nom, prompt_time, window_sec)
    t_out = []; p_out = [];
    vars = T.Properties.VariableNames;
    if ~ismember(p_col, vars), return; end
    
    time_idx = find(contains(lower(vars), 'time'), 1);
    if ~isempty(time_idx), t = T{:, time_idx};
    else, t = (0:height(T)-1)' * dt_nom; end
    p = T.(p_col);
    
    n_tail = min(round(1.5 / dt_nom), length(p));
    p_eq = mean(p(end - n_tail + 1 : end));
    err = p - p_eq;
    
    % Search after prompt time up to final quiescent resting window
    idx_search_start = max(1, find(t >= (prompt_time - 0.4), 1, 'first'));
    idx_search_end   = max(idx_search_start + 10, length(t) - n_tail);
    
    sub_t   = t(idx_search_start:idx_search_end);
    sub_err = err(idx_search_start:idx_search_end);
    
    dt_act = mean(diff(sub_t));
    if isnan(dt_act) || dt_act <= 0, dt_act = dt_nom; end
    
    % Compute smoothed error descent rate
    d_err = gradient(abs(sub_err), dt_act);
    smooth_span = max(5, round(0.04 / dt_act));
    d_err_smooth = movmean(d_err, smooth_span);
    
    % Find steepest descent
    [min_slope, loc_min] = min(d_err_smooth);
    peak_slope_idx = idx_search_start + loc_min - 1;
    
    % Backtrack to where descent initiates (< 6% of peak downward slope)
    slope_thresh = 0.06 * min_slope;
    rel_offset = find(d_err_smooth(1:loc_min) >= slope_thresh, 1, 'last');
    if isempty(rel_offset)
        rel_idx = max(idx_search_start, peak_slope_idx - round(0.05 / dt_act));
    else
        rel_idx = idx_search_start + rel_offset - 1;
    end
    
    % --- Release fix (30/10/2026) ------------------------------------------
    % t = 0 is the instant at which the force/torque after the dead zone
    % (CorrectedForce_<axis>) falls below 25% of its hold level (6-7 s) and
    % stays there for 0.3 s, i.e. f_e -> 0, as defined in the thesis.
    % The previous criterion is kept only as a fallback.
    f_col = sprintf('CorrectedForce_%s', erase(p_col, 'Actual_'));
    if ismember(f_col, T.Properties.VariableNames)
        dt_f   = mean(diff(t));
        w      = movmean(abs(T.(f_col)), 20);
        i_h0   = find(t >= 6.0, 1, 'first');
        i_h1   = find(t >= 7.0, 1, 'first');
        w_hold = median(w(i_h0:i_h1));
        if w_hold > 0
            n_hold  = round(0.3 / dt_f);
            sustain = movsum(double(w < 0.25 * w_hold), [0 n_hold-1]) >= n_hold;
            k = find(sustain(i_h0:end), 1, 'first');
            if ~isempty(k), rel_idx = i_h0 + k - 1; end
        end
    end
    % -------------------------------------------------------------------------
    n_pts = min(round(window_sec / dt_act), length(t) - rel_idx);
    end_idx = rel_idx + n_pts;
    
    t_out = t(rel_idx:end_idx) - t(rel_idx);
    p_out = err(rel_idx:end_idx);
end

function fpath = find_xi_csv(folder, axis_name, xi_val)
    fpath = '';
    pat = fullfile(folder, sprintf('*_%s_*_Xi%d.csv', axis_name, xi_val));
    d = dir(pat);
    if ~isempty(d)
        fpath = fullfile(d(1).folder, d(1).name);
    else
        pat_rec = fullfile(folder, '**', sprintf('*_%s_*_Xi%d.csv', axis_name, xi_val));
        d_rec = dir(pat_rec);
        if ~isempty(d_rec)
            fpath = fullfile(d_rec(1).folder, d_rec(1).name);
        end
    end
end