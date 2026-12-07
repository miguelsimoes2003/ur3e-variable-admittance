% =========================================================================
% section_5_2_1_wn_variation.m
% Thesis Section 5.2.1 -- natural frequency (wn) sweep, single axis
%
% Generates : Figure_5_2_1_Recovery_{Y,Z,Rx,Rz} and Figure_5_2_1_Stability_Limit_{Y,Z,Rx,Rz}
%             (Appendix A)
% Data read : data/raw/Wn_Testes/<pos>_RecoveryTest_Wn_<axis>_K<K>_Wn<wn>_Xi<xi>.csv
%             (recorded with src/apps/Limit_testing_Wn_HandForce.cpp)
% Outputs   : matlab/figures/sec_5_2_1/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================


% =========================================================================
% SCRIPT: Section 5.2.1 - Step Recovery Response (Window Extended to 5.0s)
% Uses Knee-Point Detection to align release precisely at t = 0.
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

% -------------------------------------------------------------------------
% 1. USER CONFIGURATION
% -------------------------------------------------------------------------
data_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Wn_Testes');  % Folder containing CSV test files
axis_list       = {'Rx', 'Rz', 'Y', 'Z'};   % all axes are processed in one run
wn_range        = 1:10;         % Evaluated natural frequencies
recovery_window = 5.0;          % Extended window to 5.0s
prompt_time     = 7.0;          % Time when release prompt appeared [s]
dt_nom          = 0.002;        % 500 Hz RTDE loop period
noise_highpass  = true;         % remove slow motion (moving mean 0.25 s) before computing the velocity std

out_dir = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_2_1');   % figures go to a folder next to this script
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

for ia = 1:numel(axis_list)          % every axis in one run, so all figures share the same style
    target_axis = axis_list{ia};
    fprintf('--- Axis %s ---\n', target_axis);
    % Axis labels and unit mappings
    if ismember(target_axis, {'Rx', 'Ry', 'Rz'})
        pos_col   = sprintf('Actual_%s', target_axis);
        vel_col   = sprintf('Actual_V%s', target_axis);
        trq_col   = sprintf('Torque_%s', target_axis);
        pos_unit  = '[rad]';
        vel_unit  = '[rad/s]';
        pos_label = sprintf('Orientation Tracking Error %s', target_axis);
    else
        pos_col   = sprintf('Actual_%s', target_axis);
        vel_col   = sprintf('Actual_V%s', target_axis);
        trq_col   = sprintf('Force_%s', target_axis);
        pos_unit  = '[m]';
        vel_unit  = '[m/s]';
        pos_label = sprintf('Position Tracking Error %s', target_axis);
    end

    % -------------------------------------------------------------------------
    % 2. FIGURE 1: RECOVERY TRANSIENT (0 to 5.0s)
    % -------------------------------------------------------------------------
    fig1 = figure('Name', 'Section 5.2.1 - Recovery Response Time', ...
                  'Position', [60, 80, 1350, 550], 'Color', 'w');

    ax1 = subplot(1, 2, 1); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
    ax2 = subplot(1, 2, 2); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');

    colors = turbo(length(wn_range));

    std_norm = nan(1, length(wn_range));
    std_high = nan(1, length(wn_range));
    count_norm = 0;
    count_high = 0;

    for i = 1:length(wn_range)
        wn = wn_range(i);
        col = colors(i, :);
    
        % --- (a) Normal Inertia ---
        fn_norm = find_csv(data_folder, 'NormalInercia', target_axis, wn);
        if ~isempty(fn_norm)
            T_n = readtable(fn_norm);
            [t_rel, p_rel, v_ss] = extract_recovery_knee_point(T_n, pos_col, vel_col, dt_nom, prompt_time, recovery_window);
            if ~isempty(t_rel)
                plot(ax1, t_rel, p_rel, 'Color', col, 'LineWidth', 1.4, ...
                     'DisplayName', sprintf('\\omega_n = %d rad/s', wn));
                count_norm = count_norm + 1;
            end
            if ~isempty(v_ss), std_norm(i) = std(jitter_only(v_ss, noise_highpass, dt_nom)); end
        end
    
        % --- (b) High Inertia ---
        fn_high = find_csv(data_folder, 'HighInercia', target_axis, wn);
        if ~isempty(fn_high)
            T_h = readtable(fn_high);
            [t_rel, p_rel, v_ss] = extract_recovery_knee_point(T_h, pos_col, vel_col, dt_nom, prompt_time, recovery_window);
            if ~isempty(t_rel)
                plot(ax2, t_rel, p_rel, 'Color', col, 'LineWidth', 1.4, ...
                     'DisplayName', sprintf('\\omega_n = %d rad/s', wn));
                count_high = count_high + 1;
            end
            if ~isempty(v_ss), std_high(i) = std(jitter_only(v_ss, noise_highpass, dt_nom)); end
        end
    end

    % Set reference line at equilibrium (0)
    yline(ax1, 0, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Reference (0)');
    yline(ax2, 0, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Reference (0)');

    xlabel(ax1, 'Time [s]', 'FontWeight', 'bold');
    ylabel(ax1, sprintf('%s %s', pos_label, pos_unit), 'FontWeight', 'bold');
    title(ax1, sprintf('(a) Normal Configuration (%d curves)', count_norm), 'FontSize', 11, 'FontWeight', 'bold');
    xlim(ax1, [0, recovery_window]);

    xlabel(ax2, 'Time [s]', 'FontWeight', 'bold');
    ylabel(ax2, sprintf('%s %s', pos_label, pos_unit), 'FontWeight', 'bold');
    title(ax2, sprintf('(b) High Inertia Configuration (%d curves)', count_high), 'FontSize', 11, 'FontWeight', 'bold');
    xlim(ax2, [0, recovery_window]);
    legend(ax2, 'Location', 'southeast', 'NumColumns', 2, 'FontSize', 8);

    sgtitle(fig1, sprintf('Recovery Step Response for %s Across Natural Frequencies (\\omega_n)', target_axis), ...
            'FontSize', 13, 'FontWeight', 'bold');
    thesis_save(fig1, fullfile(out_dir, sprintf('Figure_5_2_1_Recovery_%s.png', target_axis)), 17, 'legend', 'shared', 'ncol', 6);
    % -------------------------------------------------------------------------
    % 3. FIGURE 2: UPPER STABILITY LIMIT (VELOCITY NOISE)
    % -------------------------------------------------------------------------
    fig2 = figure('Name', 'Section 5.2.1 - Velocity noise at rest', ...
                  'Position', [100, 100, 1050, 720], 'Color', 'w');

    % Top Subplot: Steady-state Velocity Ripple
    subplot(2, 1, 1); hold on; grid on; box on;
    rep_wns = [2, 4, 6, 8, 10];
    c_rep = lines(length(rep_wns));

    for k = 1:length(rep_wns)
        wn_val = rep_wns(k);
        f_rep = find_csv(data_folder, 'HighInercia', target_axis, wn_val);
        if ~isempty(f_rep)
            Tk = readtable(f_rep);
            t_all = get_time_series(Tk, dt_nom);
            v_all = Tk.(vel_col);
        
            % Extract last 2.5 seconds (quiescent resting state)
            mask_tail = t_all >= (t_all(end) - 2.5);
            t_plot = t_all(mask_tail) - (t_all(end) - 2.5);
            v_plot = v_all(mask_tail);
        
            plot(t_plot, v_plot, 'Color', c_rep(k, :), 'LineWidth', 1.1, ...
                 'DisplayName', sprintf('\\omega_n = %d rad/s', wn_val));
        end
    end
    title(sprintf('Velocity at rest, last 2.5 s (%s, high-inertia pose)', target_axis), ...
          'FontSize', 11, 'FontWeight', 'bold');
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel(sprintf('Velocity %s', vel_unit), 'FontWeight', 'bold');
    xlim([0, 2.5]);
    legend('Location', 'northeast', 'NumColumns', length(rep_wns));

    % Bottom Subplot: Standard Deviation vs Wn
    subplot(2, 1, 2); hold on; grid on; box on;

    % Neutral marker of the omega_n values at which chatter was observed DURING THE PUSH
    % (Rx, high-inertia pose, and guidance Trial 5). The noise at rest plotted here does
    % NOT show a sharp limit, so the band is not labelled as an instability region.
    % (Revision 02/11/2026, following the supervisor's feedback, item M2.)
    y_top = max([std_norm, std_high]) * 1.3;
    if isnan(y_top) || y_top <= 0, y_top = 1; end
    fill([7.8, 10.2, 10.2, 7.8], [0, 0, 1, 1] * y_top, [0.92, 0.92, 0.92], ...
         'EdgeColor', 'none', 'DisplayName', '\omega_n \geq 8 rad/s: chatter observed during the push');

    plot(wn_range, std_norm, 'o-', 'Color', [0.00, 0.45, 0.74], 'LineWidth', 2, ...
         'MarkerSize', 6, 'DisplayName', 'Normal-inertia pose');
    plot(wn_range, std_high, 's--', 'Color', [0.85, 0.33, 0.10], 'LineWidth', 2, ...
         'MarkerSize', 6, 'DisplayName', 'High-inertia pose');

    title(sprintf('Velocity noise at rest vs. \\omega_n (%s, last 1.5 s, slow motion removed)', target_axis), ...
          'FontSize', 11, 'FontWeight', 'bold');
    xlabel('\omega_n [rad/s]', 'FontWeight', 'bold');
    ylabel(sprintf('Std. dev. of velocity %s', vel_unit), 'FontWeight', 'bold');
    xticks(wn_range);
    xlim([0.5, 10.5]);

    max_std = max([std_norm, std_high]);
    if ~isnan(max_std) && max_std > 0, ylim([0, max_std * 1.3]); end
    legend('Location', 'northwest');

    sgtitle(fig2, sprintf('Velocity noise at rest against the natural frequency (%s)', target_axis), ...
            'FontSize', 13, 'FontWeight', 'bold');
    thesis_save(fig2, fullfile(out_dir, sprintf('Figure_5_2_1_Stability_Limit_%s.png', target_axis)), 14, 'legend', 'below');
    fprintf('Processing complete. Figures saved in "%s".\n', out_dir);

end   % axis loop

% =========================================================================
% LOCAL HELPER FUNCTIONS
% =========================================================================

function [t_out, p_out, v_ss] = extract_recovery_knee_point(T, p_col, v_col, dt_nom, prompt_time, window_sec)
    t_out = []; p_out = []; v_ss = [];
    vars = T.Properties.VariableNames;
    if ~ismember(p_col, vars), return; end
    
    t = get_time_series(T, dt_nom);
    p = T.(p_col);
    
    % 1. Remove steady-state reference offset (equilibrium at trial end)
    n_tail = min(round(1.5 / dt_nom), length(p));
    p_eq = mean(p(end - n_tail + 1 : end));
    err = p - p_eq;
    
    % 2. Look in the window around prompt time (6.8s to 9.0s)
    idx_start = max(1, find(t >= (prompt_time - 0.2), 1, 'first'));
    idx_end   = min(length(t), find(t >= (prompt_time + 2.0), 1, 'first'));
    
    sub_err = err(idx_start:idx_end);
    
    % Identify the hold peak deflection in this window
    [max_val, local_peak_idx] = max(abs(sub_err));
    peak_idx = idx_start + local_peak_idx - 1;
    
    % 3. Knee Point Criterion:
    % Find where the displacement drops by 1.5% from the peak towards 0
    drop_threshold = 0.985 * max_val;
    knee_rel = find(abs(err(peak_idx:idx_end)) <= drop_threshold, 1, 'first');
    
    if isempty(knee_rel)
        rel_idx = peak_idx;
    else
        rel_idx = peak_idx + knee_rel - 1;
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
    % 4. Segment window of length 'window_sec' (5.0s)
    dt_act = mean(diff(t));
    if isnan(dt_act) || dt_act <= 0, dt_act = dt_nom; end
    
    n_pts = min(round(window_sec / dt_act), length(t) - rel_idx);
    end_idx = rel_idx + n_pts;
    
    t_out = t(rel_idx:end_idx) - t(rel_idx);
    p_out = err(rel_idx:end_idx);
    
    % 5. Extract quiet post-recovery velocity for noise analysis
    if ismember(v_col, vars)
        v_data = T.(v_col);
        v_ss = v_data(end - n_tail + 1 : end);
    end
end

function fpath = find_csv(folder, prefix, axis_name, wn)
    fpath = '';
    pat1 = fullfile(folder, sprintf('%s_*_%s_*Wn%d_*.csv', prefix, axis_name, wn));
    pat2 = fullfile(folder, '**', sprintf('%s_*_%s_*Wn%d_*.csv', prefix, axis_name, wn));
    d = [dir(pat1); dir(pat2)];
    
    for k = 1:length(d)
        tokens = regexp(d(k).name, 'Wn(\d+)', 'tokens');
        if ~isempty(tokens) && str2double(tokens{1}{1}) == wn
            fpath = fullfile(d(k).folder, d(k).name);
            return;
        end
    end
end

function t = get_time_series(T, dt_nom)
    vars = T.Properties.VariableNames;
    idx = find(contains(lower(vars), 'time'), 1);
    if ~isempty(idx)
        t = T{:, idx};
    else
        t = (0:height(T)-1)' * dt_nom;
    end
end

function v = jitter_only(v, on, dt)
% Removes the slow motion (moving mean over 0.25 s) so that only the jitter remains.
    if on
        v = v - movmean(v, max(3, round(0.25 / dt)));
    end
end
