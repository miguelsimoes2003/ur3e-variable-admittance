% =========================================================================
% section_5_3_1_coupled_stiffness.m
% Thesis Section 5.3.1 -- coupled 6-DOF static compliance (Kp and Ko sweeps, no contact)
%
% Generates : Coupled_Position_Compliance_Kp, Coupled_Rotational_Compliance_Ko (rotational drift figure),
%             Position_Error_Statistics_Kp, Orientation_Error_Statistics_Ko
% Data read : data/raw/Limit_testing_Coupled/*Estatico_[op]<n>_Kp<..>_Ko<..>.csv
%             (recorded with src/apps/Limit_testing_K_ZeroForce.cpp)
% Outputs   : matlab/figures/sec_5_3_1/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Coupled Admittance Static Limit Testing
% Generates:
%   - Rotational Deflection Analysis (varying Ko, fixed Kp = 2000 N/m)
%   - Translational Deflection Analysis (varying Kp, fixed Ko = 100 Nm/rad)
%   - Statistical Error Attenuation Metrics (Mean and Std Dev vs Stiffness)
% Revision 02/11/2026:
%   - runs whose orientation error is identically zero or that last < 5 s are
%     excluded (first run at Ko = 1.8 and 2.2 Nm/rad: logging stopped, only an
%     offset torque was recorded). They used to enter the means as zeros and
%     drew a flat line at 0 in panel (a).
%   - panel (b): x label is the MEASURED torque at the TCP. No torque was applied
%     in these trials; at Ko = 1.4 Nm/rad the large values are the chatter.
%   - panel (a) plots the first valid run of each Ko.
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

data_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Limit_testing_Coupled');
out_dir     = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_3_1');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

dt_nom = 0.002; % 500 Hz RTDE loop period

files = dir(fullfile(data_folder, '*.csv'));
if isempty(files)
    files = dir(fullfile(data_folder, '**', '*.csv'));
end
if isempty(files)
    error('No CSV files found in "%s".', data_folder);
end

% -------------------------------------------------------------------------
% 1. PARSE ALL CSV FILES (Handling o, o1..o3 and p, p1..p3)
% -------------------------------------------------------------------------
trials = struct('filename', {}, 'type', {}, 'rep', {}, 'Kp', {}, 'Ko', {}, 'table', {});

for k = 1:length(files)
    fname = files(k).name;
    fpath = fullfile(files(k).folder, fname);
    
    % Matches: Estatico_([op])(\d*)_Kp([\d_]+)_Ko([\d_]+)\.csv
    pattern = 'Estatico_([op])(\d*)_Kp([\d_]+)_Ko([\d_]+)\.csv';
    tok = regexp(fname, pattern, 'tokens');
    
    if ~isempty(tok)
        t_type  = tok{1}{1}; % 'o' or 'p'
        rep_str = tok{1}{2};
        if isempty(rep_str)
            rep_id = 0; % First run (without number)
        else
            rep_id = str2double(rep_str); % 1, 2, 3
        end
        
        kp_val = str2double(strrep(tok{1}{3}, '_', '.'));
        ko_val = str2double(strrep(tok{1}{4}, '_', '.'));
        
        T = readtable(fpath);
        
        idx = length(trials) + 1;
        trials(idx).filename = fname;
        trials(idx).type     = t_type;
        trials(idx).rep      = rep_id;
        trials(idx).Kp       = kp_val;
        trials(idx).Ko       = ko_val;
        trials(idx).table    = T;
    end
end

fprintf('Parsed %d total valid static trial files.\n', length(trials));

% -------------------------------------------------------------------------
% 2. ROTATIONAL COMPLIANCE EVALUATION (Varying Ko, Fixed Kp = 2000 N/m)
% -------------------------------------------------------------------------
rot_trials = trials([trials.type] == 'o');

if ~isempty(rot_trials)
    unique_ko = unique([rot_trials.Ko]);
    n_ko = length(unique_ko);
    colors_ko = turbo(n_ko);
    
    % Metric arrays across 4 repetitions
    err_o_mean = nan(4, n_ko);
    err_o_std  = nan(4, n_ko);
    tau_mean   = nan(4, n_ko);
    tau_std    = nan(4, n_ko);
    
    fig1 = figure('Name', 'Coupled Rotational Compliance (Varying Ko)', ...
                  'Position', [50, 50, 1300, 620], 'Color', 'w');
              
    % Adjusted subplots to leave room at the bottom for the horizontal legend bar
    ax1 = subplot('Position', [0.08, 0.13, 0.40, 0.78]); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
    ax2 = subplot('Position', [0.56, 0.13, 0.40, 0.78]); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');
    
    h_plots_ko = gobjects(1, n_ko);
    legend_str_ko = cell(1, n_ko);
    
    for i = 1:n_ko
        val_ko = unique_ko(i);
        sub = rot_trials([rot_trials.Ko] == val_ko);
        col = colors_ko(i, :);
        
        first_plotted = false;
        for r = 1:length(sub)
            T = sub(r).table;
            t = get_time_series(T, dt_nom);
            
            % Orientation error components (logged relative to the reference: Target_R* = 0)
            erx = get_col(T, 'Actual_Rx') - get_col(T, 'Target_Rx');
            ery = get_col(T, 'Actual_Ry') - get_col(T, 'Target_Ry');
            erz = get_col(T, 'Actual_Rz') - get_col(T, 'Target_Rz');
            eo_norm = sqrt(erx.^2 + ery.^2 + erz.^2);
            
            % Torque components
            tx = get_col(T, 'CorrectedForce_Rx');
            ty = get_col(T, 'CorrectedForce_Ry');
            tz = get_col(T, 'CorrectedForce_Rz');
            if all(tx == 0), tx = get_col(T, 'RawForce_Rx'); end
            if all(ty == 0), ty = get_col(T, 'RawForce_Ry'); end
            if all(tz == 0), tz = get_col(T, 'RawForce_Rz'); end
            tau_norm = sqrt(tx.^2 + ty.^2 + tz.^2);
            
            % skip invalid runs (no orientation data logged, or record shorter than 5 s)
            if max(eo_norm) < 1e-4 || (t(end) - t(1)) < 5
                fprintf('Skipping invalid run: %s\n', sub(r).filename);
                continue;
            end
            
            rep_idx = min(r, 4);
            err_o_mean(rep_idx, i) = mean(eo_norm);
            err_o_std(rep_idx, i)  = std(eo_norm);
            tau_mean(rep_idx, i)   = mean(tau_norm);
            tau_std(rep_idx, i)    = std(tau_norm);
            
            % Plot representative run (rep 0 or 1)
            if ~first_plotted
                first_plotted = true;
                h_plots_ko(i) = plot(ax1, t, eo_norm, 'Color', col, 'LineWidth', 1.3);
                legend_str_ko{i} = sprintf('K_o = %.1f Nm/rad', val_ko);
            end
            
            % Plot compliance scatter
            plot(ax2, tau_norm(1:10:end), eo_norm(1:10:end), '.', 'Color', col, ...
                 'MarkerSize', 4, 'HandleVisibility', 'off');
        end
    end
    
    xlabel(ax1, 'Time [s]', 'FontWeight', 'bold');
    ylabel(ax1, 'Angular Deflection ||\Delta\theta|| [rad]', 'FontWeight', 'bold');
    title(ax1, '(a) Orientation deflection, first valid run per K_o', 'FontWeight', 'bold');
    xlim(ax1, [0, 8.0]);
    
    xlabel(ax2, 'Measured torque at the TCP ||\tau|| [Nm] (no torque applied)', 'FontWeight', 'bold');
    ylabel(ax2, 'Angular Deflection ||\Delta\theta|| [rad]', 'FontWeight', 'bold');
    title(ax2, '(b) Deflection against the measured torque, all valid runs', 'FontWeight', 'bold');
    
    % Horizontal legend positioned as a bottom bar below the subplots
    valid_h = isgraphics(h_plots_ko);
    lgd1 = legend(ax1, h_plots_ko(valid_h), legend_str_ko(valid_h), ...
                  'Orientation', 'horizontal', 'NumColumns', 5, 'FontSize', 8);
    set(lgd1, 'Position', [0.15, 0.04, 0.70, 0.09]);
    
    sgtitle(fig1, 'Coupled Rotational Compliance (Fixed K_p = 2000 N/m)', ...
            'FontSize', 13, 'FontWeight', 'bold');
    thesis_save(fig1, fullfile(out_dir, 'Coupled_Rotational_Compliance_Ko.png'), 17, 'legend', 'shared', 'ncol', 5);
    % Statistical Metrics Figure for Ko (Mean and Std Dev)
    fig_o_stats = figure('Name', 'Orientation Error Statistics vs Ko', ...
                         'Position', [100, 100, 1100, 480], 'Color', 'w');
                     
    subplot(1, 2, 1); hold on; grid on; box on;
    errorbar(unique_ko, nanmean(err_o_mean, 1), nanstd(err_o_mean, 0, 1), ...
             'bo-', 'LineWidth', 1.5, 'MarkerFaceColor', 'b', 'MarkerSize', 6);
    xlabel('Virtual Stiffness K_o [Nm/rad]', 'FontWeight', 'bold');
    ylabel('Mean Orientation Error [rad]', 'FontWeight', 'bold');
    title('(a) Mean Orientation Tracking Error vs. K_o', 'FontWeight', 'bold');
    xticks([1.4, 2, 3, 4, 5, 6.2]); xlim([1.2, 6.8]);
    
    subplot(1, 2, 2); hold on; grid on; box on;
    plot(unique_ko, nanmean(err_o_std, 1), 'bs-', 'LineWidth', 1.5, ...
         'MarkerFaceColor', 'b', 'MarkerSize', 6);
    xlabel('Virtual Stiffness K_o [Nm/rad]', 'FontWeight', 'bold');
    ylabel('Std. Dev. Orientation Error [rad]', 'FontWeight', 'bold');
    title('(b) Orientation Error Dispersion vs. K_o', 'FontWeight', 'bold');
    xticks([1.4, 2, 3, 4, 5, 6.2]); xlim([1.2, 6.8]);
    
    sgtitle(fig_o_stats, 'Orientation Tracking Error Attenuation Across Virtual Stiffness K_o', ...
            'FontSize', 12, 'FontWeight', 'bold');
    thesis_save(fig_o_stats, fullfile(out_dir, 'Orientation_Error_Statistics_Ko.png'), 17);
end

% -------------------------------------------------------------------------
% 3. TRANSLATIONAL COMPLIANCE EVALUATION (Varying Kp, Fixed Ko = 100 Nm/rad)
% -------------------------------------------------------------------------
pos_trials = trials([trials.type] == 'p');

if ~isempty(pos_trials)
    unique_kp = unique([pos_trials.Kp]);
    n_kp = length(unique_kp);
    colors_kp = turbo(n_kp);
    
    err_mean_runs = nan(4, n_kp);
    err_std_runs  = nan(4, n_kp);
    f_mean_runs   = nan(4, n_kp);
    f_std_runs    = nan(4, n_kp);
    
    fig2 = figure('Name', 'Coupled Translational Compliance (Varying Kp)', ...
                  'Position', [70, 70, 1300, 620], 'Color', 'w');
              
    ax1_p = subplot('Position', [0.08, 0.13, 0.40, 0.78]); hold(ax1_p, 'on'); grid(ax1_p, 'on'); box(ax1_p, 'on');
    ax2_p = subplot('Position', [0.56, 0.13, 0.40, 0.78]); hold(ax2_p, 'on'); grid(ax2_p, 'on'); box(ax2_p, 'on');
    
    h_plots_kp = gobjects(1, n_kp);
    legend_str_kp = cell(1, n_kp);
    
    for i = 1:n_kp
        val_kp = unique_kp(i);
        sub = pos_trials([pos_trials.Kp] == val_kp);
        col = colors_kp(i, :);
        
        for r = 1:length(sub)
            T = sub(r).table;
            t = get_time_series(T, dt_nom);
            
            ex = get_col(T, 'Actual_X') - get_col(T, 'Target_X');
            ey = get_col(T, 'Actual_Y') - get_col(T, 'Target_Y');
            ez = get_col(T, 'Actual_Z') - get_col(T, 'Target_Z');
            e_norm = sqrt(ex.^2 + ey.^2 + ez.^2);
            
            fx = get_col(T, 'CorrectedForce_X');
            fy = get_col(T, 'CorrectedForce_Y');
            fz = get_col(T, 'CorrectedForce_Z');
            if all(fz == 0), fz = get_col(T, 'RawForce_Z'); end
            f_norm = sqrt(fx.^2 + fy.^2 + fz.^2);
            
            rep_idx = min(r, 4);
            err_mean_runs(rep_idx, i) = mean(e_norm);
            err_std_runs(rep_idx, i)  = std(e_norm);
            f_mean_runs(rep_idx, i)   = mean(f_norm);
            f_std_runs(rep_idx, i)    = std(f_norm);
            
            if sub(r).rep <= 1
                h_plots_kp(i) = plot(ax1_p, t, e_norm * 1e3, 'Color', col, 'LineWidth', 1.3);
                legend_str_kp{i} = sprintf('K_p = %.0f N/m', val_kp);
            end
            
            plot(ax2_p, f_norm(1:10:end), e_norm(1:10:end) * 1e3, '.', 'Color', col, ...
                 'MarkerSize', 4, 'HandleVisibility', 'off');
        end
    end
    
    xlabel(ax1_p, 'Time [s]', 'FontWeight', 'bold');
    ylabel(ax1_p, 'Translational Deflection ||\Delta p|| [mm]', 'FontWeight', 'bold');
    title(ax1_p, '(a) Position deflection, first run per K_p', 'FontWeight', 'bold');
    xlim(ax1_p, [0, 8.0]);
    
    xlabel(ax2_p, 'Measured force at the TCP ||F|| [N] (no force applied)', 'FontWeight', 'bold');
    ylabel(ax2_p, 'Deflection ||\Delta p|| [mm]', 'FontWeight', 'bold');
    title(ax2_p, '(b) Deflection against the measured force, all runs', 'FontWeight', 'bold');
    
    % Horizontal legend positioned as a bottom bar below the subplots
    valid_h_p = isgraphics(h_plots_kp);
    lgd2 = legend(ax1_p, h_plots_kp(valid_h_p), legend_str_kp(valid_h_p), ...
                  'Orientation', 'horizontal', 'NumColumns', 5, 'FontSize', 8);
    set(lgd2, 'Position', [0.12, 0.04, 0.76, 0.09]);
    
    sgtitle(fig2, 'Coupled Position Compliance (Fixed K_o = 100 Nm/rad)', ...
            'FontSize', 13, 'FontWeight', 'bold');
    thesis_save(fig2, fullfile(out_dir, 'Coupled_Position_Compliance_Kp.png'), 17, 'legend', 'shared', 'ncol', 5);
    % Statistical Metrics Figure for Kp (Mean and Std Dev)
    fig_p_stats = figure('Name', 'Position Error Statistics vs Kp', ...
                         'Position', [120, 120, 1100, 480], 'Color', 'w');
                     
    subplot(1, 2, 1); hold on; grid on; box on;
    errorbar(unique_kp, nanmean(err_mean_runs, 1)*1e3, nanstd(err_mean_runs, 0, 1)*1e3, ...
             'bo-', 'LineWidth', 1.5, 'MarkerFaceColor', 'b', 'MarkerSize', 6);
    xlabel('Virtual Stiffness K_p [N/m]', 'FontWeight', 'bold');
    ylabel('Mean Tracking Error [mm]', 'FontWeight', 'bold');
    title('(a) Mean Tracking Error vs. K_p', 'FontWeight', 'bold');
    set(gca, 'XScale', 'log'); xticks([50, 100, 200, 500, 1000, 2000]); xlim([40, 2500]);
    
    subplot(1, 2, 2); hold on; grid on; box on;
    plot(unique_kp, nanmean(err_std_runs, 1)*1e3, 'bs-', 'LineWidth', 1.5, ...
         'MarkerFaceColor', 'b', 'MarkerSize', 6);
    xlabel('Virtual Stiffness K_p [N/m]', 'FontWeight', 'bold');
    ylabel('Std. Dev. Tracking Error [mm]', 'FontWeight', 'bold');
    title('(b) Position Error Dispersion vs. K_p', 'FontWeight', 'bold');
    set(gca, 'XScale', 'log'); xticks([50, 100, 200, 500, 1000, 2000]); xlim([40, 2500]);
    
    sgtitle(fig_p_stats, 'Position Tracking Error Attenuation Across Virtual Stiffness K_p', ...
            'FontSize', 12, 'FontWeight', 'bold');
    thesis_save(fig_p_stats, fullfile(out_dir, 'Position_Error_Statistics_Kp.png'), 17);
end

fprintf('Processing complete. Figures saved in "%s".\n', out_dir);

% =========================================================================
% HELPER FUNCTIONS
% =========================================================================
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

function t = get_time_series(T, dt_nom)
    vars = T.Properties.VariableNames;
    idx = find(contains(lower(vars), 'time'), 1);
    if ~isempty(idx)
        t = T{:, idx};
    else
        t = (0:height(T)-1)' * dt_nom;
    end
end