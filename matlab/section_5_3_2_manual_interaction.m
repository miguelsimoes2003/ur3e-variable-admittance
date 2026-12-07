% =========================================================================
% section_5_3_2_manual_interaction.m
% Thesis Section 5.3.2 -- coupled manual interaction (8 guidance trials)
%
% Generates : Manual_Interaction_Deflection_Timeline, Velocity_Chatter_Stability_Diagnosis
% Data read : data/raw/Limit_testing_Coupled_Recovery/NormalInercia_Teste_1..8.csv
%             (recorded with src/apps/Limits_testing_Force.cpp)
% Outputs   : matlab/figures/sec_5_3_2/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.3.2 - Spatial Cross-Coupling & Dynamic Manual Interaction
% Analyzes Tests 1 through 8 (Push, Deflection, Recovery & Stability Limits)
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

data_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Limit_testing_Coupled_Recovery'); % Directory containing NormalInercia_Teste_1.csv .. 8.csv
out_dir     = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_3_2');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

dt_nom = 0.002; % 500 Hz RTDE loop period

% Test configuration metadata from C++ test suite
test_meta = struct(...
    'id',    {1, 2, 3, 4, 5, 6, 7, 8}, ...
    'label', {'T1: Kp200, Ko4.5/1.2, Wn6', ...
              'T2: Kp220, Ko4.0/1.5, Wn6', ...
              'T3: Kp220, Ko4.5/1.5, Wn6', ...
              'T4: Kp220, Ko4.5/1.5, Wn4 (Heavy)', ...
              'T5: Kp220, Ko4.5/1.5, Wn8 (Noisy/Tremor)', ...
              'T6: Kp250, Ko2.5/1.5, Wn6 (Rot. Tremor)', ...
              'T7: Kp220, Ko2.5/1.5, Wn6 (Rot. Tremor)', ...
              'T8: Kp150, Ko4.5/1.5, Wn6 (Compliant)'});

num_tests = length(test_meta);
colors = turbo(num_tests);

% Container for loaded telemetry
trial_data = cell(1, num_tests);

for i = 1:num_tests
    fname = sprintf('NormalInercia_Teste_%d.csv', i);
    fpath = fullfile(data_folder, fname);
    if ~exist(fpath, 'file')
        matches = dir(fullfile(data_folder, '**', fname));
        if ~isempty(matches)
            fpath = fullfile(matches(1).folder, matches(1).name);
        else
            warning('File %s not found.', fname);
            continue;
        end
    end
    trial_data{i} = readtable(fpath);
end

% =========================================================================
% FIGURE 1: MANUAL DEFLECTION TIMELINE (TRANSLATION & ROTATION)
% =========================================================================
fig1 = figure('Name', 'Manual Physical Interaction Deflection Timeline', ...
              'Position', [60, 60, 1320, 620], 'Color', 'w');

% Adjusted subplot boundaries to accommodate bottom horizontal legend bar
ax1 = subplot('Position', [0.08, 0.13, 0.40, 0.78]); hold(ax1, 'on'); grid(ax1, 'on'); box(ax1, 'on');
ax2 = subplot('Position', [0.56, 0.13, 0.40, 0.78]); hold(ax2, 'on'); grid(ax2, 'on'); box(ax2, 'on');

h_lines = gobjects(1, num_tests);
leg_labels = cell(1, num_tests);

for i = 1:num_tests
    if isempty(trial_data{i}), continue; end
    T = trial_data{i};
    t = get_time(T, dt_nom);
    
    % Position deflection ||Delta p|| [mm]
    ex = get_col(T, 'Actual_X') - get_col(T, 'Target_X');
    ey = get_col(T, 'Actual_Y') - get_col(T, 'Target_Y');
    ez = get_col(T, 'Actual_Z') - get_col(T, 'Target_Z');
    d_pos = sqrt(ex.^2 + ey.^2 + ez.^2) * 1e3; % mm
    
    % Angular deflection ||Delta theta|| [rad]
    erx = get_col(T, 'Actual_Rx') - get_col(T, 'Target_Rx');
    ery = get_col(T, 'Actual_Ry') - get_col(T, 'Target_Ry');
    erz = get_col(T, 'Actual_Rz') - get_col(T, 'Target_Rz');
    d_rot = sqrt(erx.^2 + ery.^2 + erz.^2); % rad
    
    % Special line style for instability/chatter runs (T5, T6, T7)
    if ismember(i, [5, 6, 7])
        l_width = 1.6;
        l_style = '-';
    else
        l_width = 1.2;
        l_style = '-';
    end
    
    h_lines(i) = plot(ax1, t, d_pos, 'Color', colors(i, :), 'LineWidth', l_width, 'LineStyle', l_style);
    plot(ax2, t, d_rot, 'Color', colors(i, :), 'LineWidth', l_width, 'LineStyle', l_style);
    leg_labels{i} = test_meta(i).label;
end

xlabel(ax1, 'Time [s]', 'FontWeight', 'bold');
ylabel(ax1, 'Translational Deflection ||\Delta p|| [mm]', 'FontWeight', 'bold');
title(ax1, '(a) Position Deflection Under Manual Interaction', 'FontWeight', 'bold');
xlim(ax1, [0, 20]);

xlabel(ax2, 'Time [s]', 'FontWeight', 'bold');
ylabel(ax2, 'Angular Deflection ||\Delta\theta|| [rad]', 'FontWeight', 'bold');
title(ax2, '(b) Orientation Deflection Under Manual Interaction', 'FontWeight', 'bold');
xlim(ax2, [0, 20]);

% Horizontal legend bar positioned underneath the figure
valid_idx = isgraphics(h_lines);
lgd1 = legend(ax1, h_lines(valid_idx), leg_labels(valid_idx), ...
              'Orientation', 'horizontal', 'NumColumns', 4, 'FontSize', 8);
set(lgd1, 'Position', [0.08, 0.04, 0.84, 0.11]);

sgtitle(fig1, 'Coupled Admittance Response During Manual Perturbation and Recovery', ...
        'FontSize', 13, 'FontWeight', 'bold');
thesis_save(fig1, fullfile(out_dir, 'Manual_Interaction_Deflection_Timeline.png'), 17, 'legend', 'shared', 'ncol', 2);
% =========================================================================
% FIGURE 2: VELOCITY CHATTER & CROSS-TALK INSTABILITY ANALYSIS
% Highlights: Test 3 (Stable), Test 5 (Wn=8 Noise), Test 6/7 (Rot. Tremor)
% =========================================================================
fig2 = figure('Name', 'Velocity Chatter and Stability Boundary Diagnosis', ...
              'Position', [100, 100, 1100, 760], 'Color', 'w');

% Top Subplot: Cartesian Translational Velocity Norm ||V_trans||
ax_v1 = subplot(2, 1, 1); hold(ax_v1, 'on'); grid(ax_v1, 'on'); box(ax_v1, 'on');

% Bottom Subplot: Cartesian Rotational Velocity Norm ||V_rot||
ax_v2 = subplot(2, 1, 2); hold(ax_v2, 'on'); grid(ax_v2, 'on'); box(ax_v2, 'on');

% Compare key benchmark conditions:
eval_cases = [3, 4, 5, 7]; % Stable baseline, Heavy Wn4, Noisy Wn8, Soft rotation
case_colors = lines(length(eval_cases));
h_cases = gobjects(1, length(eval_cases));
case_labels = cell(1, length(eval_cases));

for c = 1:length(eval_cases)
    idx = eval_cases(c);
    if isempty(trial_data{idx}), continue; end
    T = trial_data{idx};
    t = get_time(T, dt_nom);
    
    vx = get_col(T, 'Actual_VX');
    vy = get_col(T, 'Actual_VY');
    vz = get_col(T, 'Actual_VZ');
    v_trans_mag = sqrt(vx.^2 + vy.^2 + vz.^2);
    
    vrx = get_col(T, 'Actual_VRx');
    vry = get_col(T, 'Actual_VRy');
    vrz = get_col(T, 'Actual_VRz');
    v_rot_mag = sqrt(vrx.^2 + vry.^2 + vrz.^2);
    
    h_cases(c) = plot(ax_v1, t, v_trans_mag, 'Color', case_colors(c, :), 'LineWidth', 1.2);
    plot(ax_v2, t, v_rot_mag, 'Color', case_colors(c, :), 'LineWidth', 1.2);
    case_labels{c} = test_meta(idx).label;
end

% no x label on the top panel (it collided with the title of panel b); both panels use the same time axis
xticklabels(ax_v1, {});
ylabel(ax_v1, 'Linear Velocity ||V|| [m/s]', 'FontWeight', 'bold');
title(ax_v1, '(a) Cartesian linear velocity', 'FontWeight', 'bold');
xlim(ax_v1, [0, 20]);
legend(ax_v1, h_cases, case_labels, 'Location', 'northeast', 'FontSize', 8);

xlabel(ax_v2, 'Time [s]', 'FontWeight', 'bold');
ylabel(ax_v2, 'Angular Velocity ||\Omega|| [rad/s]', 'FontWeight', 'bold');
title(ax_v2, '(b) Cartesian angular velocity', 'FontWeight', 'bold');
xlim(ax_v2, [0, 20]);

sgtitle(fig2, 'Physical Stability Limits and Velocity Chatter Under Operator Interaction', ...
        'FontSize', 13, 'FontWeight', 'bold');
thesis_save(fig2, fullfile(out_dir, 'Velocity_Chatter_Stability_Diagnosis.png'), 15, 'legend', 'shared', 'ncol', 2);
fprintf('Section 5.3.2 figures successfully generated and saved in "%s".\n', out_dir);

% =========================================================================
% LOCAL HELPER FUNCTIONS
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

function t = get_time(T, dt_nom)
    vars = T.Properties.VariableNames;
    idx = find(contains(lower(vars), 'time'), 1);
    if ~isempty(idx)
        t = T{:, idx};
    else
        t = (0:height(T)-1)' * dt_nom;
    end
end