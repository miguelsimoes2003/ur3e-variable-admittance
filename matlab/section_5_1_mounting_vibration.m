% =========================================================================
% section_5_1_mounting_vibration.m
% Thesis Section 5.1 -- ~12 Hz vibration of the robot mounting (aluminium rail)
%
% Generates : Figure 5.X Mounting_Vibration (accelerometer peak frequency vs. robot data)
% Data read : data/raw/Filter_Validation/Phyphox_SineZ/Peak History.csv (phone accelerometer,
%             Phyphox app) and data/raw/Filter_Validation/Validation_Dynamic_SineZ.csv
% Outputs   : matlab/figures/sec_5_1/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.1 - Vibration of the mounting structure (~12 Hz)
% Smartphone accelerometer (phyphox, "Acceleration Spectrum") placed on the
% mounting of the UR3e during the sinusoidal trial along Z, compared with
% the peak found in the F/T sensor (Validation_Dynamic_SineZ.csv).
%
% Note: phyphox exports the full "Peak History" but only the LAST FFT
% window (~1.3 s) and its raw data, which were recorded after the robot
% stopped; therefore only the peak history is used here.
% FFT resolution of the app: ~0.77 Hz (256 samples at ~197 Hz).
% =========================================================================
clear; clc; close all;
S = thesis_style();

folder     = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Filter_Validation');
file_peak  = fullfile(folder, 'Phyphox_SineZ', 'Peak History.csv');
file_dyn_z = fullfile(folder, 'Validation_Dynamic_SineZ.csv');
out_dir    = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_1');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

% ---- phone: peak frequency over time ----
P  = readtable(file_peak, 'VariableNamingRule', 'preserve');
tp = P{:, 1};
fp = P{:, 2};
ok = ~isnan(fp);
tp = tp(ok); fp = fp(ok);

in_band = fp >= 11.5 & fp <= 13.5;
fprintf('Phone: %d of %d peak estimates between 11.5 and 13.5 Hz (%.0f %%), median %.2f Hz\n', ...
        sum(in_band), numel(fp), 100 * mean(in_band), median(fp(in_band)));

% ---- F/T sensor: dominant peak of Fz between 5 and 40 Hz ----
D   = readtable(file_dyn_z);
Fs  = 1 / median(diff(D.Time));
[pF, fF] = pwelch(detrend(D.Fz_raw), 1024, 512, 1024, Fs);
m = fF >= 5 & fF <= 40;
fb = fF(m); [~, idx] = max(pF(m)); f_ft = fb(idx);
fprintf('F/T sensor: dominant peak of Fz at %.2f Hz\n', f_ft);

% ---- figure ----
fig = figure('Name', 'Mounting vibration', 'Position', [100, 100, 1100, 420], 'Color', 'w');

subplot(1, 2, 1);
plot(tp, fp, 'o', 'Color', S.blue, 'MarkerFaceColor', S.blue, 'MarkerSize', 3, ...
     'DisplayName', 'Accelerometer on the mounting'); hold on; grid on;
yline(f_ft, '--', sprintf('F/T sensor peak (%.1f Hz)', f_ft), 'Color', S.limit, ...
      'LineWidth', 1.0, 'LabelHorizontalAlignment', 'left', 'DisplayName', 'F/T sensor peak');
ylim([0, 40]);
xlim([0, max(tp)]);
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Dominant frequency [Hz]', 'FontWeight', 'bold');
title('(a) Dominant vibration frequency during the sine Z trial');
legend('Location', 'northeast');

subplot(1, 2, 2);
edges = 0:0.77:40;
histogram(fp(fp <= 40), edges, 'FaceColor', S.blue, 'EdgeColor', 'w', ...
          'DisplayName', 'Accelerometer on the mounting'); hold on; grid on;
xline(f_ft, '--', 'Color', S.limit, 'LineWidth', 1.0, 'DisplayName', 'F/T sensor peak');
xlim([0, 40]);
xlabel('Dominant frequency [Hz]', 'FontWeight', 'bold');
ylabel('Number of estimates', 'FontWeight', 'bold');
title('(b) Distribution of the dominant frequency');
legend('Location', 'northeast');

thesis_save(fig, fullfile(out_dir, 'Figure_5_X_Mounting_Vibration.png'), 17, 'legend', 'below');
fprintf('\n>>> Figure saved in "%s".\n', out_dir);
