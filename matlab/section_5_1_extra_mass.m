% =========================================================================
% section_5_1_extra_mass.m
% Thesis Section 5.1 -- static force-filter test with an extra mass
%
% Generates : Figure_5_1_Static_Offset.png and metrics in the Command Window
% Data read : data/raw/Filter_Validation/Validation_Static_ExtraMass_4.csv
%             (recorded with src/apps/Static_Offset_Filter_Test.cpp, mode 4)
% Outputs   : matlab/figures/sec_5_1/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.1 - Static force-filter test with a constant load
% An extra mass is hung from the gripper between phase A (no mass) and phase B (mass).
% Output: figures_sec_5_1/Figure_5_1_Static_Offset.png and metrics in the command window
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

csv_file = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Filter_Validation', 'Validation_Static_ExtraMass_4.csv');
out_dir  = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_1');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

FS = 500;  FC = 20;  G = 9.81;
alpha = 1 - exp(-2*pi*FC/FS);

T = readtable(csv_file);
A = T(T.Phase == 0, :);
B = T(T.Phase == 1, :);
tA = A.Time - A.Time(1);
tB = B.Time - B.Time(1) + tA(end) + 1/FS;      % splice phase B right after phase A

% -------------------------------------------------------------------------
% METRICS
% -------------------------------------------------------------------------
dF = mean(B{:, {'Fx_raw','Fy_raw','Fz_raw'}}) - mean(A{:, {'Fx_raw','Fy_raw','Fz_raw'}});
fprintf('Offset [N]: [%.3f %.3f %.3f]  -> mass %.3f kg\n', dF, -dF(3)/G);
ch = {'Fx','Fy','Fz','Tx','Ty','Tz'};
for i = 1:numel(ch)
    fprintf('%s  raw std A %.4f B %.4f | filt std A %.4f B %.4f\n', ch{i}, ...
        std(A.([ch{i} '_raw'])), std(B.([ch{i} '_raw'])), std(A.([ch{i} '_filt'])), std(B.([ch{i} '_filt'])));
end
y0 = A.Fz_filt(end);  yinf = mean(B.Fz_raw);
frac = (B.Fz_filt - y0) / (yinf - y0);
fprintf('63%% of the step after %d ms, 95%% after %d ms\n', ...
    find(frac >= 0.63, 1)*1000/FS, find(frac >= 0.95, 1)*1000/FS);

% -------------------------------------------------------------------------
% FIGURE
% -------------------------------------------------------------------------
fig = figure('Name', 'Section 5.1 - Static offset', 'Position', [60 60 1150 800], 'Color', 'w');

% (a) timeline
ax1 = subplot(2, 2, [1 2]); hold(ax1, 'on'); grid(ax1, 'on');
plot(ax1, [tA; tB], [A.Fz_raw; B.Fz_raw], 'Color', S.raw, 'LineWidth', 0.5, 'DisplayName', 'Raw');
plot(ax1, [tA; tB], [A.Fz_filt; B.Fz_filt], 'Color', S.blue, 'LineWidth', 1.0, 'DisplayName', 'Filtered (20 Hz)');
xline(ax1, tA(end), ':k', 'extra mass hung', 'LineWidth', 0.8, 'HandleVisibility', 'off');
xlabel(ax1, 'Time [s]'); ylabel(ax1, 'F_z [N]');
title(ax1, '(a) F_z without and with the extra mass');
legend(ax1, 'Location', 'southwest', 'NumColumns', 2);

% (b) step response of the filter
ax2 = subplot(2, 2, 3); hold(ax2, 'on'); grid(ax2, 'on');
n = 30;  k = (-5:n-1)';
yr = [A.Fz_raw(end-4:end); B.Fz_raw(1:n)];
yf = [A.Fz_filt(end-4:end); B.Fz_filt(1:n)];
kt = (0:n-1)';
plot(ax2, k*1000/FS, yr, '.', 'Color', S.raw, 'MarkerSize', 8, 'DisplayName', 'Raw');
plot(ax2, k*1000/FS, yf, '-', 'Color', S.blue, 'LineWidth', 1.2, 'DisplayName', 'Filtered');
plot(ax2, kt*1000/FS, yinf + (y0 - yinf)*(1 - alpha).^(kt + 1), '--', 'Color', S.orange, ...
     'LineWidth', 1.2, 'DisplayName', 'Theory, \tau = 8 ms');
xlabel(ax2, 'Time after the step [ms]'); ylabel(ax2, 'F_z [N]');
title(ax2, '(b) Response of the filter to the load step');
legend(ax2, 'Location', 'northeast');

% (c) spectrum
ax3 = subplot(2, 2, 4); hold(ax3, 'on'); grid(ax3, 'on');
[PA, f] = pwelch(A.Fz_raw - mean(A.Fz_raw), 2048, [], [], FS);
[PB, ~] = pwelch(B.Fz_raw - mean(B.Fz_raw), 2048, [], [], FS);
[PF, ~] = pwelch(B.Fz_filt - mean(B.Fz_filt), 2048, [], [], FS);
semilogy(ax3, f, PA, 'Color', S.blue, 'LineWidth', 0.8, 'DisplayName', 'Without mass (raw)');
semilogy(ax3, f, PB, 'Color', S.orange, 'LineWidth', 0.8, 'DisplayName', 'With mass (raw)');
semilogy(ax3, f, PF, '--k', 'LineWidth', 0.8, 'DisplayName', 'With mass (filtered)');
set(ax3, 'YScale', 'log');
xline(ax3, FC, ':', 'Color', S.limit, 'LineWidth', 0.8, 'HandleVisibility', 'off');
xlim(ax3, [0 250]);
xlabel(ax3, 'Frequency [Hz]'); ylabel(ax3, 'PSD [N^2/Hz]');
title(ax3, '(c) Spectrum of F_z');
legend(ax3, 'Location', 'northeast');

thesis_save(fig, fullfile(out_dir, 'Figure_5_1_Static_Offset.png'), 17);
