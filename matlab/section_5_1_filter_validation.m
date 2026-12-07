% =========================================================================
% section_5_1_filter_validation.m
% Thesis Section 5.1 -- F/T sensor and velocity filter validation
%
% Generates : Figure 5.1 (static F/T noise), Figure 5.2 (force filter, Z), Figure 5.3
%             (dynamic validation, sine Z/X), Figure 5.4 (velocity filter, all axes),
%             spectral PSD comparison and per-channel Raw_vs_Filt figures
% Data read : data/raw/Filter_Validation/Validation_Static_ZeroVel.csv, Validation_Dynamic_SineZ.csv,
%             Validation_Dynamic_SineX.csv, NormalInercia_Teste_2.csv
%             (recorded with src/apps/Stationary_dynamic_Filters.cpp)
% Outputs   : matlab/figures/sec_5_1/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.1 - F/T Sensor and Cartesian Velocity Filter Validation
% Datasets:
%   1) Validation_Static_ZeroVel.csv   (Quiescent F/T Baseline Noise)
%   2) Validation_Dynamic_SineZ.csv    (Dynamic 1-DOF Phase Tracking, Z)
%   3) Validation_Dynamic_SineX.csv    (Dynamic 1-DOF Phase Tracking, X)  [optional]
%   4) NormalInercia_Teste_2.csv       (Multi-Axis Planar Velocity Noise & FFT)
%
% Changes (2026-10-27):
%   - Sinusoidal trial along X (option 3 of Sationary_dynamic_Filters.cpp)
%     added: every dynamic figure is now produced for Z and for X.
%   - The sampling frequency is computed from the Time column of each file
%     instead of being assumed (the old static file was logged at ~63 Hz).
%   - If the CSV has the new columns (Cmd_V*, Target_V*), an extra figure
%     compares commanded, target and measured velocity spectra, to find out
%     where the ~12 Hz peak comes from.
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

% -------------------------------------------------------------------------
% 1. DIRECTORY AND FILE PATHS SETUP
% -------------------------------------------------------------------------
folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Filter_Validation');
file_static  = fullfile(folder, 'Validation_Static_ZeroVel.csv');
file_dyn_z   = fullfile(folder, 'Validation_Dynamic_SineZ.csv');
file_dyn_x   = fullfile(folder, 'Validation_Dynamic_SineX.csv');
file_vel_xy  = fullfile(folder, 'NormalInercia_Teste_2.csv');

out_dir = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_1');
if ~exist(out_dir, 'dir')
    mkdir(out_dir);
end

% Verify file existence
if ~isfile(file_static), error('Static dataset "%s" not found.', file_static); end
if ~isfile(file_dyn_z),  error('Dynamic dataset "%s" not found.', file_dyn_z); end
if ~isfile(file_vel_xy), error('Multi-axis velocity dataset "%s" not found.', file_vel_xy); end

% -------------------------------------------------------------------------
% 2. LOAD DATASETS AND CONFIGURE DISCRETE FILTERS
% -------------------------------------------------------------------------
data_stat = readtable(file_static);
data_vel  = readtable(file_vel_xy);

% Dynamic trials: one entry per axis (X is used only if the file exists)
dyn = struct('axis', {}, 'data', {}, 'k', {}, 'Fs', {});
dyn(1).axis = 'Z'; dyn(1).data = readtable(file_dyn_z); dyn(1).k = 3;
if isfile(file_dyn_x)
    dyn(2).axis = 'X'; dyn(2).data = readtable(file_dyn_x); dyn(2).k = 1;
else
    warning('Dynamic X dataset "%s" not found: X figures are skipped.', file_dyn_x);
end

dt = 0.002; % nominal 500 Hz RTDE loop period (used by the filters)

% Actual sampling frequency of each file
Fs_s = sample_rate(data_stat.Time, 'static');
for i = 1:numel(dyn)
    dyn(i).Fs = sample_rate(dyn(i).data.Time, ['sine ' dyn(i).axis]);
end
t_v_col = data_vel.Properties.VariableNames{contains(lower(data_vel.Properties.VariableNames), 'time')};
Fs_v = sample_rate(data_vel.(t_v_col), 'multi-axis');

% Exact Exponential Discrete Low-Pass Filters
fc_force = 20.0;
alpha_force = 1.0 - exp(-2.0 * pi * fc_force * dt); % ~0.2222
b_f = alpha_force;
a_f = [1.0, -(1.0 - alpha_force)];

fc_vel = 12.0;
alpha_vel = 1.0 - exp(-2.0 * pi * fc_vel * dt);     % ~0.1400
b_v = alpha_vel;
a_v = [1.0, -(1.0 - alpha_vel)];

% --- Extract Static F/T Signals ---
t_s = data_stat.Time;
Fx_s_raw = data_stat.Fx_raw; Fy_s_raw = data_stat.Fy_raw; Fz_s_raw = data_stat.Fz_raw;
Tx_s_raw = data_stat.Tx_raw; Ty_s_raw = data_stat.Ty_raw; Tz_s_raw = data_stat.Tz_raw;

if ismember('Fz_filt', data_stat.Properties.VariableNames)
    Fz_s_filt = data_stat.Fz_filt;
else
    Fz_s_filt = filter(b_f, a_f, Fz_s_raw);
end

% --- Extract Multi-Axis Planar Velocity Signals (NormalInercia_Teste_2) ---
t_v = data_vel.(t_v_col);
vx_raw  = data_vel.Actual_VX;
vx_filt = data_vel.Actual_V_Filt_X;
vy_raw  = data_vel.Actual_VY;
vy_filt = data_vel.Actual_V_Filt_Y;
vz_raw  = data_vel.Actual_VZ;
vz_filt = data_vel.Actual_V_Filt_Z;

F_names = {'Fx_raw', 'Fy_raw', 'Fz_raw'};
V_names = {'Actual_VX', 'Actual_VY', 'Actual_VZ'};
ax_low  = {'x', 'y', 'z'};

% =========================================================================
% FIGURE 5.1: STATIC F/T SENSOR BASELINE MEASUREMENT NOISE
% =========================================================================
fig1 = figure('Name', 'Figure 5.1 - Static FT Noise', 'Position', [80, 80, 1100, 480], 'Color', 'w');

subplot(1, 2, 1);
plot(t_s, Fx_s_raw, 'r', 'LineWidth', 0.8, 'DisplayName', 'F_x'); hold on; grid on;
plot(t_s, Fy_s_raw, 'g', 'LineWidth', 0.8, 'DisplayName', 'F_y');
plot(t_s, Fz_s_raw, 'b', 'LineWidth', 0.8, 'DisplayName', 'F_z');
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Force [N]', 'FontWeight', 'bold');
title('(a) Quiescent Force Measurements');
legend('Location', 'best');
xlim([0, min(10, max(t_s))]);

subplot(1, 2, 2);
plot(t_s, Tx_s_raw, 'r', 'LineWidth', 0.8, 'DisplayName', 'T_x'); hold on; grid on;
plot(t_s, Ty_s_raw, 'g', 'LineWidth', 0.8, 'DisplayName', 'T_y');
plot(t_s, Tz_s_raw, 'b', 'LineWidth', 0.8, 'DisplayName', 'T_z');
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Torque [Nm]', 'FontWeight', 'bold');
title('(b) Quiescent Torque Measurements');
legend('Location', 'best');
xlim([0, min(10, max(t_s))]);

sgtitle('Static Trial: F/T Sensor Baseline Measurement Noise Characterization', 'FontWeight', 'bold');
thesis_save(fig1, fullfile(out_dir, 'Figure_5_1_Static_FT_Noise.png'), 17, 'legend', 'below');

% =========================================================================
% FIGURE 5.2: 20 HZ FORCE FILTER VALIDATION IN TIME & FREQUENCY (Z-AXIS)
% =========================================================================
fig2 = figure('Name', 'Figure 5.2 - FT Filter Performance', 'Position', [100, 100, 1100, 480], 'Color', 'w');

% Time-Domain
subplot(1, 2, 1);
plot(t_s, Fz_s_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.9, 'DisplayName', 'Raw F_z'); hold on; grid on;
plot(t_s, Fz_s_filt, 'b', 'LineWidth', 1.4, 'DisplayName', 'Filtered F_z (20 Hz)');
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Force F_z [N]', 'FontWeight', 'bold');
title('(a) Time-Domain Response (Quiescent)');
legend('Location', 'best');
xlim([0, min(5, max(t_s))]);

% Frequency-Domain (FFT with DC removal)
[f_s, P1_raw]  = one_sided_fft(Fz_s_raw,  Fs_s);
[~,   P1_filt] = one_sided_fft(Fz_s_filt, Fs_s);

subplot(1, 2, 2);
plot(f_s, P1_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 1.0, 'DisplayName', 'Raw F_z Spectrum'); hold on; grid on;
plot(f_s, P1_filt, 'b', 'LineWidth', 1.4, 'DisplayName', 'Filtered Spectrum (20 Hz)');
xline(fc_force, '--r', 'Cutoff (20 Hz)', 'LineWidth', 1.2, ...
      'LabelOrientation', 'aligned', 'HandleVisibility', 'off');
xlim([0, min(100, Fs_s/2)]);
xlabel('Frequency [Hz]', 'FontWeight', 'bold');
ylabel('Amplitude', 'FontWeight', 'bold');
title('(b) Spectral Decomposition (FFT)');
legend('Location', 'northeast');

sgtitle('Validation of the 20 Hz Exponential Force Filter on the Z-Axis', 'FontWeight', 'bold');
thesis_save(fig2, fullfile(out_dir, 'Figure_5_2_FT_Filter_Validation_Z.png'), 17, 'legend', 'below');

% =========================================================================
% FIGURE 5.3 (Z and X): DYNAMIC TRIAL UNDER SINUSOIDAL MOTION
%   force and velocity along the axis of motion, raw vs filtered
% =========================================================================
for i = 1:numel(dyn)
    D  = dyn(i).data; k = dyn(i).k; A = dyn(i).axis; a = ax_low{k};
    t_d    = D.Time;
    F_raw  = D.(F_names{k});
    F_filt = filter(b_f, a_f, F_raw);
    V_raw  = D.(V_names{k});
    V_filt = filter(b_v, a_v, V_raw);

    fig3 = figure('Name', ['Figure 5.3 - Dynamic Sine ' A ' Validation'], 'Position', [120, 120, 1100, 480], 'Color', 'w');

    subplot(1, 2, 1);
    plot(t_d, F_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.8, 'DisplayName', ['Raw F_' a]); hold on; grid on;
    plot(t_d, F_filt, 'b', 'LineWidth', 1.3, 'DisplayName', ['Filtered F_' a ' (20 Hz)']);
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel(['Force F_' a ' [N]'], 'FontWeight', 'bold');
    title(['(a) Dynamic Measured Force (' A '-Axis)']);
    legend('Location', 'best');
    xlim([0, min(10, max(t_d))]);

    subplot(1, 2, 2);
    plot(t_d, V_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.8, 'DisplayName', ['Raw v_' a]); hold on; grid on;
    plot(t_d, V_filt, 'r', 'LineWidth', 1.3, 'DisplayName', ['Filtered v_' a ' (12 Hz)']);
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel(['Velocity v_' a ' [m/s]'], 'FontWeight', 'bold');
    title(['(b) Sinusoidal Velocity Tracking (' A '-Axis)']);
    legend('Location', 'best');
    xlim([0, min(10, max(t_d))]);

    sgtitle(['Dynamic Trial: Phase Preservation and Noise Attenuation under Motion (' A ')'], 'FontWeight', 'bold');
    thesis_save(fig3, fullfile(out_dir, ['Figure_5_3_Dynamic_Validation_Sine' A '.png']), 17, 'legend', 'below');
end

% =========================================================================
% FIGURE 5.4: VELOCITY FILTER VALIDATION (MULTI-AXIS PLANAR MOTION)
% =========================================================================
[f_v, P1_vx_raw]  = one_sided_fft(vx_raw,  Fs_v);
[~,   P1_vx_filt] = one_sided_fft(vx_filt, Fs_v);
[~,   P1_vy_raw]  = one_sided_fft(vy_raw,  Fs_v);
[~,   P1_vy_filt] = one_sided_fft(vy_filt, Fs_v);

fig4 = figure('Name', 'Figure 5.4 - Velocity MultiAxis Validation', 'Position', [140, 140, 1150, 700], 'Color', 'w');

% (a) Vx Time-Domain
subplot(2, 2, 1);
plot(t_v, vx_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.9, 'DisplayName', 'Raw v_x'); hold on; grid on;
plot(t_v, vx_filt, 'b', 'LineWidth', 1.4, 'DisplayName', 'Filtered v_x (12 Hz)');
xlim([0, min(15, max(t_v))]);
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Velocity v_x [m/s]', 'FontWeight', 'bold');
title('(a) Linear Velocity v_x (Time Domain)');
legend('Location', 'northeast');

% (b) Vx Frequency-Domain (Zoomed to 22-30 Hz resonance)
subplot(2, 2, 2);
plot(f_v, P1_vx_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 1.0, 'DisplayName', 'Raw v_x Spectrum'); hold on; grid on;
plot(f_v, P1_vx_filt, 'b', 'LineWidth', 1.4, 'DisplayName', 'Filtered Spectrum (12 Hz)');
xline(fc_vel, '--r', 'Cutoff (12 Hz)', 'LineWidth', 1.2, ...
      'LabelOrientation', 'aligned', 'HandleVisibility', 'off');
xlim([0, 50]);
ylim([0, 0.0025]); % Zoomed to show the 22-30 Hz structural resonance attenuation
xlabel('Frequency [Hz]', 'FontWeight', 'bold');
ylabel('Amplitude', 'FontWeight', 'bold');
title('(b) High-Frequency Attenuation in v_x (FFT)');
legend('Location', 'northeast');

% (c) Vy Time-Domain
subplot(2, 2, 3);
plot(t_v, vy_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.9, 'DisplayName', 'Raw v_y'); hold on; grid on;
plot(t_v, vy_filt, 'b', 'LineWidth', 1.4, 'DisplayName', 'Filtered v_y (12 Hz)');
xlim([0, min(15, max(t_v))]);
xlabel('Time [s]', 'FontWeight', 'bold');
ylabel('Velocity v_y [m/s]', 'FontWeight', 'bold');
title('(c) Linear Velocity v_y (Time Domain)');
legend('Location', 'northeast');

% (d) Vy Frequency-Domain
subplot(2, 2, 4);
plot(f_v, P1_vy_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 1.0, 'DisplayName', 'Raw v_y Spectrum'); hold on; grid on;
plot(f_v, P1_vy_filt, 'b', 'LineWidth', 1.4, 'DisplayName', 'Filtered Spectrum (12 Hz)');
xline(fc_vel, '--r', 'Cutoff (12 Hz)', 'LineWidth', 1.2, ...
      'LabelOrientation', 'aligned', 'HandleVisibility', 'off');
xlim([0, 50]);
ylim([0, 0.0025]);
xlabel('Frequency [Hz]', 'FontWeight', 'bold');
ylabel('Amplitude', 'FontWeight', 'bold');
title('(d) High-Frequency Attenuation in v_y (FFT)');
legend('Location', 'northeast');

sgtitle('Cartesian Velocity Filtering Validation under Multi-Axis Dynamic Motion', 'FontWeight', 'bold');
thesis_save(fig4, fullfile(out_dir, 'Figure_5_4_Velocity_Filter_MultiAxis_Validation.png'), 17, 'legend', 'below');

% =========================================================================
% MODULAR EXPORT: INDIVIDUAL SUBFIGURES FOR LATEX
% =========================================================================
% 1. Six F/T Axes (Fx through Tz)
signals_ft = {Fx_s_raw, Fy_s_raw, Fz_s_raw, Tx_s_raw, Ty_s_raw, Tz_s_raw};
ft_labels  = {'F_x [N]', 'F_y [N]', 'F_z [N]', 'T_x [Nm]', 'T_y [Nm]', 'T_z [Nm]'};
ft_files   = {'Fx_Raw_vs_Filt.png', 'Fy_Raw_vs_Filt.png', 'Fz_Raw_vs_Filt.png', ...
              'Tx_Raw_vs_Filt.png', 'Ty_Raw_vs_Filt.png', 'Tz_Raw_vs_Filt.png'};

for k = 1:6
    sig_raw = signals_ft{k};
    sig_filt = filter(b_f, a_f, sig_raw);

    fig_sub = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 520, 360]);
    plot(t_s, sig_raw, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.8, 'DisplayName', 'Raw'); hold on; grid on;
    plot(t_s, sig_filt, 'b', 'LineWidth', 1.3, 'DisplayName', 'Filtered (20 Hz)');
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel(ft_labels{k}, 'FontWeight', 'bold');
    title(sprintf('Validation of %s (Quiescent)', ft_labels{k}(1:3)));
    legend('Location', 'best');
    xlim([0, min(5, max(t_s))]);
    thesis_save(fig_sub, fullfile(out_dir, ft_files{k}), 6, 'legend', 'below', 'notitle', true);
    close(fig_sub);
end

% 2. Three Velocity Axes (Vx, Vy, Vz)
signals_vel = {vx_raw, vy_raw, vz_raw};
vel_labels  = {'v_x [m/s]', 'v_y [m/s]', 'v_z [m/s]'};
vel_files   = {'Vx_Raw_vs_Filt.png', 'Vy_Raw_vs_Filt.png', 'Vz_Raw_vs_Filt.png'};

for k = 1:3
    fig_vsub = figure('Visible', 'off', 'Color', 'w', 'Position', [100, 100, 520, 360]);
    plot(t_v, signals_vel{k}, 'Color', [0.75, 0.75, 0.75], 'LineWidth', 0.8, 'DisplayName', 'Raw'); hold on; grid on;
    plot(t_v, filter(b_v, a_v, signals_vel{k}), 'b', 'LineWidth', 1.3, 'DisplayName', 'Filtered (12 Hz)');
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel(vel_labels{k}, 'FontWeight', 'bold');
    title(sprintf('Cartesian Velocity %s', vel_labels{k}(1:3)));
    legend('Location', 'best');
    xlim([0, min(10, max(t_v))]);
    thesis_save(fig_vsub, fullfile(out_dir, vel_files{k}), 6, 'legend', 'below', 'notitle', true);
    close(fig_vsub);
end

% =========================================================================
% FIGURE (Z and X): DYNAMIC F/T MEASUREMENT NOISE UNDER SINUSOIDAL MOTION
%   Z keeps the old file name (Figure_5_2_Dynamic_FT_Noise.png),
%   X is saved as Figure_5_2_Dynamic_FT_Noise_X.png
% =========================================================================
for i = 1:numel(dyn)
    D = dyn(i).data; A = dyn(i).axis; t_d = D.Time;

    fig_dyn_ft = figure('Name', ['Dynamic FT Raw Noise ' A], 'Position', [100, 100, 1100, 460], 'Color', 'w');

    % (a) Dynamic Forces
    subplot(1, 2, 1);
    plot(t_d, D.Fx_raw, 'r', 'LineWidth', 0.8, 'DisplayName', 'F_x'); hold on; grid on;
    plot(t_d, D.Fy_raw, 'g', 'LineWidth', 0.8, 'DisplayName', 'F_y');
    plot(t_d, D.Fz_raw, 'b', 'LineWidth', 0.8, 'DisplayName', 'F_z');
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel('Force [N]', 'FontWeight', 'bold');
    title(['(a) Dynamic Force Measurements (sine ' A ')']);
    legend('Location', 'best');
    xlim([0, min(10, max(t_d))]);

    % (b) Dynamic Torques
    subplot(1, 2, 2);
    plot(t_d, D.Tx_raw, 'r', 'LineWidth', 0.8, 'DisplayName', 'T_x'); hold on; grid on;
    plot(t_d, D.Ty_raw, 'g', 'LineWidth', 0.8, 'DisplayName', 'T_y');
    plot(t_d, D.Tz_raw, 'b', 'LineWidth', 0.8, 'DisplayName', 'T_z');
    xlabel('Time [s]', 'FontWeight', 'bold');
    ylabel('Torque [Nm]', 'FontWeight', 'bold');
    title(['(b) Dynamic Torque Measurements (sine ' A ')']);
    legend('Location', 'best');
    xlim([0, min(10, max(t_d))]);

    sgtitle(['Dynamic Trial: Raw F/T Sensor Measurements under Sinusoidal Motion (' A ')'], 'FontWeight', 'bold');
    if strcmp(A, 'Z')
        fname = 'Figure_5_2_Dynamic_FT_Noise.png';
    else
        fname = ['Figure_5_2_Dynamic_FT_Noise_' A '.png'];
    end
    thesis_save(fig_dyn_ft, fullfile(out_dir, fname), 17, 'legend', 'below');
end

% =========================================================================
% FIGURE: POWER SPECTRAL DENSITY (PSD) - STATIC VS. SINE Z VS. SINE X
%   each trial uses its own sampling frequency
% =========================================================================
nfft = 512;
F_stat = {Fx_s_raw, Fy_s_raw, Fz_s_raw};
psd_col = {S.blue, S.orange, S.green};

fig_psd = figure('Name', 'FT Noise Spectral Gain Comparison', 'Position', [120, 120, 1200, 420], 'Color', 'w');
for k = 1:3
    subplot(1, 3, k);
    x = F_stat{k};
    [pxx, f_psd] = pwelch(x - mean(x), nfft, nfft/2, nfft, Fs_s);
    semilogx(f_psd, 10*log10(pxx + 1e-12), 'Color', psd_col{1}, 'LineWidth', 1.2, ...
             'DisplayName', 'Static trial'); hold on; grid on;
    for i = 1:numel(dyn)
        x = dyn(i).data.(F_names{k});
        [pxx, f_psd] = pwelch(x - mean(x), nfft, nfft/2, nfft, dyn(i).Fs);
        semilogx(f_psd, 10*log10(pxx + 1e-12), 'Color', psd_col{i+1}, 'LineWidth', 1.2, ...
                 'DisplayName', ['Sinusoidal trial (' dyn(i).axis ')']);
    end
    xline(fc_force, '--r', 'Cutoff (20 Hz)', 'HandleVisibility', 'off');
    xlabel('Frequency [Hz]', 'FontWeight', 'bold');
    ylabel('PSD [dB re 1 N^2/Hz]', 'FontWeight', 'bold');
    title(sprintf('(%c) F_%s', 'a' + k - 1, ax_low{k}));
    xlim([1, max([Fs_s, dyn.Fs]) / 2]);
    legend('Location', 'southwest');
end
sgtitle('Power Spectral Density (PSD): Static vs. Sinusoidal Dynamic Trials', 'FontWeight', 'bold');
thesis_save(fig_psd, fullfile(out_dir, 'Figure_5_3_FT_Spectral_PSD_Comparison.png'), 17, 'legend', 'shared');

% =========================================================================
% DIAGNOSTIC: WHERE DOES THE ~12 HZ PEAK COME FROM?
%   PSD of the velocity commanded by the program (Cmd_V*), the target
%   velocity of the UR controller (Target_V*) and the measured velocity
%   (Actual_V*) along the axis of motion, plus the force on that axis.
%   - peak in Cmd     -> the command itself (program / timing)
%   - peak in Target  -> the UR trajectory generator (speedJ)
%   - peak only in Actual and force -> mechanical mode of the arm/tool
% =========================================================================
cmd_names = {'Cmd_VX', 'Cmd_VY', 'Cmd_VZ'};
tgt_names = {'Target_VX', 'Target_VY', 'Target_VZ'};
fprintf('\n--- Dominant peak between 5 and 40 Hz (PSD) ---\n');
for i = 1:numel(dyn)
    D = dyn(i).data; k = dyn(i).k; A = dyn(i).axis; a = ax_low{k}; Fs_d = dyn(i).Fs;
    has_new = all(ismember({cmd_names{k}, tgt_names{k}}, D.Properties.VariableNames));

    [p_act, f_p] = pwelch(detrend(D.(V_names{k})), 1024, 512, 1024, Fs_d);
    [p_F, ~]     = pwelch(detrend(D.(F_names{k})), 1024, 512, 1024, Fs_d);
    fprintf('Sine %s: v_%s actual %.1f Hz | F_%s %.1f Hz', A, a, ...
            dominant_peak(f_p, p_act, [5 40]), a, dominant_peak(f_p, p_F, [5 40]));

    if ~has_new
        fprintf('  (no Cmd/Target columns: rerun the test with the new code)\n');
        continue;
    end
    [p_cmd, ~] = pwelch(detrend(D.(cmd_names{k})), 1024, 512, 1024, Fs_d);
    [p_tgt, ~] = pwelch(detrend(D.(tgt_names{k})), 1024, 512, 1024, Fs_d);
    fprintf(' | target %.1f Hz | cmd %.1f Hz\n', ...
            dominant_peak(f_p, p_tgt, [5 40]), dominant_peak(f_p, p_cmd, [5 40]));

    fig_diag = figure('Name', ['Velocity source diagnosis ' A], 'Position', [150, 150, 1100, 440], 'Color', 'w');

    subplot(1, 2, 1);
    semilogy(f_p, p_cmd, 'Color', S.grey,   'LineWidth', 1.0, 'DisplayName', 'Commanded'); hold on; grid on;
    semilogy(f_p, p_tgt, 'Color', S.orange, 'LineWidth', 1.0, 'DisplayName', 'Target (UR controller)');
    semilogy(f_p, p_act, 'Color', S.blue,   'LineWidth', 1.2, 'DisplayName', 'Measured');
    xline(fc_vel, '--r', 'Cutoff (12 Hz)', 'HandleVisibility', 'off');
    xlim([0, 50]);
    xlabel('Frequency [Hz]', 'FontWeight', 'bold');
    ylabel(['PSD of v_' a ' [(m/s)^2/Hz]'], 'FontWeight', 'bold');
    title(['(a) Velocity v_' a ': commanded, target and measured']);
    legend('Location', 'northeast');

    subplot(1, 2, 2);
    semilogy(f_p, p_F, 'Color', S.blue, 'LineWidth', 1.2, 'DisplayName', ['Raw F_' a]); hold on; grid on;
    xline(fc_force, '--r', 'Cutoff (20 Hz)', 'HandleVisibility', 'off');
    xlim([0, 50]);
    xlabel('Frequency [Hz]', 'FontWeight', 'bold');
    ylabel(['PSD of F_' a ' [N^2/Hz]'], 'FontWeight', 'bold');
    title(['(b) Force F_' a ' during the sine ' A ' trial']);
    legend('Location', 'northeast');

    sgtitle(['Origin of the vibration peak (sine ' A ')'], 'FontWeight', 'bold');
    thesis_save(fig_diag, fullfile(out_dir, ['Figure_5_X_Velocity_Source_Sine' A '.png']), 17, 'legend', 'below');
end

fprintf('\n>>> All Section 5.1 validation figures generated in folder "%s".\n', out_dir);

% =========================================================================
% LOCAL FUNCTIONS
% =========================================================================
function Fs = sample_rate(t, label)
%SAMPLE_RATE  Sampling frequency from the time column; warns if not ~500 Hz.
    Fs = 1 / median(diff(t));
    fprintf('Dataset %-10s: %d samples, Fs = %.1f Hz\n', label, numel(t), Fs);
    if abs(Fs - 500) > 25
        warning(['Dataset "%s" was logged at %.1f Hz, not 500 Hz. ' ...
                 'Spectra above %.0f Hz are not available for it.'], label, Fs, Fs/2);
    end
end

function [f, P1] = one_sided_fft(x, Fs)
%ONE_SIDED_FFT  Single-sided amplitude spectrum with DC removal.
    x = x(:) - mean(x);
    L = numel(x);
    Y = fft(x);
    P2 = abs(Y / L);
    P1 = P2(1:floor(L/2)+1);
    P1(2:end-1) = 2.0 * P1(2:end-1);
    f = Fs * (0:floor(L/2))' / L;
end

function fpk = dominant_peak(f, p, band)
%DOMINANT_PEAK  Frequency of the largest PSD value inside a band.
    m = f >= band(1) & f <= band(2);
    fb = f(m); [~, idx] = max(p(m));
    fpk = fb(idx);
end
