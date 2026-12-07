% =========================================================================
% poster_figures.m
% A1 poster of the MSc dissertation -- 3 figures (PDF)
%
% Generates : fig1_envelope.pdf, fig2_resonance.pdf, fig3_variable_damping.pdf
% Data read : data/raw/Xi_Teste, data/raw/Filter_Validation (incl. Phyphox_SineZ), data/raw/VarAdm_test
% Outputs   : matlab/figures/poster/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
%% =========================================================================
%  Poster_Figures.m  -  the 3 figures of the A1 poster (MSc dissertation)
%
%  Each figure reuses the data and processing of the latest thesis script:
%    Fig. 1  Operating envelope   <- Codigos_release_fix\Section5_2_3_release_fix.m (30/10/2026)
%            (Section 5.2.3 is not in Codigos_revistos_2026-11-02, so release_fix is the latest)
%    Fig. 2  Mounting resonance   <- Codigos_formatados\Tese_FT_VAL.m (27/10/2026, velocity source
%            diagnosis) + Codigos_formatados\Section_5_1_Mounting_Vibration.m (phyphox peak history)
%            (no later version in release_fix or revistos)
%    Fig. 3  Variable damping     <- MatLab\SEC_5_5_vfilt.m (31/10/2026)
%            (the version whose summary_5_5.csv matches Tables 5.7/5.8 of the thesis;
%             Section 5.5 is not in any of the three code folders)
%
%  Output: PDF (vector) files of 18 x 11-12 cm, i.e. the final size on the A1 poster.
%          Do not rescale them when placing them on the poster.
%  MATLAB R2020a or newer for exportgraphics (older versions fall back to print).
%% =========================================================================
clear; close all; clc;

% ------------------------------- CONFIG ----------------------------------
ROOT    = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw');
OUT_DIR = fullfile(fileparts(mfilename('fullpath')), 'figures', 'poster');
if ~exist(OUT_DIR, 'dir'), mkdir(OUT_DIR); end

W_CM   = 18;      % figure width on the poster [cm]
FS     = 20;      % axis labels [pt]
FS_TCK = 18;      % tick labels and legends [pt]
LW     = 2.2;     % line width [pt]

set(groot, 'defaultFigureColor', 'w', ...
           'defaultAxesFontName', 'Helvetica', 'defaultTextFontName', 'Helvetica', ...
           'defaultAxesFontSize', FS_TCK, 'defaultAxesLabelFontSizeMultiplier', FS/FS_TCK, ...
           'defaultAxesLineWidth', 1.0, 'defaultAxesBox', 'off', 'defaultAxesTickDir', 'out', ...
           'defaultAxesXGrid', 'on', 'defaultAxesYGrid', 'on', 'defaultAxesGridAlpha', 0.15, ...
           'defaultLineLineWidth', LW, 'defaultLegendBox', 'off', 'defaultLegendFontSize', FS_TCK);

% same colours as the thesis (thesis_style.m / SEC_5_5_vfilt.m)
C.blue   = [0.000 0.447 0.741];
C.orange = [0.851 0.325 0.098];
C.grey   = [0.55 0.55 0.55];
C.raw    = [0.75 0.75 0.75];
C.limit  = [0.75 0.15 0.15];

%% ======================= FIG. 1: OPERATING ENVELOPE ======================
%  Return to equilibrium after release along Y, K = 220 N/m, wn = 6 rad/s.
%  Same files and release instant as Section5_2_3_release_fix.m, but only
%  5 of the 8 damping ratios so that the lines can be told apart at 1 m.
xi_folder   = fullfile(ROOT, 'Xi_Teste');
xi_plot     = [70 80 100 120 140];          % xi*100
prompt_time = 7.0;  win = 2.5;  dt_nom = 0.002;
xi_col      = [0.267 0.005 0.329; 0.231 0.322 0.545; 0.129 0.569 0.549; 0.369 0.788 0.384; 0.788 0.522 0.000];  % viridis-like, all readable on white

f1 = figure('Units', 'centimeters', 'Position', [2 2 W_CM 11]);
ax = axes(f1); hold(ax, 'on');
for i = 1:numel(xi_plot)
    fn = fullfile(xi_folder, sprintf('NormalInercia_RecoveryTest_Xi_Y_K220_Wn6_Xi%d.csv', xi_plot(i)));
    if ~isfile(fn), warning('Missing %s', fn); continue; end
    T = readtable(fn);
    [t_rel, p_rel] = extract_recovery_release_fix(T, 'Actual_Y', dt_nom, prompt_time, win);
    if xi_plot(i) < 100, ls = '--'; else, ls = '-'; end
    plot(ax, t_rel, 1e3*p_rel, 'Color', xi_col(i,:), 'LineStyle', ls, ...
         'DisplayName', sprintf('\\xi = %.1f', xi_plot(i)/100));
end
yline(ax, 0, 'k:', 'LineWidth', 1.2, 'HandleVisibility', 'off');
xlim(ax, [0 win]);
xlabel(ax, 'Time after release [s]');
ylabel(ax, 'Position error Y [mm]');
legend(ax, 'Location', 'northeast');
save_pdf(f1, fullfile(OUT_DIR, 'fig1_envelope.pdf'));

%% ======================= FIG. 2: MOUNTING RESONANCE ======================
%  PSD of the velocity along Z in the sinusoidal trial (Tese_FT_VAL.m):
%  commanded vs measured (raw and 12 Hz filtered), with the dominant frequency
%  measured by the accelerometer on the mounting plate (Section_5_1_Mounting_Vibration.m).
fv_folder = fullfile(ROOT, 'Filter_Validation');
D  = readtable(fullfile(fv_folder, 'Validation_Dynamic_SineZ.csv'));
Fs = 1 / median(diff(D.Time));
a_v = 1 - exp(-2*pi*12*0.002);                         % 12 Hz controller filter (alpha = 0.1400)
v_raw  = 1e3 * D.Actual_VZ;                            % [mm/s]
v_filt = filter(a_v, [1, -(1 - a_v)], v_raw, (1 - a_v)*v_raw(1));
v_cmd  = 1e3 * D.Cmd_VZ;

nw = 1024;
[p_raw, f_p] = pwelch(detrend(v_raw),  nw, nw/2, nw, Fs);
[p_flt, ~]   = pwelch(detrend(v_filt), nw, nw/2, nw, Fs);
[p_cmd, ~]   = pwelch(detrend(v_cmd),  nw, nw/2, nw, Fs);

P  = readtable(fullfile(fv_folder, 'Phyphox_SineZ', 'Peak History.csv'), 'VariableNamingRule', 'preserve');
fp = P{:, 2};  fp = fp(~isnan(fp));
f_acc = median(fp(fp >= 11.5 & fp <= 13.5));
fprintf('Fig. 2: accelerometer peak %.1f Hz (%.0f %% of the estimates in 11.5-13.5 Hz)\n', ...
        f_acc, 100*mean(fp >= 11.5 & fp <= 13.5));

f2 = figure('Units', 'centimeters', 'Position', [2 2 W_CM 11]);
ax = axes(f2);
semilogy(ax, f_p, p_cmd, 'Color', C.grey, 'LineWidth', 1.6, 'DisplayName', 'Commanded'); hold(ax, 'on');
semilogy(ax, f_p, p_raw, 'Color', C.blue, 'DisplayName', 'Measured');
semilogy(ax, f_p, p_flt, 'Color', C.orange, 'DisplayName', 'Measured, 12 Hz filter');
xline(ax, f_acc, '--', 'Color', C.limit, 'LineWidth', 1.6, ...
      'DisplayName', sprintf('Plate accelerometer (%.1f Hz)', f_acc));   % in the legend, not on the curves
xlim(ax, [0 50]);
xlabel(ax, 'Frequency [Hz]');
ylabel(ax, 'PSD of v_z [(mm/s)^2/Hz]');
legend(ax, 'Location', 'northeast');
save_pdf(f2, fullfile(OUT_DIR, 'fig2_resonance.pdf'));

%% ======================== FIG. 3: VARIABLE DAMPING =======================
%  One push and release of T1 (repetition 1, second push), as in Figure 5.20
%  (left column) of SEC_5_5_vfilt.m: displacement, force norm and D_x.
va_folder = fullfile(ROOT, 'VarAdm_test');
MODES = {'XI1', 'XI08', 'VAR', 'XIMIN'};
LBL   = {'\xi = 1', '\xi = 0.8', 'Variable \xi(F)', '\xi = 0.25'};
COL   = [0.122 0.306 0.475; 0.435 0.659 0.863; 0.851 0.325 0.118; 0.549 0.549 0.549];
F_ON = 4.0;  T_MIN = 0.3;

f3 = figure('Units', 'centimeters', 'Position', [2 2 W_CM 12.5]);
tl = tiledlayout(f3, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ylab = {'x [mm]', '||F|| [N]', 'D_x [Ns/m]'};
ax3 = gobjects(3, 1);
for row = 1:3, ax3(row) = nexttile(tl); hold(ax3(row), 'on'); end
hl = gobjects(numel(MODES), 1);
for im = 1:numel(MODES)
    fn = fullfile(va_folder, sprintf('VarAdm_T1_%s_r1.csv', MODES{im}));
    if ~isfile(fn), warning('Missing %s', fn); continue; end
    r  = load_run(fn);
    ev = find_events(r, F_ON, T_MIN);
    if isempty(ev), continue; end
    k  = min(2, size(ev, 1));                         % second push of the trial (as in the thesis)
    a  = ev(k, 1);  b = ev(k, 2);
    t0 = r.t - r.t(b);
    s  = max(a - 400, 1) : min(b + 1750, numel(t0));
    y  = {r.x(s), r.Fn(s), r.Dx(s)};
    for row = 1:3
        h = plot(ax3(row), t0(s), y{row}, 'Color', COL(im, :), 'LineWidth', 1.8);
        if row == 1, hl(im) = h; end
    end
end
for row = 1:3
    xline(ax3(row), 0, ':k', 'LineWidth', 1.2, 'HandleVisibility', 'off');
    ylabel(ax3(row), ylab{row});
    if row == 3, ylim(ax3(row), [0 90]); end          % keeps the xi = 0.25 line (20 Ns/m) off the axis
    if row < 3, ax3(row).XTickLabel = []; end
end
xlabel(ax3(3), 'Time from release [s]');
linkaxes(ax3, 'x');
ok = isgraphics(hl);
lg = legend(ax3(1), hl(ok), LBL(ok), 'Orientation', 'horizontal', 'NumColumns', 4);
lg.Layout.Tile = 'north';
save_pdf(f3, fullfile(OUT_DIR, 'fig3_variable_damping.pdf'));

fprintf('Done. Poster figures in %s\n', OUT_DIR);

%% =========================================================================
%                              LOCAL FUNCTIONS
%% =========================================================================
function save_pdf(f, fname)
%SAVE_PDF  Vector PDF at the figure's size in cm (no rescaling on the poster).
    drawnow;
    if exist('exportgraphics', 'file') == 2
        exportgraphics(f, fname, 'ContentType', 'vector', 'BackgroundColor', 'white');
    else
        f.PaperUnits = 'centimeters';
        pos = f.Position;  f.PaperSize = pos(3:4);  f.PaperPosition = [0 0 pos(3:4)];
        print(f, fname, '-dpdf', '-painters');
    end
    fprintf('saved %s\n', fname);
end

% ---- from Section5_2_3_release_fix.m (extract_robust_recovery, unchanged logic) ----
function [t_out, p_out] = extract_recovery_release_fix(T, p_col, dt_nom, prompt_time, window_sec)
    t_out = []; p_out = [];
    vars = T.Properties.VariableNames;
    if ~ismember(p_col, vars), return; end
    time_idx = find(contains(lower(vars), 'time'), 1);
    if ~isempty(time_idx), t = T{:, time_idx}; else, t = (0:height(T)-1)' * dt_nom; end
    p = T.(p_col);
    n_tail = min(round(1.5 / dt_nom), length(p));
    p_eq = mean(p(end - n_tail + 1 : end));
    err = p - p_eq;

    % fallback criterion (steepest descent of the error)
    idx_search_start = max(1, find(t >= (prompt_time - 0.4), 1, 'first'));
    idx_search_end   = max(idx_search_start + 10, length(t) - n_tail);
    sub_t   = t(idx_search_start:idx_search_end);
    sub_err = err(idx_search_start:idx_search_end);
    dt_act = mean(diff(sub_t));
    if isnan(dt_act) || dt_act <= 0, dt_act = dt_nom; end
    d_err_smooth = movmean(gradient(abs(sub_err), dt_act), max(5, round(0.04 / dt_act)));
    [min_slope, loc_min] = min(d_err_smooth);
    rel_offset = find(d_err_smooth(1:loc_min) >= 0.06 * min_slope, 1, 'last');
    if isempty(rel_offset)
        rel_idx = max(idx_search_start, idx_search_start + loc_min - 1 - round(0.05 / dt_act));
    else
        rel_idx = idx_search_start + rel_offset - 1;
    end

    % release fix (30/10/2026): t = 0 when the force after the dead zone falls
    % below 25 % of its hold level (6-7 s) and stays there for 0.3 s
    f_col = sprintf('CorrectedForce_%s', erase(p_col, 'Actual_'));
    if ismember(f_col, vars)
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
    n_pts   = min(round(window_sec / dt_act), length(t) - rel_idx);
    t_out = t(rel_idx:rel_idx + n_pts) - t(rel_idx);
    p_out = err(rel_idx:rel_idx + n_pts);
end

% ---- from SEC_5_5_vfilt.m (load_run and find_events, unchanged logic) ----
function r = load_run(f)
    fid = fopen(f, 'r');  hdr = strtrim(strsplit(fgetl(fid), ','));  fclose(fid);
    A = readmatrix(f, 'NumHeaderLines', 1);
    c = @(name) A(:, find(strcmp(hdr, name), 1));
    r.t  = c('Time(s)');
    F    = [c('FiltFx') c('FiltFy') c('FiltFz')];
    P    = [c('ActX') c('ActY') c('ActZ')];
    Rf   = [c('RefX') c('RefY') c('RefZ')];
    dx   = P(:,1) - Rf(:,1);
    sgn  = 1;  if min(dx) < -max(dx), sgn = -1; end   % pushes along -x -> positive displacement
    r.Fn = sqrt(sum(F.^2, 2));
    r.x  = sgn*dx*1e3;                                 % displacement along the push [mm]
    r.Dx = c('Dx');
end

function ev = find_events(r, Fon, tmin)
    ev = zeros(0,2);  on = false;  i0 = 1;
    for i = 1:numel(r.Fn)
        if ~on && r.Fn(i) > Fon
            on = true;  i0 = i;
        elseif on && r.Fn(i) < Fon
            on = false;
            if r.t(i) - r.t(i0) > tmin, ev(end+1,:) = [i0 i]; end %#ok<AGROW>
        end
    end
end
