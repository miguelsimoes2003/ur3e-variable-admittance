% =========================================================================
% section_5_5_t4b_shaking.m
% Thesis Section 5.5 -- T4B shaking trial (1-3 Hz) table and figure
%
% Generates : Figure_5_5_Shaking, table_T4B.tex, table_T4B.csv
% Data read : data/raw/VarAdm_test/VarAdm_T4B_<MODE>_r<REP>.csv
%             (recorded with src/apps/main_adm_var.cpp, TEST = T4B)
% Outputs   : matlab/figures/sec_5_5/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.5 - T4B shaking test (variable admittance)
% Figure_5_5_Shaking.png, table_T4B.csv and table_T4B.tex (LaTeX table)
% r1 was a gentle trial (6-8 N, below the planned excitation) and is not used;
% the analysis uses r2 and r3.
% =========================================================================
clear; clc; close all;
S = thesis_style();   % common figure style (thesis_style.m / thesis_save.m in the same folder)

% -------------------------------------------------------------------------
% 1. USER CONFIGURATION
% -------------------------------------------------------------------------
data_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'VarAdm_test');
out_dir     = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_5');
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

F_DZ    = 3.5;        % dead zone on |f| [N]
V_LIM   = 250;        % Cartesian speed limit [mm/s]
REPS    = [2 3];      % trials used in the analysis
REP_FIG = 2;          % trial shown in the figure
T_WIN   = [-12 4];    % time window of the figure, relative to the release [s]

modes  = {'XI1', 'XI08', 'VAR', 'XIMIN'};
labels = {'Fixed \xi = 1', 'Fixed \xi = 0.8', 'Variable \xi(F)', 'Fixed \xi = 0.25'};
labels_tex = {'Fixed $\xi=1$', 'Fixed $\xi=0.8$', 'Variable $\xi(F)$', 'Fixed $\xi=0.25$'};
cols = [0.122 0.306 0.475;     % xi = 1     (dark blue)
        0.435 0.659 0.863;     % xi = 0.8   (light blue)
        0.851 0.325 0.118;     % variable   (orange)
        0.549 0.549 0.549];    % xi = 0.25  (grey)

% -------------------------------------------------------------------------
% 2. METRICS
% -------------------------------------------------------------------------
res  = struct('mode', {}, 'rep', {}, 'f_Hz', {}, 'F_peak', {}, 'Fx_rms', {}, 'x_pp', {}, ...
              'v_rms', {}, 'lim_frac', {}, 'Dx_min', {}, 'Dx_mean', {}, 'brake_frac', {}, ...
              'crossings', {}, 't_stop', {});
runs = cell(1, numel(modes));

for k = 1:numel(modes)
    for r = REPS
        fn = fullfile(data_folder, sprintf('VarAdm_T4B_%s_r%d.csv', modes{k}, r));
        if ~isfile(fn)
            fprintf('[Warning] missing %s\n', fn);
            continue
        end
        [m, run] = analyse_t4b(fn, F_DZ, V_LIM);
        m.mode = modes{k}; m.rep = r;
        res(end+1) = m; %#ok<SAGROW>
        if r == REP_FIG, runs{k} = run; end
    end
end

tab = struct2table(res);
writetable(tab, fullfile(out_dir, 'table_T4B.csv'));
disp(tab);

% -------------------------------------------------------------------------
% 3. LATEX TABLE (mean +- std over the trials)
% -------------------------------------------------------------------------
fid = fopen(fullfile(out_dir, 'table_T4B.tex'), 'w');
L = {};
L{end+1} = '\begin{table}[htbp]';
L{end+1} = '\centering';
L{end+1} = sprintf(['\\caption{Shaking test (T4B), mean $\\pm$ standard deviation over %d trials per condition. ' ...
                    'Brake fraction: share of the power exchanged along $x$ in which the hand was slowing the robot down.}'], numel(REPS));
L{end+1} = '\label{tab:varadm_shaking}';
L{end+1} = '\footnotesize';
L{end+1} = '\setlength{\tabcolsep}{4pt}';
L{end+1} = '\begin{tabular}{lccccccc}';
L{end+1} = '\toprule';
L{end+1} = ['Condition & $f$ (Hz) & $\|F\|_{\max}$ (N) & $x_{pp}$ (mm) & $v_{rms}$ (mm/s) & ' ...
            'Brake frac. & Crossings & $t_{stop}$ (s) \\'];
L{end+1} = '\midrule';
for k = 1:numel(modes)
    q = tab(strcmp(tab.mode, modes{k}), :);
    if isempty(q), continue; end
    L{end+1} = [labels_tex{k}, ' & ', ms(q.f_Hz, '%.2f'), ' & ', ms(q.F_peak, '%.0f'), ' & ', ...
                ms(q.x_pp, '%.0f'), ' & ', ms(q.v_rms, '%.0f'), ' & ', ms(q.brake_frac, '%.2f'), ' & ', ...
                ms(q.crossings, '%.0f'), ' & ', ms(q.t_stop, '%.1f'), ' \\']; %#ok<SAGROW>
end
L{end+1} = '\bottomrule';
L{end+1} = '\end{tabular}';
L{end+1} = '\end{table}';
for i = 1:numel(L), fprintf(fid, '%s\n', L{i}); end
fclose(fid);
fprintf('saved %s\n', fullfile(out_dir, 'table_T4B.tex'));

% -------------------------------------------------------------------------
% 4. FIGURE: x, |F|, |v| and D_x for one trial per condition, aligned at the release
% -------------------------------------------------------------------------
fig = figure('Name', 'Section 5.5 - T4B shaking', 'Position', [60 40 1150 950], 'Color', 'w');
ylab = {'x [mm]', '||F|| [N]', '||v|| [mm/s]', 'D_x [Ns/m]'};
ax = gobjects(4, numel(modes));

for k = 1:numel(modes)
    q = runs{k};
    for row = 1:4
        ax(row, k) = subplot(4, numel(modes), (row-1)*numel(modes) + k);
        hold(ax(row, k), 'on'); grid(ax(row, k), 'on');
    end
    if isempty(q), continue; end
    w = q.t > T_WIN(1) & q.t < T_WIN(2);
    plot(ax(1, k), q.t(w), q.x(w),  'Color', cols(k, :), 'LineWidth', 0.9);
    plot(ax(2, k), q.t(w), q.Fn(w), 'Color', cols(k, :), 'LineWidth', 0.7);
    yline(ax(2, k), F_DZ, '--k', 'LineWidth', 0.7);
    plot(ax(3, k), q.t(w), q.vn(w), 'Color', cols(k, :), 'LineWidth', 0.7);
    yline(ax(3, k), V_LIM, '--', 'Color', [0.69 0.19 0.19], 'LineWidth', 0.8);
    plot(ax(4, k), q.t(w), q.Dx(w), 'Color', cols(k, :), 'LineWidth', 0.8);
    title(ax(1, k), labels{k});
    xlabel(ax(4, k), 'Time from release [s]');
end

for row = 1:4
    for k = 1:numel(modes)
        xline(ax(row, k), 0, ':k', 'LineWidth', 0.7);
        xlim(ax(row, k), T_WIN);
        if row < 4, xticklabels(ax(row, k), {}); end
        if k > 1, yticklabels(ax(row, k), {}); end
    end
    ylabel(ax(row, 1), ylab{row});
    linkaxes(ax(row, :), 'y');
end
ylim(ax(4, 1), [0 90]);

thesis_save(fig, fullfile(out_dir, 'Figure_5_5_Shaking.png'), 17);

% =========================================================================
% LOCAL FUNCTIONS
% =========================================================================
function [m, run] = analyse_t4b(fn, F_DZ, V_LIM)
    T  = readtable(fn, 'VariableNamingRule', 'preserve');
    t  = T.('Time(s)');  t = t - t(1);
    Fn = sqrt(T.FiltFx.^2 + T.FiltFy.^2 + T.FiltFz.^2);
    on = find(Fn > F_DZ);  a = on(1);  b = on(end);         % shaking: first to last sample above the dead zone
    s  = a:b;  T_sh = t(b) - t(a);

    x  = (T.ActX - T.RefX) * 1e3;                            % [mm]
    vx = T.Vx * 1e3;                                         % [mm/s]
    vn = sqrt(T.Vx.^2 + T.Vy.^2 + T.Vz.^2) * 1e3;            % [mm/s]
    fx = T.FiltFx;

    xs   = x(s) - mean(x(s));
    f_sh = sum(diff(sign(xs)) ~= 0) / 2 / T_sh;              % shaking frequency from the zero crossings

    P    = fx .* vx / 1e3;                                   % power delivered by the hand along x [W]
    Wpos = trapz(t(s), max(P(s), 0));
    Wneg = -trapz(t(s), min(P(s), 0));

    xr = x(b:end);  vr = vx(b:end);  tr = t(b:end) - t(b);   % after the release
    sg = sign(xr(abs(xr) > 0.5));
    i5 = find(abs(vr) > 5);
    if isempty(i5), t_stop = 0; else, t_stop = tr(i5(end)); end

    m = struct('mode', '', 'rep', 0, 'f_Hz', f_sh, 'F_peak', max(Fn(s)), ...
               'Fx_rms', sqrt(mean(fx(s).^2)), 'x_pp', max(x(s)) - min(x(s)), ...
               'v_rms', sqrt(mean(vx(s).^2)), 'lim_frac', mean(vn(s) > 0.98 * V_LIM), ...
               'Dx_min', min(T.Dx), 'Dx_mean', mean(T.Dx(s)), 'brake_frac', Wneg / (Wpos + Wneg), ...
               'crossings', sum(diff(sg) ~= 0), 't_stop', t_stop);
    run = struct('t', t - t(b), 'x', x, 'Fn', Fn, 'vn', vn, 'Dx', T.Dx);
end

function str = ms(v, fmt)
% 'mean $\pm$ std' for the LaTeX table
    if numel(v) > 1, sd = std(v); else, sd = 0; end
    str = [sprintf(fmt, mean(v)), ' $\pm$ ', sprintf(fmt, sd)];
end
