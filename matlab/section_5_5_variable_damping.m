% =========================================================================
% section_5_5_variable_damping.m
% Thesis Section 5.5 -- variable vs fixed damping (T1-T4C trials)
%
% Generates : Figure_5_5_Push_Release, Release_All, Metrics, Damping_Validation, table_sec_5_5.tex,
%             event_metrics_5_5.csv, summary_5_5.csv, rest_T4A.csv
%             (version with F_dyn and D_app at the peak of the 12 Hz filtered speed)
% Data read : data/raw/VarAdm_test/VarAdm_<TEST>_<MODE>_r<REP>.csv
%             (recorded with src/apps/main_adm_var.cpp)
% Outputs   : matlab/figures/sec_5_5/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
%% =========================================================================
%  Section 5.5 -- Variable admittance: figures, LaTeX tables and metrics
%  MATLAB R2019b or newer (uses readmatrix, tiledlayout, exportgraphics*)
%  (*) if exportgraphics is not available (R2019b), print() is used instead.
%
%  Files expected in DATA_FOLDER:  VarAdm_<TEST>_<MODE>_r<REP>.csv
%     TEST: T1, T2, T4A, T4B, T4C      MODE: XI1, XI08, VAR, XIMIN
%  Outputs in OUT_DIR:
%     Figure_5_5_Push_Release.png, Figure_5_5_Release_All.png,
%     Figure_5_5_Metrics.png, Figure_5_5_Damping_Validation.png,
%     table_sec_5_5.tex, event_metrics_5_5.csv, summary_5_5.csv, rest_T4A.csv
%% =========================================================================
clear; close all; clc;

% ------------------------------- CONFIG ----------------------------------
DATA_FOLDER = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'VarAdm_test');
OUT_DIR     = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_5');   % F_dyn and D_app at the peak of the 12 Hz filtered speed
K         = 200;     % translational stiffness [N/m]
F_ON      = 4.0;     % event: |F| above this [N] ...
T_MIN     = 0.3;     % ... for at least this long [s]
SETTLE_MM = 5.0;     % settling band after release [mm]
DCRIT     = 80;      % critical damping in x [Ns/m] (law curve)
XI_MIN    = 0.25;  BETA = 0.08;          % variable law (law curve)

MODES = {'XI1','XI08','VAR','XIMIN'};
LBL   = {'Fixed \xi = 1','Fixed \xi = 0.8','Variable \xi(F)','Fixed \xi = 0.25'};
TICK  = {'\xi=1','\xi=0.8','Var.','\xi=0.25'};
COL   = [0.122 0.306 0.475;    % XI1   dark blue
         0.435 0.659 0.863;    % XI08  light blue
         0.851 0.325 0.118;    % VAR   orange
         0.549 0.549 0.549];   % XIMIN grey
if ~exist(OUT_DIR,'dir'), mkdir(OUT_DIR); end
set(groot,'defaultAxesFontSize',9,'defaultAxesBox','off', ...
          'defaultAxesXGrid','on','defaultAxesYGrid','on','defaultAxesGridAlpha',0.15);

%% ------------------------- METRICS OF ALL PUSHES -------------------------
TESTS = {'T1','T2','T4C'};
E = table();                                  % one row per push
for it = 1:numel(TESTS)
    for im = 1:numel(MODES)
        for rep = 1:5
            f = run_file(DATA_FOLDER, TESTS{it}, MODES{im}, rep);
            if ~isfile(f), continue; end
            r  = load_run(f);
            ev = find_events(r, F_ON, T_MIN);
            M  = push_metrics(r, ev, K, SETTLE_MM);
            if isempty(M), continue; end
            M.test = repmat(TESTS(it), height(M), 1);
            M.mode = repmat(MODES(im), height(M), 1);
            M.rep  = repmat(rep, height(M), 1);
            E = [E; M]; %#ok<AGROW>
        end
    end
end
E.push_over_pct = 100*(E.x_max - E.x_hold)./E.x_hold;
writetable(E, fullfile(OUT_DIR,'event_metrics_5_5.csv'));
fprintf('%d pushes analysed\n', height(E));

% summary (mean and std per test x mode)
vars = {'v_push','t90','F_dyn','D_app','D_set','W','overshoot','over_pct','n_cross','t_settle','push_over_pct'};
S = table();
for it = 1:numel(TESTS)
    for im = 1:numel(MODES)
        q = E(strcmp(E.test,TESTS{it}) & strcmp(E.mode,MODES{im}), :);
        if isempty(q), continue; end
        row = table(TESTS(it), MODES(im), height(q), 'VariableNames', {'test','mode','n'});
        for v = 1:numel(vars)
            row.([vars{v} '_mean']) = mean(q.(vars{v}), 'omitnan');
            row.([vars{v} '_sd'])   = std(q.(vars{v}), 'omitnan');
        end
        S = [S; row]; %#ok<AGROW>
    end
end
writetable(S, fullfile(OUT_DIR,'summary_5_5.csv'));
disp(S(:, {'test','mode','n','v_push_mean','t90_mean','F_dyn_mean','D_app_mean','D_set_mean', ...
           'W_mean','over_pct_mean','n_cross_mean','t_settle_mean'}));

% rest test (T4A)
R = table();
for im = 1:numel(MODES)
    f = run_file(DATA_FOLDER, 'T4A', MODES{im}, 1);
    if ~isfile(f), continue; end
    r = load_run(f);
    R = [R; table(MODES(im), sqrt(mean(r.e.^2)), sqrt(mean(r.vn.^2))*1e3, sqrt(mean(r.Fn.^2)), ...
          'VariableNames', {'mode','e_rms_mm','v_rms_mms','F_rms_N'})]; %#ok<AGROW>
end
if ~isempty(R), writetable(R, fullfile(OUT_DIR,'rest_T4A.csv')); disp(R); end

%% ----------------------------- LaTeX TABLES ------------------------------
fid = fopen(fullfile(OUT_DIR,'table_sec_5_5.tex'),'w');
fprintf(fid, ['\\begin{table}[htbp]\n\\centering\n\\caption{Guidance phase (T1: push of $\\approx$100~mm; ' ...
    'T2: force held at $\\approx$15~N). Mean $\\pm$ standard deviation over the pushes ($n=15$ in T1, $n=9$ in T2). ' ...
    '$F_{dyn}$ and $D_{app}$ are evaluated at the peak speed.}\n\\label{tab:varadm_push}\n\\small\n' ...
    '\\begin{tabular}{llccccc}\n\\toprule\n' ...
    'Test & Condition & $v_{\\max}$ (mm/s) & $t_{90}$ (s) & $F_{dyn}$ (N) & $D_{app}$ / $D_{set}$ (Ns/m) & $W$ (J) \\\\\n\\midrule\n']);
TT = {'T1','T2'};
for it = 1:2
    for im = 1:numel(MODES)
        fprintf(fid, '%s & %s & %s & %s & %s & %s / %.0f & %s \\\\\n', TT{it}, tex_lbl(im), ...
            pm(S,TT{it},MODES{im},'v_push',0), pm(S,TT{it},MODES{im},'t90',2), ...
            pm(S,TT{it},MODES{im},'F_dyn',1), pm(S,TT{it},MODES{im},'D_app',0), ...
            getm(S,TT{it},MODES{im},'D_set_mean'), pm(S,TT{it},MODES{im},'W',2));
    end
    if it == 1, fprintf(fid,'\\midrule\n'); end
end
fprintf(fid,'\\bottomrule\n\\end{tabular}\n\\end{table}\n\n');
fprintf(fid, ['\\begin{table}[htbp]\n\\centering\n\\caption{Response after release. Overshoot past the rest point ' ...
    '(mm and \\%% of the peak displacement after release), number of crossings of the rest point and settling time ' ...
    'to within 5~mm.}\n\\label{tab:varadm_release}\n\\small\n\\begin{tabular}{llcccc}\n\\toprule\n' ...
    'Test & Condition & Overshoot (mm) & Overshoot (\\%%) & Crossings & $t_s$ (s) \\\\\n\\midrule\n']);
for it = 1:numel(TESTS)
    for im = 1:numel(MODES)
        fprintf(fid, '%s & %s & %s & %s & %s & %s \\\\\n', TESTS{it}, tex_lbl(im), ...
            pm(S,TESTS{it},MODES{im},'overshoot',1), pm(S,TESTS{it},MODES{im},'over_pct',0), ...
            pm(S,TESTS{it},MODES{im},'n_cross',1), pm(S,TESTS{it},MODES{im},'t_settle',2));
    end
    if it < numel(TESTS), fprintf(fid,'\\midrule\n'); end
end
fprintf(fid,'\\bottomrule\n\\end{tabular}\n\\end{table}\n');
fclose(fid);

%% ----------------- FIGURE 1: representative push (T1 | T2) ---------------
f1 = figure('Color','w','Units','centimeters','Position',[2 2 19 18]);
tl = tiledlayout(4, 2, 'TileSpacing','compact', 'Padding','compact');
ttl = {'T1: push and release','T2: force held at 15 N'};
ylab = {'Displacement [mm]','||F|| [N]','||v|| [mm/s]','D_x [Ns/m]'};
ax1 = gobjects(4,2);
for c = 1:2
    for row = 1:4
        ax1(row,c) = nexttile(tl, (row-1)*2 + c); hold(ax1(row,c),'on');
    end
    for im = 1:numel(MODES)
        f = run_file(DATA_FOLDER, TT{c}, MODES{im}, 1);
        if ~isfile(f), continue; end
        r  = load_run(f);
        ev = find_events(r, F_ON, T_MIN);
        if isempty(ev), continue; end
        k  = min(2, size(ev,1));                       % second push of the trial
        a  = ev(k,1);  b = ev(k,2);
        t0 = r.t - r.t(b);
        s  = max(a-400,1) : min(b+1750, numel(t0));
        y  = {r.x(s), r.Fn(s), r.vn(s)*1e3, r.Dx(s)};
        for row = 1:4
            plot(ax1(row,c), t0(s), y{row}, 'Color', COL(im,:), 'LineWidth', 1.0);
        end
    end
    for row = 1:4
        xline(ax1(row,c), 0, ':k', 'HandleVisibility','off');
        if c == 1, ylabel(ax1(row,c), ylab{row}); end
    end
    title(ax1(1,c), ttl{c}, 'FontWeight','normal');
    xlabel(ax1(4,c), 'Time from release [s]');
    linkaxes(ax1(:,c), 'x');
end
% Revision 04/12/2026: the legend was inside the T1 displacement panel and covered the curves.
% One shared legend, in a single row below all the panels.
lg1 = legend(ax1(1,1), LBL, 'Orientation','horizontal', 'NumColumns',4, 'FontSize',7, 'Box','off');
try
    lg1.Layout.Tile = 'south';            % R2020b+: legend in its own tile below the layout
catch
    lg1.Location = 'southoutside';        % older releases
end
save_fig(f1, fullfile(OUT_DIR,'Figure_5_5_Push_Release.png'));

%% ------------- FIGURE 2: all releases (T1 + T4C), normalised -------------
f2 = figure('Color','w','Units','centimeters','Position',[2 2 19 6.5]);
tl = tiledlayout(1, 4, 'TileSpacing','compact', 'Padding','compact');
for im = 1:numel(MODES)
    ax = nexttile(tl); hold(ax,'on');
    for TTc = {'T1','T4C'}
        for rep = 1:5
            f = run_file(DATA_FOLDER, TTc{1}, MODES{im}, rep);
            if ~isfile(f), continue; end
            r  = load_run(f);
            ev = find_events(r, F_ON, T_MIN);
            for k = 1:size(ev,1)
                b = ev(k,2);
                if k < size(ev,1), nxt = ev(k+1,1); else, nxt = numel(r.t); end
                stop = min(nxt, b+1500);
                [~, j] = max(r.x(b:stop));  ipk = b + j - 1;        % start at the peak after release
                s = ipk:stop;
                plot(ax, r.t(s) - r.t(ipk), r.x(s)/r.x(ipk), 'Color', [COL(im,:) 0.6], 'LineWidth', 0.6);
            end
        end
    end
    yline(ax, 0, 'k');  xlim(ax, [0 2.5]);  ylim(ax, [-0.6 1.1]);
    title(ax, LBL{im}, 'FontWeight','normal');  xlabel(ax, 'Time [s]');
    if im == 1, ylabel(ax, 'x / x_{peak}'); else, ax.YTickLabel = []; end
end
save_fig(f2, fullfile(OUT_DIR,'Figure_5_5_Release_All.png'));

%% ----------------------- FIGURE 3: metrics per push ----------------------
f3 = figure('Color','w','Units','centimeters','Position',[2 2 19 11.5]);
tl = tiledlayout(2, 3, 'TileSpacing','compact', 'Padding','compact');
spec = { {'T1'},        'v_push',   'Peak speed [mm/s]';
         {'T1'},        'F_dyn',    {'Damping force at','peak speed [N]'};
         {'T1'},        't90',      't_{90} [s]';
         {'T1'},        'W',        'Operator work [J]';
         {'T1','T4C'},  'over_pct', {'Overshoot after','release [%]'};
         {'T1','T4C'},  't_settle', 'Settling time [s]' };
rng(0);
for p = 1:size(spec,1)
    ax = nexttile(tl); hold(ax,'on');
    for im = 1:numel(MODES)
        sel = ismember(E.test, spec{p,1}) & strcmp(E.mode, MODES{im});
        y = E.(spec{p,2})(sel);
        if isempty(y), continue; end
        xj = im + (rand(size(y)) - 0.5)*0.26;
        scatter(ax, xj, y, 12, COL(im,:), 'filled', 'MarkerFaceAlpha', 0.75);
        plot(ax, im + [-0.25 0.25], mean(y,'omitnan')*[1 1], 'k', 'LineWidth', 1.2);
    end
    set(ax, 'XTick', 1:4, 'XTickLabel', TICK, 'XLim', [0.5 4.5]);
    yl = ylim(ax); ylim(ax, [0 yl(2)]);
    ylabel(ax, spec{p,3});
end
save_fig(f3, fullfile(OUT_DIR,'Figure_5_5_Metrics.png'));

%% --------------------- FIGURE 4: damping validation ----------------------
f4 = figure('Color','w','Units','centimeters','Position',[2 2 18.5 7.5]);
tl = tiledlayout(1, 2, 'TileSpacing','compact', 'Padding','compact');
ax = nexttile(tl); hold(ax,'on');
for im = 1:numel(MODES)
    q = E(strcmp(E.test,'T1') & strcmp(E.mode,MODES{im}), :);
    scatter(ax, q.D_set, q.D_app, 16, COL(im,:), 'filled', 'MarkerFaceAlpha', 0.8);
end
plot(ax, [0 90], [0 90], ':k', 'HandleVisibility','off');
axis(ax, [0 90 0 90]);
xlabel(ax, 'D_x commanded [Ns/m]');  ylabel(ax, 'D_{app} = F_{dyn}/v [Ns/m]');
legend(ax, LBL, 'Location','northwest', 'FontSize',7, 'Box','off');

ax = nexttile(tl); hold(ax,'on');
xs = []; ys = [];
for TTc = {'T1','T2'}
    for rep = 1:5
        f = run_file(DATA_FOLDER, TTc{1}, 'VAR', rep);
        if ~isfile(f), continue; end
        r = load_run(f);
        xs = [xs; abs(r.FaxRaw(1:10:end))]; ys = [ys; r.Dx(1:10:end)]; %#ok<AGROW>
    end
end
scatter(ax, xs, ys, 5, COL(3,:), 'filled', 'MarkerFaceAlpha', 0.35);
ff = linspace(0, 40, 200);
plot(ax, ff, XI_MIN*DCRIT + (1-XI_MIN)*DCRIT*exp(-BETA*ff), '--k', 'LineWidth', 0.8);
ylim(ax, [0 90]);
xlabel(ax, '|F_{a,x}| [N]');  ylabel(ax, 'D_x [Ns/m]');
legend(ax, {'Logged (T1, T2)','D_{min} + (D_{crit}-D_{min}) e^{-\beta |F_a|}'}, 'FontSize',7, 'Box','off');
save_fig(f4, fullfile(OUT_DIR,'Figure_5_5_Damping_Validation.png'));

fprintf('Done. Outputs in %s\n', OUT_DIR);

%% =========================================================================
%                              LOCAL FUNCTIONS
%% =========================================================================
function f = run_file(folder, test, mode, rep)
    f = fullfile(folder, sprintf('VarAdm_%s_%s_r%d.csv', test, mode, rep));
end

function r = load_run(f)
    fid = fopen(f, 'r');  hdr = strtrim(strsplit(fgetl(fid), ','));  fclose(fid);
    A = readmatrix(f, 'NumHeaderLines', 1);
    c = @(name) A(:, find(strcmp(hdr, name), 1));
    r.t  = c('Time(s)');
    F    = [c('FiltFx') c('FiltFy') c('FiltFz')];
    P    = [c('ActX') c('ActY') c('ActZ')];
    Rf   = [c('RefX') c('RefY') c('RefZ')];
    V    = [c('Vx') c('Vy') c('Vz')];
    dx   = P(:,1) - Rf(:,1);
    sgn  = 1;  if min(dx) < -max(dx), sgn = -1; end   % pushes along -x -> positive displacement
    r.F  = F;   r.Fn = sqrt(sum(F.^2, 2));
    r.V  = V;   r.vn = sqrt(sum(V.^2, 2));
    r.x  = sgn*dx*1e3;                                 % displacement along the push [mm]
    r.e  = sqrt(sum((P - Rf).^2, 2))*1e3;              % position error norm [mm]
    r.Fa = sgn*c('ActiveFx');                          % active force along the push [N]
    r.FaxRaw = c('ActiveFx');
    r.vx = sgn*c('Vx');
    a_f  = 1 - exp(-2*pi*12*0.002);                    % same 12 Hz filter as the controller
    Vf   = filter(a_f, [1, -(1-a_f)], V, (1-a_f)*V(1,:));
    r.vfn = sqrt(sum(Vf.^2, 2));
    r.vfx = sgn*Vf(:,1);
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

function M = push_metrics(r, ev, K, settle_mm)
    n = size(ev,1);
    z = nan(n,1);
    M = table(z,z,z,z,z,z,z,z,z,z,z,z,z,z,z,z,z, 'VariableNames', ...
        {'t_on','t_rel','x_max','t90','F_peak','v_push','F_dyn','D_app','D_set','W', ...
         'x_rel','overshoot','over_pct','t_settle','n_cross','x_hold','Fa_hold'});
    for k = 1:n
        a = ev(k,1);  b = ev(k,2);
        if k < n, nxt = ev(k+1,1); else, nxt = numel(r.t); end
        seg = a:b-1;
        xm  = max(r.x(seg));
        i90 = a - 1 + find(r.x(seg) >= 0.9*xm, 1, 'first');
        [vmax, j] = max(r.vn(seg));  ip = a + j - 1;              % peak speed: acceleration ~ 0
        [~, jf] = max(r.vfn(seg));  iq = a + jf - 1;              % peak of the filtered speed (damping term)
        Fdyn = r.Fa(iq) - K*r.x(iq)/1e3;                          % force not taken by the spring
        W    = trapz(r.t(seg), sum(r.F(seg,:).*r.V(seg,:), 2));
        w    = b:nxt-1;
        xpk  = max([r.x(b); r.x(w)]);
        over = max(0, -min(r.x(w)));
        tt   = r.t(w) - r.t(b);   ee = r.e(w);
        bad  = find(ee > settle_mm);
        if isempty(bad), ts = 0; elseif bad(end) < numel(tt), ts = tt(bad(end)+1); else, ts = NaN; end
        s = 0; nz = 0;                                            % crossings of the rest point (2 mm hysteresis)
        for xv = r.x(w).'
            if xv > 2 && s <= 0, nz = nz + (s < 0); s = 1;
            elseif xv < -2 && s >= 0, nz = nz + (s > 0); s = -1;
            end
        end
        h = a + floor((b-a)/2) : b-1;
        M{k,:} = [r.t(a), r.t(b), xm, r.t(i90)-r.t(a), max(r.Fn(seg)), vmax*1e3, Fdyn, ...
                  Fdyn/max(r.vfx(iq),1e-3), r.Dx(iq), W, r.x(b), over, 100*over/max(xpk,1e-6), ...
                  ts, nz, median(r.x(h)), median(r.Fa(h))];
    end
end

function v = getm(S, test, mode, col)
    q = S(strcmp(S.test,test) & strcmp(S.mode,mode), :);
    if isempty(q), v = NaN; else, v = q.(col); end
end

function s = pm(S, test, mode, var, nd)
    m = getm(S, test, mode, [var '_mean']);  sd = getm(S, test, mode, [var '_sd']);
    if isnan(m), s = '--'; else, s = sprintf(['%.' num2str(nd) 'f $\\pm$ %.' num2str(nd) 'f'], m, sd); end
end

function s = tex_lbl(im)
    L = {'Fixed $\xi=1$','Fixed $\xi=0.8$','Variable $\xi(F)$','Fixed $\xi=0.25$'};
    s = L{im};
end

function save_fig(f, fname)
    if exist('exportgraphics','file') == 2
        exportgraphics(f, fname, 'Resolution', 300);
    else
        set(f, 'PaperPositionMode', 'auto');  print(f, fname, '-dpng', '-r300');
    end
    fprintf('saved %s\n', fname);
end