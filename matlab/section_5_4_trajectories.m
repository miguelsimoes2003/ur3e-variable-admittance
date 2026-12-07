% =========================================================================
% section_5_4_trajectories.m
% Thesis Section 5.4 -- compliant trajectories (linear / circular, elastic / convergence)
%
% Generates : Figure_5_4_Trajectory_3D_{Linear,Circular}, Tracking_Error_Force_Reference,
%             All_Trials_Error, Event_Metrics, Force_vs_Error, table_sec_5_4.tex, event_metrics.csv
% Data read : data/raw/Path_test/UR_Trajectory_*_Log_<n>.csv
%             (recorded with src/apps/adm_speedj*.cpp and Circular_Path.cpp)
% Outputs   : matlab/figures/sec_5_4/ (git-ignored; created if missing)
% How to run: open this file in MATLAB and press Run (the current folder does
%             not matter: paths are relative to this file). thesis_style.m and
%             thesis_save.m must stay in the same folder.
% =========================================================================
% =========================================================================
% SCRIPT: Section 5.4 - Compliant Trajectory Tracking under Perturbations
%
% Strategies  : Convergence (reference PAUSES during contact and resumes
%               once ||e|| <= 5 mm)  vs  Elastic (reference CONTINUES).
% Paths       : Linear (350 mm, 2 round trips) and Circular (quarter arc).
% Runs        : 4 per case (files without suffix, _1, _2, _3). Logs with more
%               than 4 legs (circular convergence: 8) are cut after leg 4 so
%               that every trial has 2 round trips.
%
% Outputs (out_dir):
%   Figure_5_4_Trajectory_3D_Linear.png / _Circular.png (3D, nominal vs actual)
%   Figure_5_4_Tracking_Error_Force_Reference.png (||e||, ||F||, |pd_dot| vs t)
%   Figure_5_4_Event_Metrics.png                  (per-event metrics, all runs)
%   Figure_5_4_Force_vs_Error.png                 (F vs e, spring-law check)
%   table_sec_5_4.tex / event_metrics.csv         (table for the thesis)
%
% Perturbation event = smoothed ||F|| (0.1 s) rises above F_ON and falls
% below F_OFF (hysteresis), lasting more than T_MIN seconds.
% =========================================================================
clear; clc; close all;

%% ------------------------------ CONFIG ----------------------------------
data_folder = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'data', 'raw', 'Path_test');  % folder with the CSV logs
out_dir     = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_4');
REP   = 1;      % run shown in the time-series/path figures (0, 1, 2 or 3)
KP    = 220;    % virtual stiffness used in the trials [N/m]  (CONFIRM)
F_ON  = 8;      % [N]  contact starts
F_OFF = 4;      % [N]  contact ends
T_MIN = 0.5;    % [s]  minimum duration of an event
N_LEGS = 4;     % legs kept per trial (2 round trips); longer logs are cut
TAIL_S = 1.5;   % [s] kept after the end of leg N_LEGS (robot settling)
LEG_MM = struct('lin', 350, 'circ', 350*pi/2);   % path length of one leg [mm]
SMOOTH_N = 50;  % samples (0.1 s at 500 Hz)
if ~exist(out_dir, 'dir'), mkdir(out_dir); end

cB = [0.00 0.45 0.74];  cO = [0.85 0.33 0.10];   % convergence / elastic
modes = {'conv','el'};  cols = {[0.00 0.45 0.74], [0.85 0.33 0.10]};
cases = {'lin_conv','lin_el','circ_conv','circ_el'};
stem  = struct('lin_conv', 'UR_Trajectory_Linear_Convergence_Log', ...
               'lin_el',   'UR_Trajectory_Linear_Elastico_Log', ...
               'circ_conv','UR_Trajectory_RoundTrip_Convergence_Log', ...
               'circ_el',  'UR_Trajectory_Elastico_Log');
suffix = {'', '_1', '_2', '_3'};

%% ------------------------------ LOAD ------------------------------------
runs = struct();
for c = 1:numel(cases)
    key = cases{c};  runs.(key) = cell(1, numel(suffix));
    for s = 1:numel(suffix)
        fn = [stem.(key) suffix{s} '.csv'];
        f  = find_file(data_folder, fn);
        if isempty(f)
            warning('File not found: %s', fn);  runs.(key){s} = [];
        else
            lm = LEG_MM.circ;  if startsWith(key,'lin'), lm = LEG_MM.lin; end
            runs.(key){s} = load_run(f, SMOOTH_N, F_ON, F_OFF, T_MIN, lm, N_LEGS, TAIL_S);
        end
    end
end
rep = REP + 1;   % index in the cell array

%% -------------- FIGURES 1a/1b: 3D PATHS (linear and circular) -----------
modes_long = {'Convergence','Elastic'};
geo = {'lin','circ'};  ttl = {'(a) Linear path','(b) Circular path'};
gname = {'Linear','Circular'};
for g = 1:2
    f1 = figure('Position',[50 50 760 620],'Color','w');
    ax = axes(f1); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    cv = runs.([geo{g} '_conv']){rep};  el = runs.([geo{g} '_el']){rep};
    h = gobjects(0);  lg = {};
    if ~isempty(el)
        h(end+1) = plot3(ax, el.R(:,1)*1e3, el.R(:,2)*1e3, el.R(:,3)*1e3, 'k--', 'LineWidth',1.6);
        lg{end+1} = 'Nominal path p_d';
    end
    if ~isempty(cv)
        h(end+1) = plot3(ax, cv.A(:,1)*1e3, cv.A(:,2)*1e3, cv.A(:,3)*1e3, 'Color',cB, 'LineWidth',1.1);
        lg{end+1} = 'Convergence (pause)';
    end
    if ~isempty(el)
        h(end+1) = plot3(ax, el.A(:,1)*1e3, el.A(:,2)*1e3, el.A(:,3)*1e3, 'Color',cO, 'LineWidth',1.1);
        lg{end+1} = 'Elastic (continuous)';
        h(end+1) = plot3(ax, el.R(1,1)*1e3, el.R(1,2)*1e3, el.R(1,3)*1e3, 's', ...
                         'MarkerSize',7, 'MarkerFaceColor','k', 'MarkerEdgeColor','k');
        lg{end+1} = 'Start';
    end
    mark_events3(ax, cv, cB);  mark_events3(ax, el, cO);   % circles = contact onset
    daspect(ax,[1 1 1]);  view(ax,[-40 25]);
    xlabel(ax,'X [mm]'); ylabel(ax,'Y [mm]'); zlabel(ax,'Z [mm]');
    title(ax, ttl{g}, 'FontWeight','bold');
    legend(ax, h, lg, 'Location','northwest');
    save_fig(f1, fullfile(out_dir, ['Figure_5_4_Trajectory_3D_' gname{g} '.png']));
end

%% ------------- FIGURE 2: ERROR / FORCE / REFERENCE SPEED ----------------
f2 = figure('Position',[80 60 1150 780],'Color','w');
ylab = {'||p_e - p_d|| [mm]','||F|| [N]','|dp_d/dt| [mm/s]'};
for g = 1:2
    for row = 1:3
        ax = subplot(3,2,(row-1)*2+g); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        for k = 1:2
            key = [geo{g} '_' modes{k}];  r = runs.(key){rep};
            col = cols{k};
            if isempty(r), continue; end
            y = {r.e, r.F, r.vs*1e3}; 
            plot(ax, r.t, y{row}, 'Color', col, 'LineWidth', 1.0);
        end
        yl = ylim(ax);  ylim(ax, yl);
        for k = 1:2
            key = [geo{g} '_' modes{k}];  r = runs.(key){rep};
            col = cols{k};
            if isempty(r), continue; end
            for q = 1:size(r.ev,1)
                p = patch(ax, r.t(r.ev(q,[1 2 2 1])), yl([1 1 2 2]), col, ...
                          'FaceAlpha',0.10,'EdgeColor','none','HandleVisibility','off');
                uistack(p,'bottom');
            end
        end
        ylabel(ax, ylab{row});
        if row == 1, title(ax, ttl{g}(5:end), 'FontWeight','bold'); end
        if row == 3, xlabel(ax,'Time [s]'); end
        if row == 1 && g == 1, legend(ax, {'Convergence (pause)','Elastic (continuous)'}, 'Location','northeast'); end
    end
end
save_fig(f2, fullfile(out_dir,'Figure_5_4_Tracking_Error_Force_Reference.png'));

%% ------------- FIGURE 5: ALL TRIALS OVERLAID (repeatability) -------------
f5 = figure('Position',[80 60 1150 700],'Color','w');
for g = 1:2
    for k = 1:2
        ax = subplot(2,2,(k-1)*2+g); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
        key = [geo{g} '_' modes{k}];
        for s = 1:numel(suffix)
            r = runs.(key){s};  if isempty(r), continue; end
            plot(ax, r.t, r.e, 'Color', (0.75*cols{k} + 0.25), 'LineWidth', 0.8);
        end
        if g == 1, ylabel(ax, {modes_long{k}, '||p_e - p_d|| [mm]'}); end
        if k == 1, title(ax, ttl{g}(5:end), 'FontWeight','bold'); end
        if k == 2, xlabel(ax,'Time [s]'); end
    end
end
save_fig(f5, fullfile(out_dir,'Figure_5_4_All_Trials_Error.png'));

%% ------------------------------ METRICS ---------------------------------
% per-event table:  [emax  Fmax  dref  thold  Keff  tresume  trec]
EV = struct();  S = struct();
for c = 1:numel(cases)
    key = cases{c};  mode = 'conv'; if endsWith(key,'_el'), mode = 'el'; end
    M = zeros(0,7);  lags = [];  vpks = [];
    for s = 1:numel(suffix)
        r = runs.(key){s};  if isempty(r), continue; end
        [lag, vpk, m] = run_metrics(r, mode);
        lags(end+1) = lag;  vpks(end+1) = vpk;  M = [M; m]; %#ok<AGROW>
    end
    EV.(key) = M;
    S.(key).lag = mean(lags);  S.(key).vpk = mean(vpks);
end

%% ----------------- FIGURE 3: EVENT METRICS (all runs) -------------------
f3 = figure('Position',[60 60 1250 420],'Color','w');
spec = {1,'Peak error [mm]'; 2,'Peak force [N]'; 3,'Reference advance during contact [mm]'; 5,'Effective stiffness F/||e|| [N/m]'};
for p = 1:4
    ax = subplot(1,4,p); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    for xi = 1:4
        key = cases{xi};  y = EV.(key)(:, spec{p,1});  if isempty(y), continue; end
        col = cB; if endsWith(key,'_el'), col = cO; end
        x = xi + linspace(-0.12, 0.12, numel(y))';
        plot(ax, x, y, 'o', 'MarkerSize',4, 'MarkerFaceColor',col, 'MarkerEdgeColor','none');
        plot(ax, xi+[-0.25 0.25], mean(y)*[1 1], 'k-', 'LineWidth',1.4);
    end
    set(ax,'XTick',1:4,'XTickLabel',{'Lin conv','Lin el','Circ conv','Circ el'});
    ylabel(ax, spec{p,2}); ylim(ax,[0 inf]);
    if p == 4, plot(ax,[0.5 4.5],KP*[1 1],':','Color',[.4 .4 .4]); ylim(ax,[0 300]); end
end
save_fig(f3, fullfile(out_dir,'Figure_5_4_Event_Metrics.png'));

%% ------------------- FIGURE 4: FORCE vs ERROR (spring law) --------------
f4 = figure('Position',[70 70 1100 480],'Color','w');
for g = 1:2
    ax = subplot(1,2,g); hold(ax,'on'); grid(ax,'on'); box(ax,'on');
    for k = 1:2
        key = [geo{g} '_' modes{k}];  col = cols{k};
        for s = 1:numel(suffix)
            r = runs.(key){s};  if isempty(r), continue; end
            for q = 1:size(r.ev,1)
                ii = r.ev(q,1):r.ev(q,2);
                scatter(ax, r.e(ii), r.F(ii), 3, col, 'filled', 'MarkerFaceAlpha',0.3, 'HandleVisibility','off');
            end
        end
    end
    xx = [0 200];  hl = plot(ax, xx, KP*xx/1e3, 'k--', 'LineWidth',1.2);
    hC = plot(ax, nan, nan, 'o', 'Color',cB, 'MarkerFaceColor',cB);
    hE = plot(ax, nan, nan, 'o', 'Color',cO, 'MarkerFaceColor',cO);
    xlabel(ax,'Tracking error ||e|| [mm]'); title(ax, ttl{g}, 'FontWeight','bold');
    if g == 1
        ylabel(ax,'Measured force ||F|| [N]');
        legend(ax,[hC hE hl],{'Convergence (pause)','Elastic (continuous)',sprintf('K_p ||e||, K_p = %g N/m',KP)},'Location','northwest');
    end
end
save_fig(f4, fullfile(out_dir,'Figure_5_4_Force_vs_Error.png'));

%% ------------------------- TABLE (LaTeX + CSV) --------------------------
fid = fopen(fullfile(out_dir,'table_sec_5_4.tex'),'w');
fprintf(fid,'\\begin{table}[htbp]\n\\centering\n');
fprintf(fid,'\\caption{Perturbation metrics of the trajectory tracking trials (mean $\\pm$ standard deviation over all perturbation events).}\n');
fprintf(fid,'\\label{tab:tracking_results}\n\\begin{tabular}{llcccccc}\n\\toprule\n');
fprintf(fid,'Path & Strategy & Events & $\\|e\\|_{\\max}$ (mm) & $\\|F\\|_{\\max}$ (N) & $\\Delta p_d$ (mm) & $t_{\\text{resume}}$ (s) & $t_{\\text{rec}}$ (s) \\\\\n\\midrule\n');
pn = {'Linear','Linear','Circular','Circular'};  mn = {'Convergence','Elastic','Convergence','Elastic'};
for c = 1:4
    M = EV.(cases{c});
    fprintf(fid,'%s & %s & %d & %s & %s & %s & %s & %s \\\\\n', pn{c}, mn{c}, size(M,1), ...
        pm(M(:,1),0), pm(M(:,2),0), pm(M(:,3),0), pm(M(:,6),1), pm(M(:,7),1));
end
fprintf(fid,'\\bottomrule\n\\end{tabular}\n\\end{table}\n');
fclose(fid);

fid = fopen(fullfile(out_dir,'event_metrics.csv'),'w');
fprintf(fid,'case,emax_mm,Fmax_N,dref_mm,thold_s,Keff_Npm,tresume_s,trec_s\n');
for c = 1:4
    M = EV.(cases{c});
    for q = 1:size(M,1), fprintf(fid,'%s,%s\n',cases{c},sprintf('%.4g,',M(q,:))); end
end
fclose(fid);

fprintf('\nSteady tracking lag during motion (mean over runs):\n');
for c = 1:4
    fprintf('  %-10s lag = %5.1f mm   v_peak = %.3f m/s   lag/v = %.3f s   K_eff = %.0f N/m\n', ...
        cases{c}, S.(cases{c}).lag, S.(cases{c}).vpk, S.(cases{c}).lag/1e3/S.(cases{c}).vpk, mean(EV.(cases{c})(:,5)));
end
fprintf('Section 5.4 outputs saved to "%s".\n', out_dir);

% =========================================================================
% LOCAL FUNCTIONS
% =========================================================================
function f = find_file(folder, name)
    f = '';
    c = fullfile(folder, name);
    if exist(c,'file'), f = c; return; end
    m = dir(fullfile(folder,'**',name));
    if ~isempty(m), f = fullfile(m(1).folder, m(1).name); end
end

function r = load_run(fpath, nsm, Fon, Foff, tmin, leg_mm, n_legs, tail_s)
    T  = readtable(fpath);
    t  = get_vec(T, {'Time(s)'});
    R  = [get_vec(T,{'RefX'}),  get_vec(T,{'RefY'}),  get_vec(T,{'RefZ'})];
    A  = [get_vec(T,{'ActX'}),  get_vec(T,{'ActY'}),  get_vec(T,{'ActZ'})];
    Fv = [get_vec(T,{'ForceX'}),get_vec(T,{'ForceY'}),get_vec(T,{'ForceZ'})];
    % --- cut logs with more than n_legs legs (e.g. 8 legs -> first 4) ---
    sR = [0; cumsum(sqrt(sum(diff(R).^2,2)))]*1e3;      % cumulative reference path [mm]
    if sR(end)/leg_mm > n_legs + 0.5
        cut = find(sR >= n_legs*leg_mm - 1, 1, 'first') + round(tail_s/0.002);
        cut = min(cut, numel(t));
        fprintf('[trim] %s: %.1f legs -> %d (now %.1f s)\n', fpath, sR(end)/leg_mm, n_legs, t(cut));
        t = t(1:cut);  R = R(1:cut,:);  A = A(1:cut,:);  Fv = Fv(1:cut,:);
    end
    r.t = t;  r.R = R;  r.A = A;
    r.e = sqrt(sum((A-R).^2,2))*1e3;                 % [mm]
    r.F = sqrt(sum(Fv.^2,2));                        % [N]
    r.v = [0; sqrt(sum(diff(R).^2,2)) ./ max(diff(t),1e-6)];   % |dp_d/dt| [m/s]
    r.vs = movmean(r.v, nsm);
    Fs = movmean(r.F, nsm);
    ev = zeros(0,2);  on = false;  i0 = 1;
    for i = 1:numel(Fs)
        if ~on && Fs(i) > Fon
            on = true;  i0 = i;
        elseif on && Fs(i) < Foff
            on = false;
            if t(i) - t(i0) > tmin, ev(end+1,:) = [i0 i]; end %#ok<AGROW>
        end
    end
    r.ev = ev;
end

function [lag, vpk, M] = run_metrics(r, mode)
    t = r.t;  e = r.e;  F = r.F;  v = r.v;  vs = r.vs;  ev = r.ev;
    mask = true(size(t));
    for q = 1:size(ev,1)
        mask = mask & ~(t > t(ev(q,1))-1 & t < t(ev(q,2))+6);
    end
    tmp = sort(vs(mask));  vref = tmp(max(1, round(0.95*numel(tmp))));
    mov = mask & (vs > 0.9*vref) & (t > 1.5);
    lag = median(e(mov));  vpk = median(vs(mov));
    M = nan(size(ev,1), 7);
    for q = 1:size(ev,1)
        i0 = ev(q,1);  i1 = ev(q,2);  ii = i0:i1;
        big = F(ii) > 8;
        M(q,1) = max(e(ii));
        M(q,2) = max(F(ii));
        M(q,3) = sum(sqrt(sum(diff(r.R(ii,:)).^2,2)))*1e3;
        M(q,4) = t(i1) - t(i0);
        M(q,5) = sum(F(ii(big)).*e(ii(big))) / sum(e(ii(big)).^2) * 1e3;
        if strcmp(mode,'conv')                      % time until the reference moves again
            j = i1;  while j < numel(t) && v(j) < 0.01, j = j+1; end
            M(q,6) = t(j) - t(i1);
        else                                        % time until e returns to the lag band
            k = i1;  while k < numel(t) && e(k) > lag + 10, k = k+1; end
            M(q,7) = t(k) - t(i1);
        end
    end
end

function mark_events3(ax, r, col)
    if isempty(r), return; end
    for q = 1:size(r.ev,1)
        i = r.ev(q,1);
        plot3(ax, r.A(i,1)*1e3, r.A(i,2)*1e3, r.A(i,3)*1e3, 'o', ...
              'MarkerSize',7, 'Color',col, 'LineWidth',1.4, 'HandleVisibility','off');
    end
end

function s = pm(x, nd)
    x = x(~isnan(x));
    if isempty(x), s = '--'; return; end
    s = sprintf(['%.' num2str(nd) 'f $\\pm$ %.' num2str(nd) 'f'], mean(x), std(x));
end

function save_fig(f, fname)
    try
        exportgraphics(f, fname, 'Resolution', 300);
    catch
        print(f, fname, '-dpng', '-r300');
    end
end

function vec = get_vec(T, names)
    vars = regexprep(T.Properties.VariableNames, '[^a-zA-Z0-9]', '');
    vec  = zeros(height(T),1);
    for i = 1:numel(names)
        idx = find(strcmpi(vars, regexprep(names{i},'[^a-zA-Z0-9]','')), 1);
        if ~isempty(idx), vec = T{:,idx}; return; end
    end
    warning('Column not found: %s', names{1});
end