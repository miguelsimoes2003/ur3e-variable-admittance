% =========================================================================
% section_5_3_2_parameter_validation_tfest.m
% Thesis Section 5.3.2 -- validation of the implemented admittance
% parameters with system identification (tfest). Generates the LaTeX table
% tab:tfest_validation and the "measured vs. model" figure of one trial.
%
% Data read : data/raw/Limit_testing_Coupled_Recovery/NormalInercia_Teste_1..8.csv
%             (manual guidance trials, all six axes compliant, recorded with
%             src/apps/Limits_testing_Force.cpp)
% Outputs   : matlab/figures/sec_5_3_2_tfest/
%               Validacao_Parametros_tfest.xlsx  - full table (8 trials x 6 axes)
%               Tabela_Validacao_Parametros.tex  - LaTeX table for Chapter 5
%               Validacao_tfest_Teste_<n>.png    - measured vs. model (one trial)
% How to run: open this file in MATLAB (any current folder) and press Run.
%             Needs the System Identification Toolbox (tfest, iddata).
%             (Originally Validacao_Parametros_tfest.m.)
%
% For each trial (Teste_1 ... Teste_8) and each axis (X,Y,Z,Rx,Ry,Rz) a
% 2nd-order transfer function is estimated with tfest:
%
%        e(s)        b0                1/M
%      ------ = --------------- = --------------------
%       f(s)     s^2 + a1 s + a0   s^2 + 2 xi wn s + wn^2
%
% input  f : CorrectedForce_<axis>  (filtered force/torque at the tip, i.e.
%            the actual input of the admittance law, base-frame axes)
% output e : Actual_<axis> - Target_<axis>  (position deviation [m] or the
%            rotation-vector orientation error [rad])
%
% and the implemented parameters are recovered as
%      K  = a0/b0            (= 1/dcgain)
%      wn = sqrt(a0)
%      xi = a1/(2*sqrt(a0))
%      M  = 1/b0
%
% NOTE: xi and wn are computed directly from the denominator coefficients
% and NOT with damp(). For an overdamped system (two real poles) damp()
% returns xi = 1 for each pole and wn = |pole|, which would hide an
% estimated xi > 1.
% =========================================================================
clear; clc; close all;

%% 1. Configuration
repo_root   = fileparts(fileparts(mfilename('fullpath')));
pasta_dados = fullfile(repo_root, 'data', 'raw', 'Limit_testing_Coupled_Recovery');
pasta_fig   = fullfile(fileparts(mfilename('fullpath')), 'figures', 'sec_5_3_2_tfest');
if ~exist(pasta_fig, 'dir'), mkdir(pasta_fig); end

Posicao_Robo = 'NormalInercia';
Ts           = 0.002;          % 500 Hz control cycle
t_inicio     = 0.0;            % [s] start of the identification window
ensaio_plot  = 3;              % trial shown in the measured vs. model figure

eixos = {'X','Y','Z','Rx','Ry','Rz'};

% Parameters IMPLEMENTED in the controller for each trial (set by hand in
% Limits_testing_Force.cpp before each run).
% Columns: Kx Ky Kz | Krx Kry Krz | Wn (same on the 6 axes) | Xi (same on the 6)
%           Kx   Ky   Kz   Krx  Kry  Krz  Wn  Xi
Param = [  200  200  200  4.5  4.5  1.2   6   1.0 ;   % Teste_1
           220  220  220  4.0  4.0  1.5   6   1.0 ;   % Teste_2
           220  220  220  4.5  4.5  1.5   6   1.0 ;   % Teste_3
           220  220  220  4.5  4.5  1.5   4   1.0 ;   % Teste_4
           220  220  220  4.5  4.5  1.5   8   1.0 ;   % Teste_5 (vibrated)
           250  250  250  2.5  2.5  1.5   6   1.0 ;   % Teste_6
           220  220  220  2.5  2.5  1.5   6   1.0 ;   % Teste_7
           150  150  150  4.5  4.5  1.5   6   1.0 ];  % Teste_8
n_ensaios = size(Param, 1);

% tfest options (output-error model, 2 poles, 0 zeros, continuous time)
opt = tfestOptions('Display', 'off', ...
                   'InitialCondition', 'zero', ...   % robot at rest at the start
                   'EnforceStability', true);
opt.SearchOptions.MaxIterations = 100;

Resultados = table();

%% 2. Loop over trials and axes
for k = 1:n_ensaios
    nome = sprintf('%s_Teste_%d.csv', Posicao_Robo, k);
    caminho = fullfile(pasta_dados, nome);
    if ~isfile(caminho)
        fprintf('Warning: %s not found. Skipping...\n', nome);
        continue;
    end

    opts = detectImportOptions(caminho);
    opts.VariableNamingRule = 'preserve';
    df = readtable(caminho, opts);

    t = df.('Time(s)');
    % The log has a few timing glitches (samples > 2 ms apart), so every
    % signal is resampled onto a uniform 2 ms grid before tfest.
    [t, iu] = unique(t);
    tg = (max(t(1), t_inicio) : Ts : t(end))';

    if k == ensaio_plot
        fig = figure('Color','w','Position',[100 100 1000 700], ...
            'Name', sprintf('Teste_%d: measured vs. tfest model', k));
        tl = tiledlayout(3, 2, 'TileSpacing','compact','Padding','compact');
        title(tl, sprintf('Trial %d: measured vs. identified model', k));
    end

    for j = 1:numel(eixos)
        eixo = eixos{j};

        y = df.(['Actual_' eixo])(iu) - df.(['Target_' eixo])(iu);
        u = df.(['CorrectedForce_' eixo])(iu);
        y = interp1(t, y, tg, 'linear');
        u = interp1(t, u, tg, 'linear');

        % Implemented values
        K_set  = Param(k, j);
        Wn_set = Param(k, 7);
        Xi_set = Param(k, 8);
        M_set  = K_set / Wn_set^2;

        data_id = iddata(y, u, Ts);
        data_id.InputName  = ['F_' eixo];
        data_id.OutputName = ['e_' eixo];

        try
            sys_est = tfest(data_id, 2, 0, opt);

            num = sys_est.Numerator;          % [b0]
            den = sys_est.Denominator;        % [1 a1 a0]
            b0 = num(end) / den(1);
            a1 = den(2)   / den(1);
            a0 = den(3)   / den(1);

            K_est  = a0 / b0;
            Wn_est = sqrt(a0);
            Xi_est = a1 / (2 * sqrt(a0));
            M_est  = 1 / b0;
            Fit    = sys_est.Report.Fit.FitPercent;
        catch ME
            fprintf('Warning: tfest failed for %s, axis %s (%s)\n', nome, eixo, ME.message);
            [K_est, Wn_est, Xi_est, M_est, Fit] = deal(NaN);
        end

        Erro_K  = 100 * (K_est  - K_set)  / K_set;
        Erro_Wn = 100 * (Wn_est - Wn_set) / Wn_set;
        Erro_Xi = 100 * (Xi_est - Xi_set) / Xi_set;
        Erro_M  = 100 * (M_est  - M_set)  / M_set;

        % Column names kept as in the thesis version (Ensaio = trial, Eixo = axis, Erro = error).
        Resultados = [Resultados; table(k, string(eixo), ...
            K_set, K_est, Erro_K, Wn_set, Wn_est, Erro_Wn, ...
            Xi_set, Xi_est, Erro_Xi, M_set, M_est, Erro_M, Fit, ...
            'VariableNames', {'Ensaio','Eixo', ...
            'K_set','K_est','Erro_K_pct','Wn_set','Wn_est','Erro_Wn_pct', ...
            'Xi_set','Xi_est','Erro_Xi_pct','M_set','M_est','Erro_M_pct','Fit_pct'})]; %#ok<AGROW>

        fprintf('Teste_%d %-2s | K %7.2f -> %7.2f (%+5.1f%%) | wn %4.1f -> %5.2f | xi %4.2f -> %5.2f | fit %5.1f%%\n', ...
            k, eixo, K_set, K_est, Erro_K, Wn_set, Wn_est, Xi_set, Xi_est, Fit);

        % Measured vs. model figure for the chosen trial
        if k == ensaio_plot && ~isnan(K_est)
            y_sim = lsim(sys_est, u, tg - tg(1));
            nexttile(tl, (mod(j-1,3))*2 + 1 + (j>3));
            plot(tg, y, 'Color', [0.6 0.6 0.6], 'LineWidth', 1.0); hold on; grid on;
            plot(tg, y_sim, 'b', 'LineWidth', 1.2);
            if j <= 3, ylabel(['e_' eixo ' [m]']); else, ylabel(['e_{' eixo '} [rad]']); end
            title(sprintf('%s: fit = %.1f%%', eixo, Fit));
            if j == 3 || j == 6, xlabel('Time [s]'); end
            if j == 1, legend('Measured','tfest model','Location','best'); end
        end
    end
end

if exist('fig', 'var')
    exportgraphics(fig, fullfile(pasta_fig, sprintf('Validacao_tfest_Teste_%d.png', ensaio_plot)), 'Resolution', 300);
end

%% 3. Full table (Excel)
disp(Resultados);
writetable(Resultados, fullfile(pasta_fig, 'Validacao_Parametros_tfest.xlsx'));

%% 4. Summary per trial (mean over the translational and the rotational axes)
eh_trans = ismember(Resultados.Eixo, ["X","Y","Z"]);
Resumo = table();
for k = unique(Resultados.Ensaio)'
    for grupo = ["trans","rot"]
        if grupo == "trans", idx = Resultados.Ensaio == k &  eh_trans;
        else,                idx = Resultados.Ensaio == k & ~eh_trans; end
        R = Resultados(idx, :);
        Resumo = [Resumo; table(k, grupo, ...
            mean(abs(R.Erro_K_pct),'omitnan'), mean(R.Wn_est,'omitnan'), ...
            mean(R.Xi_est,'omitnan'), mean(R.Fit_pct,'omitnan'), ...
            'VariableNames', {'Ensaio','Grupo','ErroK_medio_abs','Wn_medio','Xi_medio','Fit_medio'})]; %#ok<AGROW>
    end
end
disp(Resumo);

%% 5. LaTeX table for Chapter 5
% One row pair per trial; for each axis: identified K and its error relative
% to the implemented K; range of the identified wn, xi and fit over the
% three axes of each group.
fid = fopen(fullfile(pasta_fig, 'Tabela_Validacao_Parametros.tex'), 'w');
fprintf(fid, '%% Generated automatically by section_5_3_2_parameter_validation_tfest.m (%s)\n', datestr(now));
fprintf(fid, '\\begin{table}[htbp]\n    \\centering\n    \\small\n');
fprintf(fid, '    \\caption{Parameters identified with \\texttt{tfest} in the eight manual guidance trials, compared with the values set in the controller (Table~\\ref{tab:dynamic_trials}). First row of each trial: translation ($X$, $Y$, $Z$); second row: rotation ($R_x$, $R_y$, $R_z$). $\\hat K$: identified stiffness, in N/m or Nm/rad (relative error to the set value in brackets); $\\hat\\omega_n$, $\\hat\\xi$ and fit: range over the three axes of the row.}\n');
fprintf(fid, '    \\label{tab:tfest_validation}\n');
fprintf(fid, '    \\setlength{\\tabcolsep}{3.5pt}\n');
fprintf(fid, '    \\begin{tabular}{c c ccc ccc}\n        \\toprule\n');
fprintf(fid, '        & & \\multicolumn{3}{c}{$\\hat K$} & & & \\\\\n');
fprintf(fid, '        \\cmidrule(lr){3-5}\n');
fprintf(fid, '        \\textbf{Trial} & $\\omega_n$ (rad/s) & $X$ / $R_x$ & $Y$ / $R_y$ & $Z$ / $R_z$ & $\\hat\\omega_n$ (rad/s) & $\\hat\\xi$ & Fit (\\%%) \\\\\n');
fprintf(fid, '        \\midrule\n');
for k = unique(Resultados.Ensaio)'
    for grupo = 1:2
        if grupo == 1, ax = ["X","Y","Z"]; else, ax = ["Rx","Ry","Rz"]; end
        cel = strings(1,3);
        for j = 1:3
            r = Resultados(Resultados.Ensaio == k & Resultados.Eixo == ax(j), :);
            if grupo == 1
                cel(j) = sprintf('%.0f (%+.0f\\%%)', r.K_est, r.Erro_K_pct);
            else
                cel(j) = sprintf('%.2f (%+.0f\\%%)', r.K_est, r.Erro_K_pct);
            end
        end
        idx = Resultados.Ensaio == k & ismember(Resultados.Eixo, ax);
        wn_r  = [min(Resultados.Wn_est(idx)),  max(Resultados.Wn_est(idx))];
        xi_r  = [min(Resultados.Xi_est(idx)),  max(Resultados.Xi_est(idx))];
        fit_r = [min(Resultados.Fit_pct(idx)), max(Resultados.Fit_pct(idx))];
        if grupo == 1
            fprintf(fid, '        \\multirow{2}{*}{%d} & \\multirow{2}{*}{%g} & %s & %s & %s & %.1f--%.1f & %.2f--%.2f & %.0f--%.0f \\\\\n', ...
                k, Param(k,7), cel(1), cel(2), cel(3), wn_r, xi_r, fit_r);
        else
            fprintf(fid, '         & & %s & %s & %s & %.1f--%.1f & %.2f--%.2f & %.0f--%.0f \\\\\n', ...
                cel(1), cel(2), cel(3), wn_r, xi_r, fit_r);
            if k < max(Resultados.Ensaio), fprintf(fid, '        \\addlinespace\n'); end
        end
    end
end
fprintf(fid, '        \\bottomrule\n    \\end{tabular}\n\\end{table}\n');
fclose(fid);

fprintf('\n======================================================\n');
fprintf('Excel table : %s\n', fullfile(pasta_fig, 'Validacao_Parametros_tfest.xlsx'));
fprintf('LaTeX table : %s\n', fullfile(pasta_fig, 'Tabela_Validacao_Parametros.tex'));
fprintf('======================================================\n');
