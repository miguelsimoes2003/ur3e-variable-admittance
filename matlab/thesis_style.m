function S = thesis_style()
%THESIS_STYLE  Common figure style for Chapter 5 (same look as Sections 5.4 and 5.5).
%   S = thesis_style() sets the graphics defaults for the session and
%   returns a struct with the colour palette and figure sizes.
%   Use together with thesis_save(fig, filename), which applies the final
%   clean-up (no super-titles, light grid, no box, palette) and exports.

    % ---- palette (colour-blind safe, same as 5.4 / 5.5) ----
    S.blue   = [0.000 0.447 0.741];   % main signal / x / series 1
    S.orange = [0.851 0.325 0.098];   % second signal / y / series 2
    S.green  = [0.300 0.600 0.300];   % z / series 3
    S.purple = [0.494 0.184 0.556];
    S.dark   = [0.122 0.306 0.475];
    S.grey   = [0.55 0.55 0.55];
    S.raw    = [0.75 0.75 0.75];      % raw (unfiltered) signals
    S.shade  = [1.00 0.90 0.90];      % "unstable / risk" zones
    S.limit  = [0.75 0.15 0.15];      % limit lines and their labels
    S.xyz    = [S.blue; S.orange; S.green];

    % sequential map for heat maps: white -> dark blue
    n = 256; c1 = [1 1 1]; c2 = [0.03 0.19 0.42];
    S.seq = [linspace(c1(1),c2(1),n)', linspace(c1(2),c2(2),n)', linspace(c1(3),c2(3),n)'];

    % ---- sizes ----
    S.width_full = 17;     % cm, full text width
    S.width_half = 8.5;    % cm, for subfigures placed side by side
    S.font       = 8;      % pt

    % ---- graphics defaults ----
    set(groot, 'defaultFigureColor', 'w', ...
               'defaultAxesFontSize', S.font, ...
               'defaultAxesFontName', 'Helvetica', ...
               'defaultTextFontName', 'Helvetica', ...
               'defaultAxesLineWidth', 0.6, ...
               'defaultAxesBox', 'off', ...
               'defaultAxesTickDir', 'out', ...
               'defaultAxesXGrid', 'on', 'defaultAxesYGrid', 'on', ...
               'defaultAxesGridAlpha', 0.15, ...
               'defaultAxesGridLineStyle', '-', ...
               'defaultLineLineWidth', 1.0, ...
               'defaultLegendBox', 'off', ...
               'defaultLegendFontSize', S.font - 1, ...
               'defaultAxesColorOrder', [S.blue; S.orange; S.green; S.purple; S.grey; S.dark]);
end
