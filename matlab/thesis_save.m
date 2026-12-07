function thesis_save(fig, fname, width_cm, varargin)
%THESIS_SAVE  Clean up a figure in the thesis style and export it at 300 dpi.
%   thesis_save(fig, fname)                       width from the figure size
%   thesis_save(fig, fname, width_cm)             explicit width [cm]
%   thesis_save(fig, fname, width_cm, 'legend', mode, 'ncol', n, 'notitle', true)
%
%   legend modes:
%     'keep'   - legends stay where the script put them (default)
%     'below'  - each legend goes below its own axes, in one horizontal row
%     'shared' - one legend for the whole figure, centred below all panels
%                (the legend with most entries is kept, the others removed)
%     'right'  - legends outside on the right; panels in the same column
%                are given the same width so that they stay aligned
%   'ncol'    - number of legend columns ('below' / 'shared'), default = all
%   'notitle' - remove panel titles (when the LaTeX subcaption already names the panel)

    p = inputParser;
    addParameter(p, 'legend', 'keep');
    addParameter(p, 'ncol', []);
    addParameter(p, 'notitle', false);
    parse(p, varargin{:});
    opt = p.Results;

    S = thesis_style();

    % ---- size ----
    fig.WindowStyle = 'normal';
    old_units = fig.Units; fig.Units = 'pixels'; pp = fig.Position; fig.Units = old_units;
    ar = pp(4) / max(pp(3), 1);
    if nargin < 3 || isempty(width_cm)
        if pp(3) >= 800, width_cm = S.width_full; else, width_cm = S.width_half; end
    end
    h_cm = min(width_cm * ar, 22);
    fig.Units = 'centimeters';
    fig.Position = [2 2 width_cm h_cm];
    drawnow;

    % ---- super-titles ----
    delete(findall(fig, 'Type', 'subplottext'));

    % ---- colour remap ----
    remap = {[1 0 0], S.orange; [0 1 0], S.green; [0 0 1], S.blue; [0 0.5 0], S.green};
    objs = [findall(fig, 'Type', 'line'); findall(fig, 'Type', 'stem'); ...
            findall(fig, 'Type', 'errorbar'); findall(fig, 'Type', 'scatter')];
    for o = objs.'
        props = {'Color', 'MarkerFaceColor', 'MarkerEdgeColor', 'CData'};
        for k = 1:numel(props)
            if isprop(o, props{k})
                v = o.(props{k});
                if isnumeric(v) && numel(v) == 3
                    for r = 1:size(remap, 1)
                        if max(abs(v(:).' - remap{r,1})) < 1e-6, o.(props{k}) = remap{r,2}; end
                    end
                end
            end
        end
        if isprop(o, 'LineWidth') && o.LineWidth > 1.6, o.LineWidth = 1.4; end
    end
    for o = findall(fig, 'Type', 'text').'
        if isnumeric(o.Color) && max(abs(o.Color - [1 0 0])) < 1e-6, o.Color = S.limit; end
    end

    % ---- axes ----
    axs = findall(fig, 'Type', 'axes');
    for ax = axs.'
        ax.FontUnits = 'points';
        ax.FontSize = S.font;
        ax.LineWidth = 0.6;
        ax.TickDir = 'out';
        ax.GridAlpha = 0.15;
        ax.MinorGridAlpha = 0.05;
        ax.Box = 'off';
        ax.TitleFontSizeMultiplier = 1.05;
        ax.LabelFontSizeMultiplier = 1.0;
        ax.Title.FontWeight = 'normal';
        try, ax.TitleHorizontalAlignment = 'left'; catch, end  % R2020b+
        ax.XLabel.FontWeight = 'normal';
        ax.YLabel.FontWeight = 'normal';
        if opt.notitle, title(ax, ''); end
        if ~isempty(findall(ax, 'Type', 'image')), grid(ax, 'off'); end   % heat maps
    end
    for cb = findall(fig, 'Type', 'colorbar').'
        cb.FontSize = S.font; cb.Box = 'off'; cb.TickDirection = 'out';
    end

    % ---- constant lines: colour and label placement inside the axes ----
    for o = findall(fig, 'Type', 'constantline').'
        if max(abs(o.Color - [1 0 0])) < 1e-6, o.Color = S.limit; end
        o.FontSize = S.font - 1;
        if o.LineWidth > 1.2, o.LineWidth = 1.0; end
        try
            ax = ancestor(o, 'axes');
            if strcmp(o.InterceptAxis, 'y')          % yline: label below if in the upper half
                yl = ylim(ax);
                if o.Value > mean(yl), o.LabelVerticalAlignment = 'bottom'; else, o.LabelVerticalAlignment = 'top'; end
            else                                     % xline: label to the left if in the right half
                xl = xlim(ax);
                if o.Value > mean(xl), o.LabelHorizontalAlignment = 'left'; else, o.LabelHorizontalAlignment = 'right'; end
            end
        catch
        end
    end

    % ---- legends ----
    lgs = findall(fig, 'Type', 'legend');
    for lg = lgs.'                                  % remove 'data1', 'data2', ...
        lg.Box = 'off'; lg.FontSize = S.font - 1; lg.AutoUpdate = 'off';
        try
            keep = ~startsWith(string(lg.String), "data");
            if any(~keep)
                ch = lg.PlotChildren; str = lg.String; ax = lg.Axes; loc = lg.Location;
                delete(lg);
                legend(ax, ch(keep), str(keep), 'Location', loc, 'Box', 'off', ...
                       'FontSize', S.font - 1, 'AutoUpdate', 'off');
            end
        catch
        end
    end
    lgs = findall(fig, 'Type', 'legend');

    switch lower(opt.legend)
        case 'below'
            for lg = lgs.'
                n = numel(lg.String);
                lg.Orientation = 'horizontal';
                if isempty(opt.ncol), lg.NumColumns = n; else, lg.NumColumns = min(n, opt.ncol); end
                lg.Location = 'southoutside';
                fit_columns(lg, 0.97);       % drop columns until the legend fits in the figure width
            end

        case 'shared'
            if ~isempty(lgs)
                nstr = arrayfun(@(l) numel(l.String), lgs);
                [~, imax] = max(nstr);
                lg = lgs(imax);
                delete(lgs(setdiff(1:numel(lgs), imax)));
                n = numel(lg.String);
                if isempty(opt.ncol), lg.NumColumns = n; else, lg.NumColumns = min(n, opt.ncol); end
                lg.Orientation = 'horizontal';
                lg.Location = 'none';
                lg.Units = 'normalized';
                fit_columns(lg, 0.97);       % drop columns until the legend fits in the figure width
                h = lg.Position(4) + 0.03;
                for ax = axs.'
                    ax.Units = 'normalized';
                    q = ax.Position;
                    ax.Position = [q(1), h + q(2) * (1 - h), q(3), q(4) * (1 - h)];
                end
                lg.Position = [0.5 - lg.Position(3) / 2, 0.005, lg.Position(3), lg.Position(4)];
            end

        case 'right'
            for lg = lgs.'
                lg.NumColumns = 1;            % a narrow column, otherwise the axes shrink too much
                lg.Location = 'eastoutside';
            end
            drawnow;
            if numel(axs) > 1
                pos = cell2mat(arrayfun(@(a) a.Position, axs, 'UniformOutput', false));
                cols = round(pos(:, 1) * 20);            % axes starting at the same x form a column
                for c = unique(cols).'
                    idx = find(cols == c);
                    wmin = min(pos(idx, 3));
                    for i = idx.'
                        axs(i).Position(3) = wmin;
                    end
                end
            end
    end

    % ---- export (print uses the paper size, so the font sizes are exact) ----
    drawnow;
    fig.PaperUnits = 'centimeters';
    fig.PaperPositionMode = 'manual';
    fig.PaperPosition = [0 0 width_cm h_cm];
    fig.PaperSize = [width_cm h_cm];
    fig.InvertHardcopy = 'off';
    [d, ~, ~] = fileparts(fname);
    if ~isempty(d) && ~exist(d, 'dir'), mkdir(d); end
    print(fig, fname, '-dpng', '-r300');
    fprintf('saved %s\n', fname);
end

function fit_columns(lg, wmax)
% Reduce NumColumns until the legend is not wider than wmax (normalized figure units).
    u = lg.Units; lg.Units = 'normalized';
    drawnow;
    while lg.Position(3) > wmax && lg.NumColumns > 1
        lg.NumColumns = lg.NumColumns - 1;
        drawnow;
    end
    lg.Units = u;
end
