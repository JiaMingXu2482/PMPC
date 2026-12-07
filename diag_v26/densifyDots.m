function densifyDots(f, spacingPt, ms)
%DENSIFYDOTS  Replace ':' lines by dots spaced along arc length.
%   MATLAB's painters renderer (used by print -dpdf -vector) draws dotted
%   lines with a fixed ~3 pt period that does not depend on line width, while
%   the OpenGL rasteriser used for -dpng scales the period with line width.
%   The same figure therefore shows dense dots in PNG and sparse dots in PDF.
%   Re-drawing every ':' line as markers spaced uniformly along the projected
%   arc length makes both renderers agree.
%
%   densifyDots(f)            % 2.2 pt spacing, 1.6 pt markers
%   densifyDots(f,sp,ms)
if nargin < 2 || isempty(spacingPt), spacingPt = 2.2; end
if nargin < 3 || isempty(ms), ms = 1.6; end
pt2mm = 25.4/72;

% threshold lines drawn with yline/xline are ConstantLine objects, not lines:
% convert them first so they go through the same pattern rewrite
cls = findobj(f, 'Type', 'constantline');
for k = 1:numel(cls)
    c = cls(k);
    if ~any(strcmp(c.LineStyle, {':','--','-.'})), continue; end
    ax = c.Parent; v = c.Value;
    if strcmp(c.InterceptAxis, 'y')
        xs = xlim(ax); ys = [v v];
    else
        ys = ylim(ax); xs = [v v];
    end
    plot(ax, xs, ys, 'LineStyle', c.LineStyle, 'Color', c.Color, ...
         'LineWidth', c.LineWidth, 'HandleVisibility', 'off');
    delete(c);
end

lns = findobj(f, 'Type', 'line');
for k = 1:numel(lns)
    h = lns(k);
    if isequal(h.UserData,'legend_swatch'), continue; end
    if ~any(strcmp(h.LineStyle, {':','--','-.'})), continue; end
    if ~strcmp(h.Visible, 'on'), continue; end
    if isa(h.Parent, 'matlab.graphics.illustration.Legend'), continue; end
    x = h.XData; y = h.YData;
    if ~isnumeric(x) || ~isnumeric(y) || numel(x) < 2, continue; end
    % 3-D lines carry ZData; the arc-length rewrite below is 2-D only
    if ~isempty(h.ZData) && any(isfinite(h.ZData)), continue; end
    ax = h.Parent;
    old = ax.Units; ax.Units = 'centimeters'; ap = ax.Position; ax.Units = old;
    xl = xlim(ax); yl = ylim(ax);
    if diff(xl) == 0 || diff(yl) == 0, continue; end
    X = (x - xl(1)) / diff(xl) * ap(3) * 10;
    Y = (y - yl(1)) / diff(yl) * ap(4) * 10;
    s = [0 cumsum(hypot(diff(X), diff(Y)))];
    if s(end) <= 0, continue; end
    lw = h.LineWidth;
    % OpenGL (PNG) renders ':' as short square dashes about one line width
    % long, so reproduce them as segments rather than round markers
    if strcmp(h.LineStyle, ':')
        pat = lw * [0.90 1.05];
    elseif strcmp(h.LineStyle, '--')
        if isequal(h.UserData, 'ref')
            pat = lw * [4.20 1.10];      % reference path: longest dashes
        elseif isequal(h.UserData, 'ideal')
            pat = lw * [1.50 1.00];      % ideal TTI: thin short dashes
        else
            pat = lw * [2.60 1.00];      % Static-MPC: long dashes
        end
    else
        % dash-dot: long dash, short gap, short dash, short gap (matches the
        % reference style, dash:dot about 2.2:1)
        pat = lw * [3.00 0.80 1.25 0.80];
    end
    patmm = pat * pt2mm;
    [xs, ys] = dashAlong(s, x, y, patmm);
    set(h, 'XData', xs, 'YData', ys, 'LineStyle', '-');
end

function [xs, ys] = dashAlong(s, x, y, patmm)
% Walk the arc length emitting NaN-separated "on" segments.
xs = []; ys = [];
pos = 0; ip = 1; sEnd = s(end);
on = true;
while pos < sEnd
    L = patmm(ip);
    q = min(pos + L, sEnd);
    if on
        xs = [xs, interp1(s,x,pos,'linear'), interp1(s,x,q,'linear'), NaN];
        ys = [ys, interp1(s,y,pos,'linear'), interp1(s,y,q,'linear'), NaN];
    end
    pos = q; ip = ip + 1;
    if ip > numel(patmm), ip = 1; end
    on = ~on;
end
end
end
