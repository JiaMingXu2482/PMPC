function h = newFullFig()
%NEWFULLFIG  Locked full-width panel spec (approved 2026-12-06).
%
%   Canvas   8.89 x 3.60 cm  -> PDF page 252 x 102 pt
%   Margins  L 1.05 / R 0.42 / B 0.86 / T 0.20 cm
%   Axes     7.42 x 2.54 cm  (aspect 2.92)
%   Type     ticks 8.0 pt, axis labels 8.0 pt, legend 6.2 pt (7.74 pt swatch)
%   Strokes  axes frame 0.55 pt, grid ':' 0.45 pt alpha 0.18, data 1.00 pt
%
%   L = 1.05 cm is sized for FOUR-character y ticks ("-800"), the widest case
%   used in the paper (two-digit "80" simply gets extra air).  Do not shrink it
%   per figure: every full panel shares this exact geometry.
%
%   h = newFullFig();  h.ax / h.f / h.W / h.H / h.ap
%
%   Companion: fullLegend(h,...) for the matched legend, saveFullFig(h,name)
%   for export + audits.
h.W = 8.89; h.H = 3.60;
L = 1.05; R = 0.42; B = 0.86; T = 0.20;
h.fw = h.W - L - R;  h.fh = h.H - T - B;      % 7.42 x 2.54
h.ap = [L B h.fw h.fh];

h.f = figure('Units','centimeters','Position',[2 2 h.W h.H],'Color','w', ...
             'Visible','off','InvertHardcopy','off');
h.ax = axes('Parent',h.f,'Units','centimeters','Position',h.ap);
hold(h.ax,'on'); grid(h.ax,'on'); box(h.ax,'on');
set(h.ax,'FontName','Times New Roman','FontSize',8.0,'FontWeight','normal', ...
    'LineWidth',0.55,'TickDir','in','GridAlpha',0.18,'GridLineStyle',':', ...
    'XColor',[0.15 0.15 0.15],'YColor',[0.15 0.15 0.15]);
h.fsAx = 8.0; h.fsLab = 8.0; h.lw = 1.00; h.lwZero = 0.45;
h.half = false; h.sz = 'full';
end
