function h = newPanelFig(sz)
%NEWPANELFIG  Two-size panel factory for scripts that are not part of the
%   MIL/HIL masters (e.g. the CDC figures).
%
%   h = newPanelFig('full')  -> 8.89 x 3.60 cm, axes 7.42 x 2.54, 8/8 pt, 1.0 pt
%   h = newPanelFig('half')  -> 4.34 x 3.14 cm, axes 3.46 x 2.411, 6.0/6.5 pt, 0.78 pt
%
%   Pair with fullLegend(h,...) and savePanelFig(h,'name').
if nargin < 1, sz = 'full'; end
if strcmpi(sz,'full')
    h = newFullFig();
    h.sz = 'full';
    return
end
h.W = 4.34; L = 0.72; R = 0.16; T = 0.15; B = 0.58;
h.fw = h.W - L - R; h.fh = h.fw / 1.435; h.H = T + h.fh + B;
h.ap = [L B h.fw h.fh];
h.f = figure('Units','centimeters','Position',[2 2 h.W h.H],'Color','w', ...
             'Visible','off','InvertHardcopy','off');
h.ax = axes('Parent',h.f,'Units','centimeters','Position',h.ap);
hold(h.ax,'on'); grid(h.ax,'on'); box(h.ax,'on');
set(h.ax,'FontName','Times New Roman','FontSize',6.0,'FontWeight','normal', ...
    'LineWidth',0.50,'TickDir','in','GridAlpha',0.18,'GridLineStyle',':', ...
    'XColor',[0.15 0.15 0.15],'YColor',[0.15 0.15 0.15]);
h.fsAx = 6.0; h.fsLab = 6.5; h.lw = 0.78; h.lwZero = 0.40;
h.half = true; h.sz = 'half';
end
