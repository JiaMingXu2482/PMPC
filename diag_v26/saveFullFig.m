function saveFullFig(h, name, out)
%SAVEFULLFIG  Export a full-width panel with the audits required by
%   FIGURE_STYLE.md: label extents, legend overlap (printed by fullLegend),
%   PDF page size and PNG pixel size.
%
%   saveFullFig(h, 'fig_name')            -> TEX/newfigures_tti
%   saveFullFig(h, 'fig_name', outDir)
root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code';
if nargin < 3 || isempty(out), out = [root '/TEX/newfigures_tti']; end
if isfield(h,'sz'), name = [name '_' h.sz]; end

% ---- label extents (rotated y label is the one that gets clipped)
drawnow;
yl = h.ax.YLabel; yl.Units = 'centimeters'; ey = yl.Extent;
bot = ey(2) + h.ap(2); top = bot + ey(4);
xl = h.ax.XLabel; xl.Units = 'centimeters'; ex = xl.Extent;
lx = ex(1) + h.ap(1); rx = lx + ex(3);
if bot >= 0 && top <= h.H
    fprintf('YLABEL_OK   %-26s span=[%.2f %.2f] canvas=%.2f\n',name,bot,top,h.H);
else
    fprintf('WARNING_LABEL_CLIP %-20s y span=[%.2f %.2f] canvas=%.2f\n', ...
        name,bot,top,h.H);
end
if lx >= 0 && rx <= h.W
    fprintf('XLABEL_OK   %-26s span=[%.2f %.2f] canvas=%.2f\n',name,lx,rx,h.W);
else
    fprintf('WARNING_LABEL_CLIP %-20s x span=[%.2f %.2f] canvas=%.2f\n', ...
        name,lx,rx,h.W);
end

% ---- export
densifyDots(h.f);
set(findall(h.f,'-property','FontName'),'FontName','Times New Roman');
set(h.f,'PaperUnits','centimeters','PaperSize',[h.W h.H], ...
    'PaperPosition',[0 0 h.W h.H],'PaperPositionMode','manual');
savefig(h.f,fullfile(out,[name '.fig']));
print(h.f,fullfile(out,[name '.pdf']),'-dpdf','-vector');
print(h.f,fullfile(out,[name '.png']),'-dpng','-r450');

% ---- page / pixel audit
txt = fileread(fullfile(out,[name '.pdf']));
tok = regexp(txt,'MediaBox\s*\[([^\]]*)\]','tokens','once');
if isempty(tok)
    bb = [0 0 NaN NaN];
else
    bb = sscanf(tok{1},'%f');
end
ii  = imfinfo(fullfile(out,[name '.png']));
fprintf('AUDIT %-28s pdf=%.0fx%.0f pt  png=%dx%d px  axes=%.2fx%.2f\n', ...
    name,bb(3)-bb(1),bb(4)-bb(2),ii.Width,ii.Height,h.ap(3),h.ap(4));
if abs((bb(3)-bb(1)) - h.W/2.54*72) > 1 || abs((bb(4)-bb(2)) - h.H/2.54*72) > 1
    fprintf('WARNING_PAGE_SIZE %s expected %.0fx%.0f pt\n', ...
        name,h.W/2.54*72,h.H/2.54*72);
end
close(h.f);
end
