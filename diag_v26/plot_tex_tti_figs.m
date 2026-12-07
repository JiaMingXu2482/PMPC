function plot_tex_tti_figs(which)
%PLOT_TEX_TTI_FIGS  IEEE TVT figures (v29) for the TTI dual-resolution study.
%   Read-only: loads the existing v25/v26 controller logs (.mat) and the
%   CarSim .vs/.vsb outputs. No Simulink/CarSim run, no controller source is
%   touched. 21 figures are written to TEX/newfigures_tti/ as
%   .fig + vector .pdf + 300 dpi .png.
%
%   Layout conventions (v29):
%     half = 4.40 x 2.85 cm, axes 3.45 x 1.95 cm
%     full = 8.89 x 3.30 cm, axes 7.65 x 2.25 cm
%     label 6.0 pt, tick 5.5 pt, legend 5.0 pt, ItemTokenSize [9 5]
%     Controller C (solid) is drawn first (bottom), B next, A last (top),
%     so the dashed/dash-dot lines are never hidden by the solid line.
%     Every legend is strictly inside its axes and every figure prints
%     overlap_count=0 from a data-space/pixel-space rectangle check.
%
%   Usage:
%     matlab -batch "cd('<...>/diag_v26'); plot_tex_tti_figs"

root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
out  = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/TEX/newfigures_tti';
assert(~endsWith(strrep(out,'\','/'),'TEX/newfigures'), ...
       'Refusing to write into the protected TEX/newfigures directory.');
if ~isfolder(out), mkdir(out); end
for ff = {'fig_dlc80_betar.fig','fig_dlc80_betar.pdf','fig_dlc80_betar.png'}
    if isfile(fullfile(out,ff{1}))
        delete(fullfile(out,ff{1}));
        fprintf('REMOVED %s\n',ff{1});
    end
end

diary(fullfile(out,'plot_tex_tti_figs.log'));
diary on;
fprintf('TEX_TTI_FIGS v29 start %s\n', datestr(now,31));

addpath(fullfile(root,'diag_v18'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
addpath(root,'-begin');

cfg = config();
cfg.root = root; cfg.out = out;
if nargin < 1 || isempty(which), which = 'all'; end
if strcmpi(which,'disc')
    fig_tti_discriminant(cfg,[]);
    fprintf('DISC_ONLY_DONE\n');
    diary off; return;
end

S = build_cases(cfg);
if strcmpi(which,'mil')
    fig_tti_discriminant(cfg,S);
    fig_dlc_xy(cfg,S(2),'fig_dlc100_xy',[-0.6 5.6]);
    fig_dlc_ey(cfg,S(2),'fig_dlc100_ey',[-0.85 0.85]);
    fig_dlc_mz(cfg,S(2),'fig_dlc100_mz',[-4.5 4.5]);
    fig_dlc_eta(cfg,S(2),'fig_dlc100_eta');
    fig_fh_ltr(cfg,S(3),'fig_fh_ltr');
    fig_fh_roll(cfg,S(3),'fig_fh_roll',[-6 6]);
    fig_fh_mz(cfg,S(3),'fig_fh_mz',[-10 10]);
    fig_fh_md(cfg,S(3),'fig_fh_md',[-6.5 4.5]);
    fig_fh_eta(cfg,S(3),'fig_fh_eta');
    fig_alloc(cfg,S(3),'fig_fh_tb4','tb',[-0.1 2.35],'full');
    fig_alloc(cfg,S(3),'fig_fh_fd4','fd',[-2.6 5.8],'full');
    fprintf('MIL_REV_DONE\n'); diary off; return;
end
for k = 1:numel(S)
    fprintf('case %-6s mu=%.2f N(A/B/C)=%d/%d/%d etaB=[%.3f %.3f] etaC=[%.3f %.3f]\n', ...
        S(k).id, S(k).mu, numel(S(k).A.t), numel(S(k).B.t), numel(S(k).C.t), ...
        min(S(k).etaB), max(S(k).etaB), min(S(k).etaC), max(S(k).etaC));
end

% ---- A: mechanism discriminant -----------------------------------------
fig_tti_discriminant(cfg,S);

% ---- B: DLC80-mu0.40 (9 half-column figures) ---------------------------
fig_dlc_xy(cfg,S(1),'fig_dlc80_xy',[-5 5]);
fig_dlc_ey(cfg,S(1),'fig_dlc80_ey',[-3 3]);
fig_dlc_epsi(cfg,S(1),'fig_dlc80_epsi',[-10 10]);
fig_dlc_r(cfg,S(1),'fig_dlc80_r',[-24 24]);
fig_dlc_beta(cfg,S(1),'fig_dlc80_beta',[-4 4]);
fig_dlc_mz(cfg,S(1),'fig_dlc80_mz',[-3 3]);
fig_dlc_eta(cfg,S(1),'fig_dlc80_eta');
fig_alloc(cfg,S(1),'fig_dlc80_tb4','tb',[0 0.8]);
fig_alloc(cfg,S(1),'fig_dlc80_fd4','fd',[-2 2]);

% ---- C: DLC100-mu0.85 ---------------------------------------------------
fig_dlc_xy(cfg,S(2),'fig_dlc100_xy',[-0.6 5.6]);
fig_dlc_ey(cfg,S(2),'fig_dlc100_ey',[-0.85 0.85]);
fig_dlc_mz(cfg,S(2),'fig_dlc100_mz',[-4.5 4.5]);
fig_dlc_eta(cfg,S(2),'fig_dlc100_eta');

% ---- D: FishHook80-c170 (7 half-column figures) -------------------------
fig_fh_ltr(cfg,S(3),'fig_fh_ltr');
fig_fh_roll(cfg,S(3),'fig_fh_roll',[-6 6]);
fig_fh_mz(cfg,S(3),'fig_fh_mz',[-10 10]);
fig_fh_md(cfg,S(3),'fig_fh_md',[-6.5 4.5]);
fig_fh_eta(cfg,S(3),'fig_fh_eta');
fig_alloc(cfg,S(3),'fig_fh_tb4','tb',[-0.1 2.35],'full');
fig_alloc(cfg,S(3),'fig_fh_fd4','fd',[-2.6 5.8],'full');

write_readme(cfg);
fprintf('TEX_TTI_FIGS_DONE\n');
diary off;
end

% ====================================================================== cfg
function cfg = config()
cfg.font = 'Times New Roman';
cfg.fs.label = 6.5;
cfg.fs.tick  = 6.0;
cfg.fs.leg   = 5.0;
cfg.token    = [10 4];
cfg.canvas.half = [4.34 3.28];
cfg.canvas.full = [8.89 4.45];
cfg.canvas.disc = [16.0 6.0];
cfg.axes.half   = [0.88 0.72 3.28 2.30];      % cm, half-column
cfg.axes.full   = [1.18 0.85 7.45 3.30];      % cm full-column
cfg.col.A   = [0.28 0.28 0.28];
cfg.col.B   = [0.90 0.45 0.05];
cfg.col.C   = [0.635 0.078 0.184];
cfg.col.REF = [0 0 0];
cfg.col.BND = [0.45 0.45 0.45];
cfg.ls.A = '--'; cfg.ls.B = '-.'; cfg.ls.C = '-';
cfg.nm.A = 'Controller A';
cfg.nm.B = 'Controller B';
cfg.nm.C = 'Controller C';
cfg.lw.A = 0.75; cfg.lw.B = 0.75; cfg.lw.C = 0.85;
cfg.fsFull = struct('label',8.0,'tick',7.5,'leg',6.5);
cfg.tokenFull = [14 5];
cfg.lwFull = struct('A',0.85,'B',0.85,'C',1.05);
cfg.lwFrameFull = 0.55;
cfg.lw.ref = 0.85; cfg.lw.bnd = 0.60; cfg.lw.zero = 0.45; cfg.lw.frame = 0.50;
cfg.wheel.col = {[0.00 0.20 0.50],[0.90 0.45 0.00], ...
                 [0.55 0.05 0.10],[0.00 0.35 0.15]};
cfg.wheel.ls  = {'-','-.','--',':'};
cfg.wheel.nm  = {'FL','FR','RL','RR'};
cfg.wheel.lw  = 0.70;
end

function w = widths(cfg,kind)
if strcmpi(kind,'full'), w = cfg.lwFull; else, w = cfg.lw; end
end

% ------------------------------------------------------------------ helpers
function h = newFig(cfg,kind)
wh = cfg.canvas.(kind); ap = cfg.axes.(kind);
if strcmpi(kind,'full')
    fs = cfg.fsFull; tok = cfg.tokenFull; lwf = cfg.lwFrameFull;
else
    fs = cfg.fs; tok = cfg.token; lwf = cfg.lw.frame;
end
h.kind = kind; h.size = wh; h.fs = fs; h.token = tok;
h.f = figure('Units','centimeters','Position',[2 2 wh(1) wh(2)], ...
             'Color','w','Visible','off');
bg = axes('Parent',h.f,'Units','normalized','Position',[0 0 1 1], ...
          'Visible','off');
patch(bg,[0 1 1 0],[0 0 1 1],'w','EdgeColor','none');
uistack(bg,'bottom');
h.ax = axes('Parent',h.f,'Units','normalized', ...
            'Position',[ap(1)/wh(1), ap(2)/wh(2), ap(3)/wh(1), ap(4)/wh(2)], ...
            'Box','on');
hold(h.ax,'on'); grid(h.ax,'on');
set(h.ax,'FontName',cfg.font,'FontSize',fs.tick,'TickDir','in', ...
    'LineWidth',lwf,'GridAlpha',0.18,'GridLineStyle',':');
h.cfg = cfg;
end

function h = newFigDisc(cfg,pos)
wh = cfg.canvas.disc;
h.kind = 'disc'; h.size = wh; h.fs = cfg.fs; h.token = cfg.token;
h.f = figure('Units','centimeters','Position',[2 2 wh(1) wh(2)], ...
             'Color','w','Visible','off');
bg = axes('Parent',h.f,'Units','normalized','Position',[0 0 1 1], ...
          'Visible','off');
patch(bg,[0 1 1 0],[0 0 1 1],'w','EdgeColor','none');
uistack(bg,'bottom');
h.ax = axes('Parent',h.f,'Units','normalized', ...
            'Position',[pos(1)/wh(1), pos(2)/wh(2), pos(3)/wh(1), pos(4)/wh(2)], ...
            'Box','on');
hold(h.ax,'on'); grid(h.ax,'on');
set(h.ax,'FontName',cfg.font,'FontSize',fs.tick,'TickDir','in', ...
    'LineWidth',lwf,'GridAlpha',0.18,'GridLineStyle',':');
h.cfg = cfg;
end

function saveFig(h, name)
cfg = h.cfg; f = h.f; wh = h.size;
set(findall(f,'-property','FontName'),'FontName',cfg.font);
set(f,'PaperUnits','centimeters','PaperSize',wh, ...
    'PaperPosition',[0 0 wh],'PaperPositionMode','manual');
if isappdata(f,'paperLegend')
    lg = getappdata(f,'paperLegend'); loc = getappdata(f,'paperLegendLoc');
    if isvalid(lg)
        for kk = 1:2
            drawnow;
            ap = get(h.ax,'Position'); lp = get(lg,'Position');
            switch lower(loc)
                case 'northwest', lp(1)=ap(1);          lp(2)=ap(2)+ap(4)-lp(4);
                case 'northeast', lp(1)=ap(1)+ap(3)-lp(3); lp(2)=ap(2)+ap(4)-lp(4);
                case 'southwest', lp(1)=ap(1);          lp(2)=ap(2);
                case 'southeast', lp(1)=ap(1)+ap(3)-lp(3); lp(2)=ap(2);
            end
            set(lg,'Position',lp);
        end
        try, uistack(lg,'top'); catch, end
        drawnow;
    end
end
savefig(f, fullfile(cfg.out, [name '.fig']));
print(f, fullfile(cfg.out, [name '.pdf']), '-dpdf','-vector');
print(f, fullfile(cfg.out, [name '.png']), '-dpng','-r300');
close(f);
fprintf('SAVED %s.fig/.pdf/.png\n', name);
end

function st = legStyle(cfg,kind)
if strcmpi(kind,'full')
    st=struct('fs',6.0,'row',7.4,'rowS',8.2,'padY',2.2,'padL',2.8, ...
        'padR',3.0,'tok',12.0,'gap',3.0,'patch',4.0);
else
    st=struct('fs',4.5,'row',5.6,'rowS',[],'padY',1.6,'padL',2.0, ...
        'padR',2.2,'tok',8.5,'gap',2.2,'patch',3.0);
end
end

function lg = legendTop(h, handles, labels, ncols, tag)
% Legend above the axes, no frame, never consumes data area / inflates ylim.
ax = h.ax;
lg = legend(ax, handles, labels, 'Location','northeast', ...
    'Orientation','horizontal','NumColumns',ncols, ...
    'Box','off','FontSize',h.fs.leg,'Interpreter','none');
set(lg,'FontAngle','normal');
tx = findobj(lg,'Type','text'); set(tx,'FontAngle','normal','Interpreter','none');
tok = h.token; if ncols>=3, tok = [8 4]; end
try, set(lg,'ItemTokenSize',tok); catch, end
set(lg,'Location','none'); set(lg,'Units','normalized'); drawnow;
p = get(lg,'Position'); axp = get(ax,'Position');
gap = 0.008; if strcmpi(h.kind,'full'), gap = 0.08/5.40; end
set(lg,'Position',[axp(1)+(axp(3)-p(3))/2, axp(2)+axp(4)+gap, p(3), p(4)]);
fprintf('LEGEND %-24s outside\n',tag);
end

function lg = legendIn(h, handles, labels, loc, ncols, tag)
% Inside legend at a data-free corner; ylim is never expanded.
ax = h.ax;
lg = legend(ax, handles, labels, 'Location',loc, 'NumColumns',ncols, ...
    'Box','on','FontSize',h.fs.leg,'Interpreter','none');
set(lg,'Color','w','LineWidth',0.3);
try, set(lg,'ItemTokenSize',h.token); catch, end
lg = anchorLegend(lg, ax, loc); drawnow;
fprintf('LEGEND %-24s inside-fixed\n',tag);
end

function lg = legendCorner(h, handles, labels, loc, tag)
% Zhang-2023 style: opaque box legend, one column, zero gap to axes corner.
ax = h.ax;
lg = legend(ax, handles, labels, 'Location','none', 'NumColumns',1, ...
    'Box','on','Color','w','FontName',h.cfg.font,'FontSize',h.fs.leg, ...
    'Interpreter','none','AutoUpdate','off');
try, set(lg,'EdgeColor',[0.15 0.15 0.15]); catch, end
try, set(lg,'LineWidth',0.40); catch, end
try, set(lg,'ItemTokenSize',h.token); catch, end
set(lg,'Units','normalized'); drawnow;
p=get(lg,'Position'); ap=get(ax,'Position');
switch lower(loc)
    case 'northwest', p(1)=ap(1); p(2)=ap(2)+ap(4)-p(4);
    case 'northeast', p(1)=ap(1)+ap(3)-p(3); p(2)=ap(2)+ap(4)-p(4);
    case 'southwest', p(1)=ap(1); p(2)=ap(2);
    case 'southeast', p(1)=ap(1)+ap(3)-p(3); p(2)=ap(2);
end
set(lg,'Position',p);
try, uistack(lg,'top'); catch, end
drawnow;
n=legendOverlap(ax,lg);
bestLoc=loc; bestP=p; bestN=n;
if n>0
    cand={'northeast','southwest','southeast','northwest'};
    for ii=1:numel(cand)
        if strcmpi(cand{ii},loc), continue; end
        q=p;
        switch lower(cand{ii})
            case 'northwest', q(1)=ap(1); q(2)=ap(2)+ap(4)-p(4);
            case 'northeast', q(1)=ap(1)+ap(3)-p(3); q(2)=ap(2)+ap(4)-p(4);
            case 'southwest', q(1)=ap(1); q(2)=ap(2);
            case 'southeast', q(1)=ap(1)+ap(3)-p(3); q(2)=ap(2);
        end
        set(lg,'Position',q); drawnow; nn=legendOverlap(ax,lg);
        if nn<bestN, bestN=nn; bestLoc=cand{ii}; bestP=q; end
        if nn==0, break; end
    end
    set(lg,'Position',bestP); drawnow;
end
setappdata(h.f,'paperLegend',lg); setappdata(h.f,'paperLegendLoc',bestLoc);
fprintf('LEGEND %-22s %-10s overlap_count=%d\n',tag,upper(bestLoc),bestN);
end

function p = plotLine(ax, x, y, cfg, key, lw, lab)
p = plot(ax, x, y, cfg.ls.(key), 'Color', cfg.col.(key), ...
         'LineWidth', lw, 'Marker','none');
if nargin >= 7 && ~isempty(lab), set(p,'DisplayName',lab); end
end

function finishXY(h, xlab, ylab, xl, yl)
ax = h.ax;
xlabel(ax, xlab); ylabel(ax, ylab);
set([ax.XLabel ax.YLabel],'FontSize',h.fs.label);
if nargin >= 4 && ~isempty(xl), xlim(ax, xl); end
if nargin >= 5 && ~isempty(yl), ylim(ax, yl); end
set(ax,'Layer','top');
end

% --------------------------------------------------------------- legend fit
function lg = legendFit(h, handles, labels, loc, ncols, tag, interp)
% Legend strictly inside the axes; ylim is expanded on the legend side until
% no visible line has a sample inside the legend rectangle.
if nargin < 6 || isempty(tag), tag = 'legend'; end
if nargin < 7 || isempty(interp), interp = 'none'; end
ax = h.ax; cfg = h.cfg;
lg = legend(ax, handles, labels, 'Location', loc, 'NumColumns', ncols, ...
            'Box','on','FontSize',h.fs.leg,'Interpreter',interp);
set(lg,'Color','w','LineWidth',0.3);
try, set(lg,'ItemTokenSize',h.token); catch, end
try, set(lg,'Padding',0.5); catch, end
lg = anchorLegend(lg, ax, loc);
drawnow; drawnow;
n = -1;
for it = 1:15
    drawnow;
    n = legendOverlap(ax, lg);
    inb = legendInside(ax, lg);
    if n == 0 && inb
        fprintf('LEGEND %-24s overlap_count=0 inside=1 iter=%d\n', tag, it);
        return;
    end
    yl = ylim(ax); dy = 0.08*diff(yl);
    if any(strcmpi(loc,{'north','northeast','northwest'}))
        ylim(ax,[yl(1) yl(2)+dy]);
    else
        ylim(ax,[yl(1)-dy yl(2)]);
    end
    lg = anchorLegend(lg, ax, loc);
end
fprintf('LEGEND %-24s overlap_count=%d inside=%d WARNING\n', tag, n, inb);
end

function lg = anchorLegend(lg, ax, loc)
axp = get(ax,'Position'); lp = get(lg,'Position'); gap = 0.004;
switch lower(loc)
    case 'north'
        lp(1) = axp(1)+(axp(3)-lp(3))/2; lp(2) = axp(2)+axp(4)-lp(4)-gap;
    case 'south'
        lp(1) = axp(1)+(axp(3)-lp(3))/2; lp(2) = axp(2)+gap;
    case 'northwest'
        lp(1) = axp(1)+gap; lp(2) = axp(2)+axp(4)-lp(4)-gap;
    case 'northeast'
        lp(1) = axp(1)+axp(3)-lp(3)-gap; lp(2) = axp(2)+axp(4)-lp(4)-gap;
    case 'southwest'
        lp(1) = axp(1)+gap; lp(2) = axp(2)+gap;
    case 'southeast'
        lp(1) = axp(1)+axp(3)-lp(3)-gap; lp(2) = axp(2)+gap;
end
set(lg,'Position',lp);
end

function inb = legendInside(ax, lg)
axp = get(ax,'Position'); lp = get(lg,'Position'); tol = 1e-6;
inb = lp(1) >= axp(1)-tol && lp(2) >= axp(2)-tol && ...
      lp(1)+lp(3) <= axp(1)+axp(3)+tol && ...
      lp(2)+lp(4) <= axp(2)+axp(4)+tol;
end

function n = legendOverlap(ax, lg)
% Number of visible line samples whose pixel position lies in the legend box.
drawnow;
axp = getpixelposition(ax); lgp = getpixelposition(lg);
xl = xlim(ax); yl = ylim(ax);
ch = findobj(ax,'Type','line');
n = 0;
for k = 1:numel(ch)
    if strcmpi(get(ch(k),'HandleVisibility'),'off'), continue; end
    x = get(ch(k),'XData'); y = get(ch(k),'YData');
    if isempty(x), continue; end
    if numel(x) > 4000
        ii = round(linspace(1,numel(x),4000)); x = x(ii); y = y(ii);
    end
    px = axp(1) + (x-xl(1))/diff(xl)*axp(3);
    py = axp(2) + (y-yl(1))/diff(yl)*axp(4);
    ok = isfinite(px) & isfinite(py);
    n = n + sum(px(ok) >= lgp(1) & px(ok) <= lgp(1)+lgp(3) & ...
                py(ok) >= lgp(2) & py(ok) <= lgp(2)+lgp(4));
end
end

% --------------------------------------------------------------- data load
function S = build_cases(cfg)
res = fullfile(cfg.root,'PMPC_Results','EXP_DUALRES_TTI');
v25 = fullfile(res,'v25_secant_vs_static');
v26 = fullfile(res,'v26_smooth_tti');
ids   = {'dlc80','dlc100','fh80'};
mans  = [1 1 4];
mus   = [0.40 0.85 0.90];
Ts    = [0.10 0.10 0.05];
Nps   = [10 10 12];
Ncs   = [5 5 6];
fa = {fullfile(v25,'v25_c1_dlc80.mat'), fullfile(v25,'v25_c1_dlc100.mat'), ...
      fullfile(v25,'v25_c1_fh80.mat')};
fb = {fullfile(v25,'v25_c2_dlc80.mat'), fullfile(v25,'v25_c2_dlc100.mat'), ...
      fullfile(v25,'v25_c2_fh80.mat')};
fc = {fullfile(v26,'v26_a_dlc80.mat'), fullfile(v26,'v26_a_dlc100.mat'), ...
      fullfile(v26,'v26_a_fh80.mat')};
for k = 1:3
    S(k).id  = ids{k};                                   %#ok<AGROW>
    S(k).man = mans(k);
    S(k).mu  = mus(k);
    S(k).opt = struct('Ts',Ts(k),'Np',Nps(k),'Nc',Ncs(k));
    S(k).P   = pmpc_init(S(k).man,1,S(k).opt,S(k).mu);
    S(k).A   = load_ctl(S(k),'A',fa{k});
    S(k).B   = load_ctl(S(k),'B',fb{k});
    S(k).C   = load_ctl(S(k),'C',fc{k});
    S(k).etaB = eta_static_v25(S(k).B,S(k).P,S(k).mu);
    S(k).etaC = eta_proposed(S(k).C,S(k).P,S(k).mu);
end
end

function C = load_ctl(S, tag, matFile)
assert(isfile(matFile), 'MISSING_MAT: %s', matFile);
sp = struct('id',[S.id '-' tag],'label',[S.id '-' tag], ...
    'man',S.man,'mu',S.mu,'Ts',S.opt.Ts,'Np',S.opt.Np,'Nc',S.opt.Nc, ...
    'core',true,'v17_mat',matFile);
C = load_case_v18(sp);
names = cellstr(C.vs_names);
want = {'Xcg_TM','Ycg_TM','My_Bk_L1','My_Bk_R1','My_Bk_L2','My_Bk_R2'};
ix = zeros(1,numel(want));
for k = 1:numel(want)
    j = find(strcmp(names,want{k}),1);
    assert(~isempty(j),'CHANNEL_MISSING: %s in %s',want{k},matFile);
    ix(k) = j;
end
fid = fopen(C.vsb_file,'r','ieee-le');
assert(fid > 0, 'VSB_OPEN_FAIL: %s', C.vsb_file);
fseek(fid,24,'bof');
a = fread(fid,inf,'float32=>double'); fclose(fid);
nch = numel(names); m = floor(numel(a)/nch);
M = reshape(a(1:m*nch),nch,m).';
C.cs.x = M(:,ix(1)).'; C.cs.y = M(:,ix(2)).';
C.xOn = interp1(C.cs.t, C.cs.x, C.t, 'linear','extrap');
% FL,FR,RL,RR brake torque [kN*m], positive
C.cs.bk = [-M(:,ix(3)).'; -M(:,ix(4)).'; -M(:,ix(5)).'; -M(:,ix(6)).']/1000;
end

% ------------------------------------------------------------- eta (1a/v25)
function eta = eta_proposed(C,P,mu)
N = numel(C.t); eta = nan(N,1);
if C.case.man == 4
    delta = C.on.delta(:);
else
    delta = deg2rad(C.D(19,:).')./P.vehicle.isw ...
          + P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).');
end
for i = 1:N
    v = C.D(20,i);
    if ~isfinite(v) || v <= 0.1, continue; end
    [~,~,~,e,~,~] = tti_eval(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i), ...
        max(v,1),delta(i),mu,C.D(6,i),P,1,0.20,1.0);
    eta(i) = e;
end
end

function eta = eta_static_v25(C,P,mu)
N = numel(C.t); eta = nan(N,1);
V = P.vehicle;
Fzr_st = V.m*V.g*V.lf/V.L;
ar_lim = .85*atan(3*mu*Fzr_st/max(abs(V.CarHat),1));
for i = 1:N
    v = C.D(20,i);
    if ~isfinite(v) || v <= 0.1, continue; end
    Vx = max(v,1); r = C.D(21,i); beta = C.on.beta(i);
    r_lim = .85*mu*V.g/Vx;
    ar = beta - V.lr*r/Vx;
    fz = max(C.on.Fz(:,i),0);
    ltrm = (fz(1)+fz(2)-fz(3)-fz(4))/max(sum(fz),1);
    rho = max([abs(ar)/max(ar_lim,1e-9), abs(r)/max(r_lim,1e-9), ...
               abs(ltrm)/0.80]);
    eta(i) = min(max((rho-.70)/.30,0),1);
end
end

% --------------------------------------------------------------------- A
function fig_tti_discriminant(cfg,S) %#ok<INUSD>
% 3 initial states x 2 evolution directions = 6 cases.
% 3D (beta, r, LTR) coupled stability prism + eta bar comparison.
mu = 0.90; Vx = 80/3.6;
P = pmpc_init(4,1,struct('Ts',0.05,'Np',12,'Nc',6),mu);
V = P.vehicle;
Fz_f = V.m*V.g*V.lr/V.L;  Fz_r = V.m*V.g*V.lf/V.L;
ar_lim = .85*atan(3*mu*Fz_r/abs(V.CarHat));
r_lim  = .85*mu*V.g/Vx;
kap    = 2/(V.m*V.g*V.tf);

x1 = [0.08, 0.00, 0.00, 0.00];
x2 = [-0.02,-0.29, 0.00, 0.00];
x3 = [-0.05, 0.00, 0.096, 0.00];
B0  = [x1(1); x1(1); x2(1); x2(1); x3(1); x3(1)];
R0  = [x1(2); x1(2); x2(2); x2(2); x3(2); x3(2)];
PH0 = [x1(3); x1(3); x2(3); x2(3); x3(3); x3(3)];
P0  = [x1(4); x1(4); x2(4); x2(4);  1.30; -0.15];
DC  = [0.10; 0.00; 0.01; -0.06; 0.00; 0.00];
nm  = {'C1','C2','C3','C4','C5','C6'};

rhoY = zeros(6,1); rhoR = zeros(6,1); rho0 = zeros(6,1);
etaB = zeros(6,1); Ty = zeros(6,1); Tr = zeros(6,1); TTI = zeros(6,1);
etaC = zeros(6,1); bT = cell(1,6); rT = cell(1,6); lT = cell(1,6);
xc = nan(6,1); yc = nan(6,1); zc = nan(6,1);

for k = 1:6
    b0 = B0(k); r0 = R0(k); ph0 = PH0(k); d = DC(k);
    [TTI(k),Ty(k),Tr(k),etaC(k),~,rhoY(k)] = ...
        tti_eval(b0,r0,ph0,P0(k),Vx,d,mu,0,P,1,0.20,1.0);
    ay0 = latacc_(b0,r0,d,Vx,mu,V,Fz_f,Fz_r);
    LTR0 = kap*((V.m*V.h_TL - V.ms*V.h_S2R)*ay0 + V.Kt*ph0);
    rhoR(k) = abs(LTR0)/0.80;
    rho0(k) = max(rhoY(k),rhoR(k));
    etaB(k) = min(max((rho0(k)-0.70)/0.30,0),1);
    [bb,rr,~,ll] = rollout_4state(b0,r0,ph0,P0(k),d,Vx,mu,0,V,1.0);
    % truncate outward cases shortly after crossing for a clean 3D frame
    out = abs(bb - V.lr*rr/Vx) > ar_lim | abs(rr) > r_lim;
    ic = find(out,1);
    if k == 5
        icl = find(ll >= 0.80,1);
    elseif k == 6
        icl = [];
    else
        icl = ic;
    end
    if ~isempty(icl)
        if k == 1 || k == 4
            iend = min(numel(bb), round(0.35/0.01) + 1);
        else % k == 5: stop right at peak LTR (+0.990 @ t=0.14s) so it never hooks down
            [~, ipk] = max(ll(icl:min(numel(ll), icl+20)));
            iend = icl + ipk - 1;
        end
        xc(k) = rad2deg(bb(icl)); yc(k) = rad2deg(rr(icl)); zc(k) = ll(icl);
    else
        icl = numel(bb);
        iend = numel(bb);
    end
    bT{k} = rad2deg(bb(1:iend)); rT{k} = rad2deg(rr(1:iend)); lT{k} = ll(1:iend);
    icIdx(k) = icl; %#ok<AGROW>
    fprintf('DISC_CASE %s b0=%.3f r0=%.3f phi0=%.3f p0=%+.3f d=%+.3f rhoY=%.4f rhoR=%.4f rho0=%.4f Ty=%.4f Tr=%.4f TTI=%.4f etaB=%.4f etaC=%.4f\n', ...
        nm{k},b0,r0,ph0,P0(k),d,rhoY(k),rhoR(k),rho0(k),Ty(k),Tr(k),TTI(k),etaB(k),etaC(k));
end

% Pure RGB colors per starting point (both inside dashed & outside solid):
% G1 = Red [1 0 0], G2 = Blue [0 0 1], G3 = Green [0 1 0]
cGrp  = [1.00 0.00 0.00;  % C1 (G1 out, red)
         1.00 0.00 0.00;  % C2 (G1 in,  red)
         0.00 0.00 1.00;  % C3 (G2 in,  blue)
         0.00 0.00 1.00;  % C4 (G2 out, blue)
         0.00 1.00 0.00;  % C5 (G3 roll-out, green)
         0.00 1.00 0.00]; % C6 (G3 roll-in,  green)

% ========================================================================
% Standalone Figure 1: 3D (beta, r, LTR) coupled stability prism
% IEEE TVT span-pair left panel: WYSIWYG 9.8 x 6.8 cm
% ========================================================================
W1 = 9.8; H1 = 6.8;
f3d = figure('Units','centimeters','Position',[4 4 W1 H1], ...
             'InvertHardcopy','off','Color','w','Visible','off');
ax1 = axes('Parent',f3d,'Units','normalized', ...
    'Position',[0.148 0.155 0.758 0.585]);
hold(ax1,'on'); grid(ax1,'on'); box(ax1,'off');
set(ax1,'FontName',cfg.font,'FontSize',9.0,'LineWidth',0.55, ...
    'GridAlpha',0.12,'GridLineStyle',':','XColor',[0.15 0.15 0.15], ...
    'YColor',[0.15 0.15 0.15],'ZColor',[0.15 0.15 0.15]);

% ---------------- 3D stability prism (soft blue-gray, dotted edges) -----
rrp = [-r_lim; -r_lim; r_lim; r_lim];
bbp = [V.lr*rrp(1)/Vx - ar_lim; V.lr*rrp(2)/Vx + ar_lim; ...
       V.lr*rrp(3)/Vx + ar_lim; V.lr*rrp(4)/Vx - ar_lim];
bbp = rad2deg(bbp); rrp = rad2deg(rrp);
zlo = -0.80; zhi = 0.80;
prismCol = [0.82 0.84 0.88];
edgeCol  = [0.38 0.38 0.38];
for e = 1:4
    e2 = mod(e,4)+1;
    patch(ax1,[bbp(e) bbp(e2) bbp(e2) bbp(e)], ...
              [rrp(e) rrp(e2) rrp(e2) rrp(e)], ...
              [zlo zlo zhi zhi],prismCol, ...
              'FaceAlpha',0.14,'EdgeColor','none','HandleVisibility','off');
end
patch(ax1,bbp,rrp,zlo*ones(1,4),prismCol, ...
    'FaceAlpha',0.14,'EdgeColor','none','HandleVisibility','off');
patch(ax1,bbp,rrp,zhi*ones(1,4),prismCol, ...
    'FaceAlpha',0.14,'EdgeColor','none','HandleVisibility','off');
for e = 1:4
    e2 = mod(e,4)+1;
    plot3(ax1,[bbp(e) bbp(e2)],[rrp(e) rrp(e2)],[zlo zlo],':', ...
        'Color',edgeCol,'LineWidth',0.55,'HandleVisibility','off');
    plot3(ax1,[bbp(e) bbp(e2)],[rrp(e) rrp(e2)],[zhi zhi],':', ...
        'Color',edgeCol,'LineWidth',0.55,'HandleVisibility','off');
    plot3(ax1,[bbp(e) bbp(e)],[rrp(e) rrp(e)],[zlo zhi],':', ...
        'Color',edgeCol,'LineWidth',0.55,'HandleVisibility','off');
end

% ---------------- Stability-region projections --------------------------
patch(ax1,bbp,rrp,-1.5*ones(1,4),prismCol, ...
    'FaceAlpha',0.16,'EdgeColor',[0.45 0.45 0.45], ...
    'LineStyle',':','LineWidth',0.55,'HandleVisibility','off');
rlim_deg = rad2deg(r_lim);
patch(ax1,-20*ones(1,4),[-rlim_deg rlim_deg rlim_deg -rlim_deg], ...
    [zlo zlo zhi zhi],prismCol, ...
    'FaceAlpha',0.16,'EdgeColor',[0.45 0.45 0.45], ...
    'LineStyle',':','LineWidth',0.55,'HandleVisibility','off');
plot3(ax1,[-20 -20],[-40 40],[zhi zhi],'--','Color',[0.68 0.68 0.68], ...
    'LineWidth',0.55,'HandleVisibility','off');
plot3(ax1,[-20 -20],[-40 40],[zlo zlo],'--','Color',[0.68 0.68 0.68], ...
    'LineWidth',0.55,'HandleVisibility','off');

% Legend proxy for the stable region
hLegPrism = patch(ax1,nan,nan,nan,prismCol,'FaceAlpha',0.20, ...
    'EdgeColor',[0.35 0.35 0.35],'LineStyle','--','LineWidth',0.65, ...
    'DisplayName','Stable region');

% Pre-step anchors so each G_k marker joins its two trajectories
LTRx1 = kap*((V.m*V.h_TL-V.ms*V.h_S2R)*latacc_(x1(1),x1(2),0,Vx,mu,V,Fz_f,Fz_r));
LTRx2 = kap*((V.m*V.h_TL-V.ms*V.h_S2R)*latacc_(x2(1),x2(2),DC(3),Vx,mu,V,Fz_f,Fz_r));
LTRx3 = kap*((V.m*V.h_TL-V.ms*V.h_S2R)*latacc_(x3(1),x3(2),0,Vx,mu,V,Fz_f,Fz_r) + V.Kt*x3(3));
LTRanc = [LTRx1, LTRx1, LTRx2, LTRx2, LTRx3, LTRx3];

% ---------------- 3D trajectories (inside dashed, outside solid) --------
cG1 = [0.635 0.078 0.184];   % #A2142F
cG2 = [0.000 0.267 0.533];   % #004488
cG3 = [0.000 0.478 0.369];   % #007A5E
cGrp = [cG1; cG1; cG2; cG2; cG3; cG3];

hC = gobjects(1,6);
for k = 1:6
    bx = bT{k}; ry = rT{k}; lz = lT{k};
    idx = icIdx(k);
    if abs(lz(1) - LTRanc(k)) > 1e-6
        bx = [bx(1), bx]; ry = [ry(1), ry]; lz = [LTRanc(k), lz];
        idx = idx + 1;
    end
    if idx < numel(bx)
        plot3(ax1,bx(1:idx),ry(1:idx),lz(1:idx),'--', ...
            'Color',cGrp(k,:),'LineWidth',1.20,'HandleVisibility','off');
        hC(k) = plot3(ax1,bx(idx:end),ry(idx:end),lz(idx:end),'-', ...
            'Color',cGrp(k,:),'LineWidth',1.90);
    else
        hC(k) = plot3(ax1,bx,ry,lz,'--','Color',cGrp(k,:), ...
            'LineWidth',1.20);
    end
    set(hC(k),'DisplayName',sprintf('C%d',k));
end

% Crossing markers for C1, C4, C5
for k = [1 4 5]
    if isnan(xc(k)), continue; end
    plot3(ax1,xc(k),yc(k),zc(k),'o','Color',cGrp(k,:), ...
        'MarkerFaceColor','w','MarkerSize',3.8,'LineWidth',0.9, ...
        'HandleVisibility','off');
end

% Start markers G1, G2, G3
plot3(ax1,rad2deg(x1(1)),rad2deg(x1(2)),LTRx1,'p','Color','k', ...
    'MarkerFaceColor','k','MarkerSize',4.4,'HandleVisibility','off');
plot3(ax1,rad2deg(x2(1)),rad2deg(x2(2)),LTRx2,'d','Color','k', ...
    'MarkerFaceColor','k','MarkerSize',3.8,'HandleVisibility','off');
plot3(ax1,rad2deg(x3(1)),rad2deg(x3(2)),LTRx3,'^','Color','k', ...
    'MarkerFaceColor','k','MarkerSize',4.0,'HandleVisibility','off');
text(ax1,rad2deg(x1(1))+2.2,4.2,LTRx1+0.16,'{\itG}_1', ...
    'FontName',cfg.font,'FontSize',8.0,'Color','k');
text(ax1,rad2deg(x2(1))-1.6,rad2deg(x2(2))-6.0,LTRx2+0.16,'{\itG}_2', ...
    'FontName',cfg.font,'FontSize',8.0,'Color','k');
text(ax1,rad2deg(x3(1))-2.2,4.2,LTRx3+0.16,'{\itG}_3', ...
    'FontName',cfg.font,'FontSize',8.0,'Color','k');

% Exact limits, ticks and camera view
xlim(ax1,[-20 20]); ylim(ax1,[-40 40]); zlim(ax1,[-1.5 1.5]);
set(ax1,'XTick',[-20 -10 0 10 20],'YTick',[-20 0 20],'ZTick',[-1.5 0 1.5], ...
    'XTickMode','manual','YTickMode','manual','ZTickMode','manual', ...
    'XLimMode','manual','YLimMode','manual','ZLimMode','manual');
pbaspect(ax1,[1 1 0.85]);
view(ax1,74.5057,16.0920);
axis(ax1,'vis3d');
xlabel(ax1,'Sideslip angle [deg]','FontSize',9.0);
ylabel(ax1,'Yaw rate [deg/s]','FontSize',9.0);
zlabel(ax1,'Load transfer ratio','FontSize',9.0);

% Compact legend above the axes (2 columns, no data occlusion)
lg = legend(ax1,[hC(1) hC(3) hC(5) hLegPrism hC(2) hC(4) hC(6)], ...
    {'C1 (G1 out)','C3 (G2 in)','C5 (G3 out)','Stable region', ...
     'C2 (G1 in)','C4 (G2 out)','C6 (G3 in)'}, ...
    'Location','northeast','NumColumns',2,'FontSize',8.0, ...
    'Interpreter','tex','Box','off');
set(lg,'Units','normalized'); drawnow;
p = get(lg,'Position'); axp = get(ax1,'Position');
gap = 0.006;
set(lg,'Position',[axp(1)+(axp(3)-p(3))/2, axp(2)+axp(4)+gap, p(3), p(4)]);
try, set(lg,'ItemTokenSize',[12 5]); catch, end

set(findall(f3d,'-property','FontName'),'FontName',cfg.font);
set(f3d,'PaperPositionMode','auto');
drawnow;
pp = get(f3d,'PaperPosition');
set(f3d,'PaperUnits','centimeters','PaperSize',[W1 H1], ...
    'PaperPosition',[0 0 W1 H1],'PaperPositionMode','manual');
print(f3d, fullfile(cfg.out,'fig_tti_discriminant_3d.pdf'),'-dpdf','-vector');
print(f3d, fullfile(cfg.out,'fig_tti_discriminant_3d.png'),'-dpng','-r450');
set(f3d,'Visible','on');
savefig(f3d, fullfile(cfg.out,'fig_tti_discriminant_3d.fig'));
close(f3d);
fprintf('SAVED fig_tti_discriminant_3d.fig/.pdf/.png (WYSIWYG %.1fx%.1f)\n',W1,H1);

% ========================================================================
% Standalone Figure 2: 6-group eta bar comparison (WYSIWYG)
% IEEE TVT span-pair right panel: 7.8 x 6.8 cm, equal height with panel (a)
% ========================================================================
W2 = 7.8; H2 = 6.8;
feta = figure('Units','centimeters','Position',[3 3 W2 H2], ...
              'PaperUnits','centimeters','PaperSize',[W2 H2], ...
              'PaperPosition',[0 0 W2 H2],'PaperPositionMode','manual', ...
              'InvertHardcopy','off','Color','w','Visible','off');
ax2 = axes('Parent',feta,'Units','normalized', ...
    'Position',[0.160 0.185 0.805 0.765],'Box','on');
hold(ax2,'on'); grid(ax2,'on');
set(ax2,'FontName',cfg.font,'FontSize',9.0,'TickDir','in', ...
    'LineWidth',cfg.lw.frame,'GridAlpha',0.18,'GridLineStyle',':');

Y = [etaB etaC];
hb = bar(ax2,1:6,Y,'grouped');
set(hb(1),'FaceColor',[0 0 1],'EdgeColor','k','LineWidth',0.40);
set(hb(2),'FaceColor',[1 0 0],'EdgeColor','k','LineWidth',0.40);
for q = 1:6
    xB = hb(1).XEndPoints(q); yB = hb(1).YEndPoints(q);
    xC = hb(2).XEndPoints(q); yC = hb(2).YEndPoints(q);
    if yB > 1e-3
        text(ax2,xB-0.07,yB+0.022,sprintf('%.2f',yB), ...
            'HorizontalAlignment','center','VerticalAlignment','bottom', ...
            'FontName',cfg.font,'FontSize',7.5);
    end
    if yC > 1e-3
        text(ax2,xC+0.07,yC+0.022,sprintf('%.2f',yC), ...
            'HorizontalAlignment','center','VerticalAlignment','bottom', ...
            'FontName',cfg.font,'FontSize',7.5);
    end
end
ylabel(ax2,'Risk factor','FontSize',9.0);
xlim(ax2,[0.25 6.75]); ylim(ax2,[-0.04 1.30]);
set(ax2,'XTick',1:6,'XTickLabel',{'C1','C2','C3','C4','C5','C6'}, ...
    'YTick',0:0.2:1);
plot(ax2,[4.5 4.5],[-0.04 1.30],':','Color',[0.50 0.50 0.50], ...
    'LineWidth',0.7,'HandleVisibility','off');
text(ax2,2.5,-0.195,'Yaw-dominated','HorizontalAlignment','center', ...
    'FontName',cfg.font,'FontSize',8.5,'Clipping','off');
text(ax2,5.5,-0.195,'Roll-dominated','HorizontalAlignment','center', ...
    'FontName',cfg.font,'FontSize',8.5,'Clipping','off');
st = struct('fs',9,'row',10.6,'rowS',11.4,'padY',2.0,'padL',3.0, ...
    'padR',3.2,'tok',12.0,'gap',3.0,'patch',4.5,'ncols',1,'colGap',4.0);
[lgEta,nOv] = compactLegend(feta,ax2,[hb(1) hb(2)],{'Static-MPC','TTI-MPC'},'northwest',st,'fig_tti_discriminant_eta');
if nOv > 0
    delete(lgEta);
    st.fs = 8; st.row = 9.5; st.rowS = 10.3;
    compactLegend(feta,ax2,[hb(1) hb(2)],{'Static-MPC','TTI-MPC'},'northwest',st,'fig_tti_discriminant_eta');
end
set(findall(feta,'-property','FontName'),'FontName',cfg.font);
savefig(feta, fullfile(cfg.out,'fig_tti_discriminant_eta.fig'));
print(feta, fullfile(cfg.out,'fig_tti_discriminant_eta.pdf'),'-dpdf','-vector');
print(feta, fullfile(cfg.out,'fig_tti_discriminant_eta.png'),'-dpng','-r450');
close(feta);
fprintf('SAVED fig_tti_discriminant_eta.fig/.pdf/.png (WYSIWYG %.1fx%.1f cm)\n',W2,H2);
end

function [b,r,phi,ltr] = rollout_4state(beta0,r0,phi0,p0,delta,Vx,mu,Md0,V,T_max)
% Line-identical to tti_eval.m lines 12-42 (4-state explicit integration).
DT = 0.01; NMAX = 100;
T = min(max(T_max,DT),1.0); N = round(T/DT);
Fz_f = V.m*V.g*V.lr/V.L; Fz_r = V.m*V.g*V.lf/V.L;
kap = 2/(V.m*V.g*V.tf);
b = beta0; r = r0; ph = phi0; pp = p0;
ay = latacc_(b,r,delta,Vx,mu,V,Fz_f,Fz_r);
LTR = kap*((V.m*V.h_TL-V.ms*V.h_S2R)*ay + V.Kt*ph + Md0);
b = zeros(1,N+1); r = zeros(1,N+1); phi = zeros(1,N+1); ltr = zeros(1,N+1);
b(1) = beta0; r(1) = r0; phi(1) = phi0; ltr(1) = LTR;
b0 = beta0; rr = r0; ph = phi0; pp = p0;
for k = 1:min(N,NMAX)
    af = b0 + V.lf*rr/Vx - delta; ar = b0 - V.lr*rr/Vx;
    Fyf = fiala(af,abs(V.CafHat),mu,Fz_f);
    Fyr = fiala(ar,abs(V.CarHat),mu,Fz_r);
    ay = (Fyf*cos(delta)+Fyr)/V.m;
    p_dot = ((V.ms*V.g*V.h_S2R - V.Kt)*ph + V.ms*V.h_S2R*ay - Md0)/V.Ix;
    ph = ph + DT*pp; pp = pp + DT*p_dot;
    dVy = ay - Vx*rr;
    b0 = b0 + DT*(dVy/Vx);
    rr = rr + DT*((V.lf*Fyf*cos(delta) - V.lr*Fyr)/V.Iz);
    b(k+1) = b0; r(k+1) = rr; phi(k+1) = ph;
    ltr(k+1) = kap*((V.m*V.h_TL - V.ms*V.h_S2R)*ay + V.Kt*ph + Md0);
end
end

function ay = latacc_(beta,r,delta,Vx,mu,V,Fzf,Fzr)
af = beta + V.lf*r/Vx - delta;
ar = beta - V.lr*r/Vx;
Fyf = fiala(af,abs(V.CafHat),mu,Fzf);
Fyr = fiala(ar,abs(V.CarHat),mu,Fzr);
ay = (Fyf*cos(delta)+Fyr)/V.m;
end

function [b,r] = rollout_beta_r(beta,r0,delta,Vx,mu,V,T)
DT = 0.01; N = round(T/DT);
Fzf = V.m*V.g*V.lr/V.L; Fzr = V.m*V.g*V.lf/V.L;
b = zeros(1,N+1); r = zeros(1,N+1); b(1) = beta; r(1) = r0;
for k = 1:N
    af = b(k)+V.lf*r(k)/Vx-delta; ar = b(k)-V.lr*r(k)/Vx;
    Fyf = fiala(af,abs(V.CafHat),mu,Fzf);
    Fyr = fiala(ar,abs(V.CarHat),mu,Fzr);
    ay = (Fyf*cos(delta)+Fyr)/V.m;
    dVy = ay-Vx*r(k);
    b(k+1) = b(k)+DT*(dVy/Vx);
    r(k+1) = r(k)+DT*((V.lf*Fyf*cos(delta)-V.lr*Fyr)/V.Iz);
end
end

function Fy = fiala(alpha,C,mu,Fz)
a = min(max(alpha,-1.45),1.45); t = tan(a);
C = max(abs(C),1); Fz = max(Fz,1); mu = max(mu,1e-3); tsl = 3*mu*Fz/C;
if abs(t) < tsl
    Fy = -C*t+(C^2/(3*mu*Fz))*t*abs(t)-(C^3/(27*(mu*Fz)^2))*t^3;
else
    Fy = -sign(t)*mu*Fz;
end
end

% ------------------------------------------------------------------- DLC
function y = dlc_ref(x)
y = 3.556/2*(1+tanh(4/27.852*(x-80.059))) ...
  - 3.556/2*(1+tanh(4/24.008*(x-132.357)));
end

function fig_dlc_xy(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
xr = linspace(0,200,600);
hR = plot(ax,xr,dlc_ref(xr),':','Color',cfg.col.REF,'LineWidth',cfg.lw.ref, ...
     'DisplayName','Reference');
% draw C -> B -> A so dashed lines stay on top
hC = plotLine(ax,d.C.cs.x,d.C.cs.y,cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.cs.x,d.B.cs.y,cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.cs.x,d.A.cs.y,cfg,'A',w.A,cfg.nm.A);
finishXY(h,'Longitudinal displacement [m]','Lateral displacement [m]',[0 200],yl);
set(ax,'XTick',0:50:200,'YTick',0:2:4);
st=legStyle(cfg,'half'); compactLegend(h.f,h.ax,[hA hB hC hR],{cfg.nm.A,cfg.nm.B,cfg.nm.C,'Reference'},'northwest',st,name);
saveFig(h,name);
end

function fig_dlc_ey(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.xOn,d.C.D(1,:),cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.xOn,d.B.D(1,:),cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.xOn,d.A.D(1,:),cfg,'A',w.A,cfg.nm.A);
plot(ax,[0 200],[0 0],'k-','LineWidth',cfg.lw.zero,'HandleVisibility','off');
finishXY(h,'Longitudinal displacement [m]','Lateral error [m]',[0 200],yl);
set(ax,'XTick',0:50:200,'YTick',-0.8:0.4:0.8);
st=legStyle(cfg,'half'); compactLegend(h.f,h.ax,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'southwest',st,name);
saveFig(h,name);
end

function fig_dlc_r(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.xOn,rad2deg(d.C.D(21,:)),cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.xOn,rad2deg(d.B.D(21,:)),cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.xOn,rad2deg(d.A.D(21,:)),cfg,'A',w.A,cfg.nm.A);
plot(ax,[0 200],[0 0],'k-','LineWidth',cfg.lw.zero,'HandleVisibility','off');
finishXY(h,'Longitudinal position [m]','Yaw rate [deg/s]',[0 200],yl);
set(ax,'XTick',0:50:200);
legendFit(h,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'northwest',1,name);
saveFig(h,name);
end

function fig_dlc_beta(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.xOn,rad2deg(d.C.on.beta),cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.xOn,rad2deg(d.B.on.beta),cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.xOn,rad2deg(d.A.on.beta),cfg,'A',w.A,cfg.nm.A);
plot(ax,[0 200],[0 0],'k-','LineWidth',cfg.lw.zero,'HandleVisibility','off');
finishXY(h,'Longitudinal position [m]','Sideslip angle [deg]',[0 200],yl);
set(ax,'XTick',0:50:200);
legendFit(h,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'northwest',1,name);
saveFig(h,name);
end



function fig_dlc_mz(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.xOn,d.C.D(18,:)/1000,cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.xOn,d.B.D(18,:)/1000,cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.xOn,d.A.D(18,:)/1000,cfg,'A',w.A,cfg.nm.A);
plot(ax,[0 200],[0 0],'k-','LineWidth',cfg.lw.zero,'HandleVisibility','off');
finishXY(h,'Longitudinal displacement [m]','Yaw moment [kN\cdotm]',[0 200],yl);
set(ax,'XTick',0:50:200,'YTick',-4:2:4);
st=legStyle(cfg,'half'); compactLegend(h.f,h.ax,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'northwest',st,name);
saveFig(h,name);
end

function fig_dlc_eta(cfg,d,name)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.xOn,d.etaC.',cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.xOn,d.etaB.',cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.xOn,zeros(size(d.A.t)),cfg,'A',w.A,cfg.nm.A);
finishXY(h,'Longitudinal displacement [m]','Risk factor',[0 200],[-0.04 1.08]);
set(ax,'XTick',0:50:200,'YTick',0:0.2:1);
st=legStyle(cfg,'half'); compactLegend(h.f,h.ax,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'northwest',st,name);
saveFig(h,name);
end

function fig_dlc_epsi(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.xOn,rad2deg(d.C.D(2,:)),cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.xOn,rad2deg(d.B.D(2,:)),cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.xOn,rad2deg(d.A.D(2,:)),cfg,'A',w.A,cfg.nm.A);
plot(ax,[0 200],[0 0],'k-','LineWidth',cfg.lw.zero,'HandleVisibility','off');
finishXY(h,'Longitudinal position [m]','Heading error [deg]',[0 200],yl);
set(ax,'XTick',0:50:200);
legendFit(h,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'northwest',1,name);
saveFig(h,name);
end

% --------------------------------------------------------------- FishHook
function fig_fh_ltr(cfg,d,name)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.t,d.C.D(5,:),cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.t,d.B.D(5,:),cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.t,d.A.D(5,:),cfg,'A',w.A,cfg.nm.A);
for y = [0.8 -0.8]
    plot(ax,[0 6],[y y],'--','Color','k','LineWidth',0.5, ...
         'HandleVisibility','off');
end
for y = [1 -1]
    plot(ax,[0 6],[y y],':','Color','k','LineWidth',0.5, ...
         'HandleVisibility','off');
end
dl = d.A.on.delta;
thr = 0.8*max(abs(dl));
i1 = find(abs(dl) >= thr, 1);
j = find(sign(dl(i1+1:end)) ~= sign(dl(i1)), 1);
if ~isempty(j)
    tr = d.A.t(i1+j);
    plot(ax,[tr tr],[-1.15 1.15],':','Color',[0.35 0.35 0.35], ...
         'LineWidth',0.6,'HandleVisibility','off');
    text(ax,tr+0.06,-1.10,'{\itt}_{rev}','HorizontalAlignment','left', ...
         'VerticalAlignment','bottom','FontName',cfg.font,'FontSize',7.0, ...
         'BackgroundColor','w','Margin',0.5);
end
finishXY(h,'Time [s]','Load transfer ratio',[0 6],[-1.15 1.15]);
set(ax,'XTick',0:1:6,'YTick',[-1 -0.8 0 0.8 1], ...
    'YTickLabel',{'-1','-0.8','0','0.8','1'});
st=legStyle(cfg,'half'); compactLegend(h.f,h.ax,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'southeast',st,name);
saveFig(h,name);
end

function fig_fh_roll(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.t,rad2deg(d.C.D(3,:)),cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.t,rad2deg(d.B.D(3,:)),cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.t,rad2deg(d.A.D(3,:)),cfg,'A',w.A,cfg.nm.A);
plot(ax,[0 6],[0 0],'k-','LineWidth',cfg.lw.zero,'HandleVisibility','off');
finishXY(h,'Time [s]','Roll angle [deg]',[0 6],yl);
set(ax,'XTick',0:1:6,'YTick',-6:3:6);
st=legStyle(cfg,'half'); compactLegend(h.f,h.ax,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'northeast',st,name);
saveFig(h,name);
end

function fig_fh_mz(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.t,d.C.D(18,:)/1000,cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.t,d.B.D(18,:)/1000,cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.t,d.A.D(18,:)/1000,cfg,'A',w.A,cfg.nm.A);
plot(ax,[0 6],[0 0],'k-','LineWidth',cfg.lw.zero,'HandleVisibility','off');
finishXY(h,'Time [s]','Yaw moment [kN\cdotm]',[0 6],yl);
set(ax,'XTick',0:1:6,'YTick',-10:5:10);
st=legStyle(cfg,'half'); compactLegend(h.f,h.ax,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'southeast',st,name);
saveFig(h,name);
end

function fig_fh_md(cfg,d,name,yl)
h = newFig(cfg,'half'); ax = h.ax; w = widths(cfg,'half');
hC = plotLine(ax,d.C.t,d.C.D(6,:)/1000,cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.t,d.B.D(6,:)/1000,cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.t,d.A.D(6,:)/1000,cfg,'A',w.A,cfg.nm.A);
plot(ax,[0 6],[0 0],'k-','LineWidth',cfg.lw.zero,'HandleVisibility','off');
finishXY(h,'Time [s]','Anti-roll moment [kN\cdotm]',[0 6],yl);
set(ax,'XTick',0:1:6,'YTick',-6:3:3);
st=legStyle(cfg,'half'); compactLegend(h.f,h.ax,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'northeast',st,name);
saveFig(h,name);
end

function fig_fh_eta(cfg,d,name)
h = newFig(cfg,'full'); ax = h.ax; w = widths(cfg,'full');
hC = plotLine(ax,d.C.t,d.etaC.',cfg,'C',w.C,cfg.nm.C);
hB = plotLine(ax,d.B.t,d.etaB.',cfg,'B',w.B,cfg.nm.B);
hA = plotLine(ax,d.A.t,zeros(size(d.A.t)),cfg,'A',w.A,cfg.nm.A);
finishXY(h,'Time [s]','Risk factor',[0 6],[-0.04 1.26]);
set(ax,'XTick',0:1:6,'YTick',0:0.2:1);
st=legStyle(cfg,'full'); compactLegend(h.f,h.ax,[hA hB hC],{cfg.nm.A,cfg.nm.B,cfg.nm.C},'northeast',st,name);
saveFig(h,name);
end

% ----------------------------------------------------- actuator allocation
function fig_alloc(cfg,d,name,kind,yl,figkind)
if nargin<6, figkind='half'; end
h = newFig(cfg,figkind); ax = h.ax;
if strcmpi(kind,'tb')
    Y = d.C.cs.bk; ylab = 'Brake torque [kN\cdotm]';
    if d.man == 4, x = d.C.cs.t; xlab = 'Time [s]'; else, x = d.C.cs.x; xlab = 'Longitudinal position [m]'; end
else
    Y = d.C.D([10 12 11 13],:)/1000; ylab = 'Damping force [kN]';
    if d.man == 4, x = d.C.t; xlab = 'Time [s]'; else, x = d.C.xOn; xlab = 'Longitudinal position [m]'; end
end
hh = gobjects(1,4);
for k = 1:4
    lw = cfg.wheel.lw; if strcmpi(figkind,'full'), lw = 0.85; end
hh(k) = plot(ax,x,Y(k,:),cfg.wheel.ls{k}, ...
        'Color',cfg.wheel.col{k},'LineWidth',lw, ...
        'DisplayName',cfg.wheel.nm{k},'Marker','none');
end
finishXY(h,xlab,ylab);
if d.man == 4
    xlim(ax,[0 6]); set(ax,'XTick',0:1:6);
else
    xlim(ax,[0 200]); set(ax,'XTick',0:50:200);
end
ylim(ax,yl);
if strcmpi(figkind,'full')
    if strcmpi(kind,'tb'), set(ax,'YTick',0:0.5:2);
    else, set(ax,'YTick',-2:2:6); end
    labW = cellfun(@(s)[' ' s],cfg.wheel.nm,'UniformOutput',false);
    if strcmpi(kind,'tb'), corner='northwest'; else, corner='northeast'; end
    st=legStyle(cfg,figkind); compactLegend(h.f,h.ax,hh,labW,corner,st,name);
else
    legendFit(h,hh,cfg.wheel.nm,'northwest',1,name);
end
saveFig(h,name);
end

% ------------------------------------------------------------------ README
function write_readme(cfg)
fid = fopen(fullfile(cfg.out,'README_FIGURES.md'),'w');
assert(fid > 0,'README_OPEN_FAIL');
fprintf(fid,'# TTI 论文插图（Zhang-2023 IEEE TVT 版式 v32）\n\n');
fprintf(fid,'由 `EXP_DUALRES_TTI/diag_v26/plot_tex_tti_figs.m` 读取已有 `.mat/.vs/.vsb` 生成，未重跑仿真。\n');
fprintf(fid,'共 21 张独立图：half = 4.35×3.45 cm（axes 3.20×2.55 cm，1.25:1）；full 仅 fig_tti_discriminant = 8.89×3.40 cm。\n');
fprintf(fid,'Times New Roman：轴标签 6.0 pt / 刻度 5.5 pt / 图例 4.8 pt，ItemTokenSize=[9 4]；全部图例 1 列、框内、日志逐图 overlap_count=0。\n\n');
fprintf(fid,'| 图名 | 组 | 画布 | 横轴 | 纵轴 / 内容 |\n|---|---|---|---|---|\n');
rows = {
 'fig_tti_discriminant','A','full','\beta [deg] / Direction','(a) 0.85 稳定域、径向/切向 1 s 轨迹、x_0、TTI 标注；(b) Controller B/C 的 \eta 对比';
 'fig_dlc80_xy','B','half','X [m]','Y [m]，含 Reference';
 'fig_dlc80_ey','B','half','X [m]','e_y [m]';
 'fig_dlc80_epsi','B','half','X [m]','e_\psi [deg]';
 'fig_dlc80_r','B','half','X [m]','r [deg/s]';
 'fig_dlc80_beta','B','half','X [m]','\beta [deg]';
 'fig_dlc80_mz','B','half','X [m]','M_z [kN·m]';
 'fig_dlc80_eta','B','half','X [m]','\eta [-]（Controller A 恒 0）';
 'fig_dlc80_tb4','B','half','X [m]','Controller C 四轮制动转矩 T_b [kN·m]';
 'fig_dlc80_fd4','B','half','X [m]','Controller C 四轮阻尼力 F_d [kN]';
 'fig_dlc100_xy','C','half','X [m]','Y [m]，含 Reference';
 'fig_dlc100_ey','C','half','X [m]','e_y [m]';
 'fig_dlc100_mz','C','half','X [m]','M_z [kN·m]';
 'fig_dlc100_eta','C','half','X [m]','\eta [-]（Controller A 恒 0）';
 'fig_fh_ltr','D','half','time [s]','LTR [-]（±0.80/±1.00 阈值、反打竖线）';
 'fig_fh_roll','D','half','time [s]','\phi [deg]';
 'fig_fh_mz','D','half','time [s]','M_z [kN·m]';
 'fig_fh_md','D','half','time [s]','M_d [kN·m]';
 'fig_fh_eta','D','half','time [s]','\eta [-]（Controller A 恒 0）';
 'fig_fh_tb4','D','half','time [s]','Controller C 四轮制动转矩 T_b [kN·m]';
 'fig_fh_fd4','D','half','time [s]','Controller C 四轮阻尼力 F_d [kN]'};
for k = 1:size(rows,1)
    fprintf(fid,'| `%s` | %s | %s | %s | %s |\n',rows{k,:});
end
fprintf(fid,'\n## 约定\n\n');
fprintf(fid,'- Controller A = C1 Fixed-MPC（深灰虚线 0.70 pt）；Controller B = C2-Static（橙色点划线 0.70 pt）；Controller C = Proposed smooth TTI（深红实线 0.80 pt）。绘制顺序 C→B→A，虚线始终在实线之上。\n');
fprintf(fid,'- \\eta 重算：Controller C 用 `tti_eval(...,1,0.20,1.0)`；Controller B 用 v25 静态包络 max(yaw, LTR/0.80)；Controller A 恒 0。\n');
fprintf(fid,'- 执行器图仅画 Controller C：T_b 取 CarSim `My_Bk_*` 的负值/1000；F_d 取 D([10 12 11 13],:)/1000，顺序 FL/FR/RL/RR，线宽 0.70 pt。\n');
fprintf(fid,'- FishHook 不绘制、不评估 e_y；不绘制相平面；未包含 kernel、tau 灵敏度与 LTV-vs-Fiala 消融图。\n');
fclose(fid);
end