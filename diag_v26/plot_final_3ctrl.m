function plot_final_3ctrl(whichCase)
%PLOT_FINAL_3CTRL  Paper figures for C1 / C2-Static / Proposed.
%   Reads existing D/t and .vs/.vsb logs only. No Simulink/CarSim run.
%   eta(t) is recomputed from the logged states with the online parameters
%   of each controller; C2-Static uses its v25 static envelope (yaw + LTR).

root = 'D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
res  = fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
if nargin<1, whichCase='all'; end
if strcmpi(whichCase,'dlc120')
    out=fullfile(res,'v27_dlc120_mu085');
else
    out=fullfile(res,'final_3ctrl_figs');
end
if ~isfolder(out), mkdir(out); end
addpath(fullfile(root,'diag_v18'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');

C = style_cfg();
S = cases(res);
if strcmpi(whichCase,'dlc120')
    S=S(4);
else
    S=S(1:3);
end
for k = 1:numel(S)
    S(k).C1 = load_case_v18(spec(S(k),'C1',S(k).c1));
    S(k).C2 = load_case_v18(spec(S(k),'C2',S(k).c2));
    S(k).P  = load_case_v18(spec(S(k),'Proposed',S(k).p));
    S(k).Parm = pmpc_init(S(k).man,1,S(k).opt,S(k).mu);
    S(k).etaC2 = eta_static_v25(S(k).C2,S(k).Parm,S(k).mu);
    S(k).etaP  = eta_proposed(S(k).P,S(k).Parm,S(k).mu);
    S(k).mC1 = metrics(S(k).C1);
    S(k).mC2 = metrics(S(k).C2);
    S(k).mP  = metrics(S(k).P);
    fprintf('FINAL_METRICS %s done\n',S(k).id);
end

if strcmpi(whichCase,'dlc120')
    plot_dlc(S,C,out);
    write_summary(S,out,'dlc120_metrics.md');
    fprintf('DLC120_PLOT_DONE');
    return;
end
plot_dlc(S(1),C,out);
plot_dlc(S(2),C,out);
plot_fh(S(3),C,out);
plot_bars(S,C,out);
write_summary(S,out);
fprintf('FINAL_3CTRL_DONE\n');
end

% -------------------------------------------------------------------------
function S = cases(res)
v25 = fullfile(res,'v25_secant_vs_static');
v26 = fullfile(res,'v26_smooth_tti');
S(1).id='dlc80'; S(1).title='DLC80-\mu0.40'; S(1).man=1; S(1).mu=0.40;
S(1).opt=struct('Ts',.1,'Np',10,'Nc',5);
S(1).c1=fullfile(v25,'v25_c1_dlc80.mat');
S(1).c2=fullfile(v25,'v25_c2_dlc80.mat');
S(1).p =fullfile(v26,'v26_a_dlc80.mat');
S(2).id='dlc100'; S(2).title='DLC100-\mu0.85'; S(2).man=1; S(2).mu=0.85;
S(2).opt=struct('Ts',.1,'Np',10,'Nc',5);
S(2).c1=fullfile(v25,'v25_c1_dlc100.mat');
S(2).c2=fullfile(v25,'v25_c2_dlc100.mat');
S(2).p =fullfile(v26,'v26_a_dlc100.mat');
S(3).id='fh170'; S(3).title='FishHook80-c170 (CarSim \mu=0.80)'; S(3).man=4; S(3).mu=0.90;
S(3).opt=struct('Ts',.05,'Np',12,'Nc',6);
S(3).c1=fullfile(v25,'v25_c1_fh80.mat');
S(3).c2=fullfile(v25,'v25_c2_fh80.mat');
S(3).p =fullfile(v26,'v26_a_fh80.mat');
v27 = fullfile(res,'v27_dlc120_mu085');
S(4).id='dlc120'; S(4).title='DLC120-\mu0.85'; S(4).man=1; S(4).mu=0.85;
S(4).opt=struct('Ts',.1,'Np',10,'Nc',5);
S(4).c1=fullfile(v27,'dlc120_c1.mat');
S(4).c2=fullfile(v27,'dlc120_c2s.mat');
S(4).p =fullfile(v27,'dlc120_prop.mat');
end

function s=spec(S,name,mat)
s=struct('id',[S.id '-' name],'label',[S.title ' ' name],'man',S.man, ...
    'mu',S.mu,'Ts',S.opt.Ts,'Np',S.opt.Np,'Nc',S.opt.Nc, ...
    'core',true,'v17_mat',mat);
end

% -------------------------------------------------------------------------
function cfg = style_cfg()
cfg.name={'C1 (Fixed-MPC)','C2-Static (Zeng-2025)','Proposed (Smooth TTI)'};
cfg.col={[0.28 0.28 0.28],[0.90 0.45 0.05],[0.635 0.078 0.184]};
cfg.ls={'-','-','-'};        % placeholders; exact ls below
cfg.ls={'-','-.','-'};       % fig legend uses explicit handles
cfg.lw=[1.4 1.5 1.8];
cfg.font='Times New Roman';
end

function h=draw(ax,t,y,cfg,j)
ls={'--','-.','-'};
h=plot(ax,t,y,'Color',cfg.col{j},'LineStyle',ls{j},'LineWidth',cfg.lw(j));
end

function ax=fmt(ax,cfg)
set(ax,'FontName',cfg.font,'FontSize',8.2,'LineWidth',.7,'Box','on', ...
    'GridLineStyle','--','GridColor',[.65 .65 .65],'GridAlpha',.22, ...
    'XGrid','on','YGrid','on','TickDir','out');
try, ax.Toolbar.Visible='off'; catch, end
end

function add_top_legend(f,cfg)
ax=axes(f,'Position',[0.28 0.860 0.44 0.050]); axis(ax,'off'); hold(ax,'on');
h=gobjects(1,3); ls={'--','-.','-'};
for j=1:3
    h(j)=plot(ax,[0 1],[0 0],'Color',cfg.col{j},'LineStyle',ls{j}, ...
        'LineWidth',cfg.lw(j));
end
legend(ax,h,cfg.name,'Orientation','horizontal','Location','north', ...
    'Box','off','FontName',cfg.font,'FontSize',8.0);
end

% -------------------------------------------------------------------------
function plot_dlc(S,cfg,out)
f=figure('Units','inches','Position',[.4 .4 7.2 4.2],'Color','w');
add_fig_title(f,S.title,cfg);
add_line_legend(f,cfg,true);

[x1,y1]=read_xy(S.c1); [x2,y2]=read_xy(S.c2); [xp,yp]=read_xy(S.p);
[xr,yr]=dlc_ref();

ax=panel_ax(f,1,1); hold(ax,'on');
plot(ax,xr,yr,'k--','LineWidth',1.0);
draw(ax,x1,y1,cfg,1); draw(ax,x2,y2,cfg,2); draw(ax,xp,yp,cfg,3);
fmt(ax,cfg); xlabel(ax,'X [m]'); ylabel(ax,'Y [m]');
title(ax,'(a) Path','FontWeight','normal');
xlim(ax,[0 200]); ylim(ax,[-2.4 4.8]);

ax=panel_ax(f,1,2); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(1,:),cfg,1);
draw(ax,S.C2.t,S.C2.D(1,:),cfg,2);
draw(ax,S.P.t ,S.P.D(1,:) ,cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'e_y [m]');
title(ax,'(b) Lateral error','FontWeight','normal');
text(ax,.04,.05,sprintf('max / RMS [m]\nC1  %.2f / %.2f\nC2  %.2f / %.2f\nProp  %.2f / %.2f', ...
    S.mC1.eymax,S.mC1.eyrms,S.mC2.eymax,S.mC2.eyrms,S.mP.eymax,S.mP.eyrms), ...
    'Units','normalized','VerticalAlignment','bottom','FontName',cfg.font, ...
    'FontSize',6.3,'BackgroundColor','w','EdgeColor',[.65 .65 .65], ...
    'Margin',2);

ax=panel_ax(f,1,3); hold(ax,'on');
rlim=rad2deg(.85*S.mu*9.81./max(abs(S.C1.D(20,:)),1));
plot(ax,S.C1.t, rlim,'Color',[.55 .55 .55],'LineStyle',':','LineWidth',.9);
plot(ax,S.C1.t,-rlim,'Color',[.55 .55 .55],'LineStyle',':','LineWidth',.9);
draw(ax,S.C1.t,rad2deg(S.C1.D(21,:)),cfg,1);
draw(ax,S.C2.t,rad2deg(S.C2.D(21,:)),cfg,2);
draw(ax,S.P.t ,rad2deg(S.P.D(21,:)) ,cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'r [deg/s]');
title(ax,'(c) Yaw rate','FontWeight','normal');

ax=panel_ax(f,2,1); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(5,:),cfg,1);
draw(ax,S.C2.t,S.C2.D(5,:),cfg,2);
draw(ax,S.P.t ,S.P.D(5,:) ,cfg,3);
yline(ax,0,'Color',[.45 .45 .45],'LineWidth',.6);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'LTR [-]');
title(ax,'(d) LTR','FontWeight','normal');

ax=panel_ax(f,2,2); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(18,:),cfg,1);
draw(ax,S.C2.t,S.C2.D(18,:),cfg,2);
draw(ax,S.P.t ,S.P.D(18,:) ,cfg,3);
yline(ax,0,'Color',[.45 .45 .45],'LineWidth',.6);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'M_z [N\cdotm]');
title(ax,'(e) Yaw moment','FontWeight','normal');

ax=panel_ax(f,2,3); hold(ax,'on');
draw(ax,S.C1.t,zeros(size(S.C1.t)),cfg,1);
draw(ax,S.C2.t,S.etaC2,cfg,2);
draw(ax,S.P.t ,S.etaP ,cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'\eta [-]');
title(ax,'(f) Urgency','FontWeight','normal');
ylim(ax,[-.03 1.05]); yticks(ax,0:.2:1);
text(ax,.03,.04,'C1: \eta = 0','Units','normalized', ...
    'FontName',cfg.font,'FontSize',6.2,'Color',cfg.col{1}, ...
    'BackgroundColor','w','Margin',1);

export_all(f,out,S.id);
end

% -------------------------------------------------------------------------
function plot_fh(S,cfg,out)
f=figure('Units','inches','Position',[.4 .4 7.2 4.2],'Color','w');
add_fig_title(f,[S.title ', controller \mu=0.90'],cfg);
add_line_legend(f,cfg,false);

ax=panel_ax(f,1,1); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(5,:),cfg,1);
draw(ax,S.C2.t,S.C2.D(5,:),cfg,2);
draw(ax,S.P.t ,S.P.D(5,:) ,cfg,3);
yline(ax,[-.8 .8],':','Color',[.45 .45 .45],'LineWidth',.9);
yline(ax,[-1 1],'-.','Color',[.15 .15 .15],'LineWidth',.9);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'LTR [-]');
title(ax,'(a) LTR','FontWeight','normal');
ylim(ax,[-1.05 1.15]);
text(ax,.97,.96,sprintf('LTR peak\nC1 %.3f\nC2 %.3f\nProp %.3f', ...
    S.mC1.ltr,S.mC2.ltr,S.mP.ltr),'Units','normalized', ...
    'HorizontalAlignment','right','VerticalAlignment','top','FontName',cfg.font, ...
    'FontSize',6.3,'BackgroundColor','w','EdgeColor',[.65 .65 .65],'Margin',2);

ax=panel_ax(f,1,2); hold(ax,'on');
draw(ax,S.C1.t,rad2deg(S.C1.D(3,:)),cfg,1);
draw(ax,S.C2.t,rad2deg(S.C2.D(3,:)),cfg,2);
draw(ax,S.P.t ,rad2deg(S.P.D(3,:)) ,cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'\phi [deg]');
title(ax,'(b) Roll angle','FontWeight','normal');
text(ax,.04,.05,sprintf('\\phi_{max}\nC1 %.3f^o\nC2 %.3f^o\nProp %.3f^o', ...
    S.mC1.phimax,S.mC2.phimax,S.mP.phimax),'Units','normalized', ...
    'VerticalAlignment','bottom','FontName',cfg.font,'FontSize',6.3, ...
    'BackgroundColor','w','EdgeColor',[.65 .65 .65],'Margin',2);

ax=panel_ax(f,1,3); hold(ax,'on');
draw(ax,S.C1.t,rad2deg(S.C1.D(21,:)),cfg,1);
draw(ax,S.C2.t,rad2deg(S.C2.D(21,:)),cfg,2);
draw(ax,S.P.t ,rad2deg(S.P.D(21,:)) ,cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'r [deg/s]');
title(ax,'(c) Yaw rate','FontWeight','normal');

ax=panel_ax(f,2,1); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(18,:),cfg,1);
draw(ax,S.C2.t,S.C2.D(18,:),cfg,2);
draw(ax,S.P.t ,S.P.D(18,:) ,cfg,3);
yline(ax,0,'Color',[.45 .45 .45],'LineWidth',.6);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'M_z [N\cdotm]');
title(ax,'(d) Yaw moment','FontWeight','normal');

ax=panel_ax(f,2,2); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(6,:),cfg,1);
draw(ax,S.C2.t,S.C2.D(6,:),cfg,2);
draw(ax,S.P.t ,S.P.D(6,:) ,cfg,3);
yline(ax,0,'Color',[.45 .45 .45],'LineWidth',.6);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'M_d [N\cdotm]');
title(ax,'(e) Roll moment','FontWeight','normal');

ax=panel_ax(f,2,3); hold(ax,'on');
draw(ax,S.C1.t,zeros(size(S.C1.t)),cfg,1);
draw(ax,S.C2.t,S.etaC2,cfg,2);
draw(ax,S.P.t ,S.etaP ,cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'\eta [-]');
title(ax,'(f) Urgency','FontWeight','normal');
ylim(ax,[-.03 1.05]); yticks(ax,0:.2:1);
text(ax,.03,.04,'C1: \eta = 0','Units','normalized', ...
    'FontName',cfg.font,'FontSize',6.2,'Color',cfg.col{1}, ...
    'BackgroundColor','w','Margin',1);

export_all(f,out,S.id);
end

% -------------------------------------------------------------------------
function ax=panel_ax(f,row,col)
xp=[.07 .385 .70]; yp=[.54 .08]; w=.235; h=.32;
ax=axes(f,'Position',[xp(col) yp(row) w h]);
end

function add_fig_title(f,txt,cfg)
annotation(f,'textbox',[0 .955 1 .038],'String',txt, ...
    'HorizontalAlignment','center','VerticalAlignment','middle', ...
    'EdgeColor','none','FontName',cfg.font,'FontSize',10, ...
    'FontWeight','bold','Interpreter','tex');
end

function add_line_legend(f,cfg,withRef)
if withRef
    labels=[{'Reference'},cfg.name]; xs=[.035 .235 .475 .715];
    styles={'--','--','-.','-'}; cols={[0 0 0],cfg.col{:}}; lws=[1.0 cfg.lw];
else
    labels=cfg.name; xs=[.14 .42 .69];
    styles={'--','-.','-'}; cols=cfg.col; lws=cfg.lw;
end
y=.918;
for j=1:numel(labels)
    annotation(f,'line',[xs(j) xs(j)+.018],[y y],'Color',cols{j}, ...
        'LineStyle',styles{j},'LineWidth',lws(j));
    annotation(f,'textbox',[xs(j)+.020 y-.017 .18 .034], ...
        'String',labels{j},'EdgeColor','none','FontName',cfg.font, ...
        'FontSize',7.0,'VerticalAlignment','middle','Interpreter','none');
end
end

function add_bar_legend(f,cfg)
y=.958; xs=[.27 .47 .67]; ls={'--','-.','-'};
labels={'C1','C2-Static','Proposed'};
for j=1:3
    annotation(f,'line',[xs(j) xs(j)+.020],[y y],'Color',cfg.col{j}, ...
        'LineStyle',ls{j},'LineWidth',cfg.lw(j));
    annotation(f,'textbox',[xs(j)+.022 y-.017 .15 .034], ...
        'String',labels{j},'EdgeColor','none','FontName',cfg.font, ...
        'FontSize',7.5,'VerticalAlignment','middle','Interpreter','none');
end
end

function plot_bars(S,cfg,out)
f=figure('Units','inches','Position',[.4 .4 7.2 3.3],'Color','w');
add_bar_legend(f,cfg);

ax=axes(f,'Position',[.075 .13 .25 .72]);
Y=[S(1).mC1.eymax S(1).mC2.eymax S(1).mP.eymax; ...
   S(1).mC1.eyrms S(1).mC2.eyrms S(1).mP.eyrms];
b=bar(ax,[1 2],Y,'grouped'); hold(ax,'on');
for j=1:3, set(b(j),'FaceColor',cfg.col{j},'EdgeColor','k','LineWidth',.4); end
fmt(ax,cfg); set(ax,'XTick',[1 2],'XTickLabel',{'max','RMS'});
ylabel(ax,'e_y [m]'); title(ax,'(a) DLC80-\mu0.40','FontWeight','normal');
ylim(ax,[0 2.0]);
annotate_bars(ax,b,Y);
red1=100*(S(1).mP.eymax-S(1).mC1.eymax)/S(1).mC1.eymax;
red2=100*(S(1).mP.eymax-S(1).mC2.eymax)/S(1).mC2.eymax;
red3=100*(S(1).mP.eyrms-S(1).mC1.eyrms)/S(1).mC1.eyrms;
red4=100*(S(1).mP.eyrms-S(1).mC2.eyrms)/S(1).mC2.eyrms;
text(ax,.55,.97,sprintf('vs C1 / C2\nmax %.1f/%.1f%%\nRMS %.1f/%.1f%%', ...
    red1,red2,red3,red4),'Units','normalized','VerticalAlignment','top', ...
    'FontName',cfg.font,'FontSize',6.2);

ax=axes(f,'Position',[.39 .13 .25 .72]);
Y=[S(2).mC1.eymax S(2).mC2.eymax S(2).mP.eymax; ...
   S(2).mC1.eyrms S(2).mC2.eyrms S(2).mP.eyrms];
b=bar(ax,[1 2],Y,'grouped'); hold(ax,'on');
for j=1:3, set(b(j),'FaceColor',cfg.col{j},'EdgeColor','k','LineWidth',.4); end
fmt(ax,cfg); set(ax,'XTick',[1 2],'XTickLabel',{'max','RMS'});
ylabel(ax,'e_y [m]'); title(ax,'(b) DLC100-\mu0.85','FontWeight','normal');
ylim(ax,[0 .85]);
annotate_bars(ax,b,Y);
red1=100*(S(2).mP.eymax-S(2).mC1.eymax)/S(2).mC1.eymax;
red2=100*(S(2).mP.eymax-S(2).mC2.eymax)/S(2).mC2.eymax;
red3=100*(S(2).mP.eyrms-S(2).mC1.eyrms)/S(2).mC1.eyrms;
red4=100*(S(2).mP.eyrms-S(2).mC2.eyrms)/S(2).mC2.eyrms;
text(ax,.55,.97,sprintf('vs C1 / C2\nmax %.1f/%.1f%%\nRMS %.1f/%.1f%%', ...
    red1,red2,red3,red4),'Units','normalized','VerticalAlignment','top', ...
    'FontName',cfg.font,'FontSize',6.2);

ax=axes(f,'Position',[.70 .48 .28 .37]); hold(ax,'on');
Y3=[S(3).mC1.ltr S(3).mC2.ltr S(3).mP.ltr];
for j=1:3
    bar(ax,j,Y3(j),'FaceColor',cfg.col{j},'EdgeColor','k','LineWidth',.4);
    text(ax,j,Y3(j)-.035*1.15,sprintf('%.3f',Y3(j)), ...
        'HorizontalAlignment','center','VerticalAlignment','top', ...
        'Color','w','FontName',cfg.font,'FontSize',6.6);
end
yline(ax,.80,'k--','LineWidth',.9);
fmt(ax,cfg); set(ax,'XTick',1:3,'XTickLabel',{'C1','C2','Prop'});
ylabel(ax,'LTR_{peak} [-]'); title(ax,'(c) FH80-c170: LTR and roll','FontWeight','normal');
ylim(ax,[0 1.15]);

ax=axes(f,'Position',[.70 .13 .28 .22]); hold(ax,'on');
Y4=[S(3).mC1.phimax S(3).mC2.phimax S(3).mP.phimax];
for j=1:3
    bar(ax,j,Y4(j),'FaceColor',cfg.col{j},'EdgeColor','k','LineWidth',.4);
    text(ax,j,Y4(j)-.035*5.8,sprintf('%.3f',Y4(j)), ...
        'HorizontalAlignment','center','VerticalAlignment','top', ...
        'Color','w','FontName',cfg.font,'FontSize',6.6);
end
yline(ax,4.55,'k--','LineWidth',.9);
fmt(ax,cfg); set(ax,'XTick',1:3,'XTickLabel',{'C1','C2','Prop'});
ylabel(ax,'\phi_{max} [deg]');
ylim(ax,[0 5.8]);

export_all(f,out,'summary_bars');
end

function annotate_bars(ax,b,Y)
for j=1:numel(b)
    x=b(j).XEndPoints; y=b(j).YEndPoints;
    for k=1:numel(x)
        text(ax,x(k),y(k)+.015*max(ylim(ax)),sprintf('%.3f',y(k)), ...
            'HorizontalAlignment','left','VerticalAlignment','middle', ...
            'Rotation',90,'FontName','Times New Roman','FontSize',5.8);
    end
end
end

function annotate_single(ax,b,Y)
x=b.XEndPoints; y=b.YEndPoints;
for k=1:numel(x)
    text(ax,x(k),y(k)+.02*max(ylim(ax)),sprintf('%.3f',y(k)), ...
        'HorizontalAlignment','center','VerticalAlignment','bottom', ...
        'FontName','Times New Roman','FontSize',7.0);
end
end

% -------------------------------------------------------------------------
function m=metrics(C)
D=C.D; t=C.t(:)'; key=[1 2 3 4 5 20 21];
fin=all(isfinite(D(key,:)),1)&(D(20,:)>0.1); last=find(fin,1,'last');
idx=1:last;
m.eymax=max(abs(D(1,idx))); m.eyrms=sqrt(mean(D(1,idx).^2));
m.ltr=max(abs(D(5,idx))); m.phimax=max(abs(rad2deg(D(3,idx))));
m.mz=mean(abs(D(18,idx))); m.dmz=sqrt(mean(diff(D(18,idx)).^2));
m.mdr=sqrt(mean((D(6,2:last)-D(7,1:last-1)).^2,'omitnan'));
end

function eta=eta_proposed(C,P,mu)
N=numel(C.t); eta=nan(N,1);
if C.case.man==4
    delta=C.on.delta(:);
else
    delta=deg2rad(C.D(19,:).')./P.vehicle.isw ...
        + P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).');
end
for i=1:N
    v=C.D(20,i);
    if ~isfinite(v)||v<=0.1, continue; end
    [~,~,~,e,~,~]=tti_eval(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i), ...
        max(v,1),delta(i),mu,C.D(6,i),P,1,0.20,1.0);
    eta(i)=e;
end
end

function eta=eta_static_v25(C,P,mu)
% v25 C2-Static envelope: max(yaw ratio, |LTR_measured|/0.80).
N=numel(C.t); eta=nan(N,1);
V=P.vehicle;
Fzr_st=V.m*V.g*V.lf/V.L;
ar_lim=.85*atan(3*mu*Fzr_st/max(abs(V.CarHat),1));
for i=1:N
    v=C.D(20,i);
    if ~isfinite(v)||v<=0.1, continue; end
    Vx=max(v,1); r=C.D(21,i); beta=C.on.beta(i);
    r_lim=.85*mu*V.g/Vx;
    ar=beta-V.lr*r/Vx;
    fz=max(C.on.Fz(:,i),0); ltrm=(fz(1)+fz(2)-fz(3)-fz(4))/max(sum(fz),1);
    rho=max([abs(ar)/max(ar_lim,1e-9),abs(r)/max(r_lim,1e-9),abs(ltrm)/0.80]);
    eta(i)=min(max((rho-.70)/.30,0),1);
end
end

% -------------------------------------------------------------------------
function [x,y]=read_xy(matfile)
vs=replace_ext(matfile,'.vs'); vb=replace_ext(matfile,'.vsb');
hdr=jsondecode(fileread(vs)); g=hdr.VsChannelGroup; ch=g.Channels;
if iscell(ch), ch=[ch{:}]; end
n=numel(ch); names=cell(n,1);
for i=1:n
    a=ch(i).NameAliases;
    if iscell(a), names{i}=a{1}; else, names{i}=a; end
end
ix=find(strcmp(names,'Xcg_TM'),1); iy=find(strcmp(names,'Ycg_TM'),1);
assert(~isempty(ix)&&~isempty(iy),'XY_CHANNEL_MISSING: %s',matfile);
fid=fopen(vb,'r','ieee-le'); assert(fid>0,'VSB_OPEN_FAIL: %s',vb);
fseek(fid,24,'bof'); a=fread(fid,inf,'float32=>double'); fclose(fid);
m=floor(numel(a)/n); M=reshape(a(1:m*n),n,m).';
x=M(:,ix).'; y=M(:,iy).';
end

function p=replace_ext(p,ext)
[d,n,~]=fileparts(p); p=fullfile(d,[n ext]);
end

function [x,y]=dlc_ref()
x=(0:0.5:200)';
y=3.556/2*(1+tanh(4/27.852*(x-80.059))) ...
 -3.556/2*(1+tanh(4/24.008*(x-132.357)));
end

function export_all(f,out,id)
exportgraphics(f,fullfile(out,['final_cmp_' id '.pdf']),'ContentType','vector');
exportgraphics(f,fullfile(out,['final_cmp_' id '.png']),'Resolution',300);
savefig(f,fullfile(out,['final_cmp_' id '.fig']));
close(f);
fprintf('FINAL_FIG %s\n',id);
end

% -------------------------------------------------------------------------
function write_summary(S,out,fn)
if nargin<3, fn='final_3ctrl_summary.md'; end
fid=fopen(fullfile(out,fn),'w');
fprintf(fid,'# Final 3-controller comparison\n\n');
fprintf(fid,'C1 = Fixed-MPC; C2 = C2-Static (Zeng-2025); Proposed = Smooth Fiala TTI (1a, tau_c=0.20 s).\n');
fprintf(fid,'FH ey is not assessed, per the figure restriction (marked as -).\n\n');
fprintf(fid,'| Case | Controller | ey max [m] | ey RMS [m] | LTR peak | phi max [deg] | Mz mean [N m] | dMz RMS [N m] | Md RMSE [N m] |\n');
fprintf(fid,'|---|---|---|---|---|---|---|---|---|\n');
for k=1:numel(S)
    names={'C1','C2-Static','Proposed'};
    m={S(k).mC1,S(k).mC2,S(k).mP};
    for j=1:3
        if S(k).man==4
            e1='-'; e2='-';
        else
            e1=sprintf('%.4f',m{j}.eymax); e2=sprintf('%.4f',m{j}.eyrms);
        end
        fprintf(fid,'| %s | %s | %s | %s | %.4f | %.3f | %.1f | %.1f | %.1f |\n', ...
            S(k).title,names{j},e1,e2,m{j}.ltr,m{j}.phimax,m{j}.mz,m{j}.dmz,m{j}.mdr);
    end
end
fclose(fid);
end
