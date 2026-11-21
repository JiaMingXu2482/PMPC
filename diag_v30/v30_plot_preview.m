function v30_plot_preview()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v30_docking_road');
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
cfg=style_cfg();
S(1)=mk_case(out,'dock100','Dock100-\mu0.85 \rightarrow 0.50 @ X=120 m',100,.85,.50);
S(2)=mk_case(out,'dock90' ,'Dock90-\mu0.85 \rightarrow 0.40 @ X=120 m' ,90 ,.85,.40);
for k=1:2
    S(k).C1=load_case_v18(spec(S(k),'C1',S(k).c1));
    S(k).C2=load_case_v18(spec(S(k),'C2',S(k).c2));
    S(k).P =load_case_v18(spec(S(k),'Prop',S(k).p));
    P0=pmpc_init(1,1,[],S(k).mu1);
    S(k).etaC2=eta_static(S(k).C2,P0,S(k).mu1,S(k).mu2,S(k).xsplit);
    S(k).etaP =eta_prop(S(k).P ,P0,S(k).mu1,S(k).mu2,S(k).xsplit);
    plot_one(S(k),cfg,out);
end
fprintf('V30_PREVIEW_DONE\n');
end

function S=mk_case(out,id,title,speed,mu1,mu2)
S=struct('id',id,'title',title,'speed',speed,'mu1',mu1,'mu2',mu2,'xsplit',120, ...
 'c1',fullfile(out,['v30_' id '_c1.mat']), ...
 'c2',fullfile(out,['v30_' id '_c2.mat']), ...
 'p' ,fullfile(out,['v30_' id '_prop.mat']));
end
function s=spec(S,name,mat)
s=struct('id',[S.id '-' name],'label',[S.title ' ' name],'man',1,'mu',S.mu1, ...
 'Ts',.1,'Np',10,'Nc',5,'core',true,'v17_mat',mat);
end

function cfg=style_cfg()
cfg.name={'C1 (Fixed-MPC)','C2-Static (Zeng-2025)','Proposed (Smooth TTI)'};
cfg.col={[.28 .28 .28],[.90 .45 .05],[.635 .078 .184]};
cfg.lw=[1.4 1.5 1.8]; cfg.font='Times New Roman';
end
function h=draw(ax,t,y,cfg,j)
ls={'--','-.','-'};
h=plot(ax,t,y,'Color',cfg.col{j},'LineStyle',ls{j},'LineWidth',cfg.lw(j));
end
function ax=fmt(ax,cfg)
set(ax,'FontName',cfg.font,'FontSize',8.2,'LineWidth',.7,'Box','on', ...
 'GridLineStyle','--','GridColor',[.65 .65 .65],'GridAlpha',.22,'XGrid','on','YGrid','on','TickDir','out');
try, ax.Toolbar.Visible='off'; catch, end
end
function ax=panel_ax(f,row,col)
xp=[.07 .385 .70]; yp=[.54 .08]; w=.235; h=.32;
ax=axes(f,'Position',[xp(col) yp(row) w h]);
end
function add_title(f,txt,cfg)
annotation(f,'textbox',[0 .955 1 .038],'String',txt,'HorizontalAlignment','center', ...
 'VerticalAlignment','middle','EdgeColor','none','FontName',cfg.font, ...
 'FontSize',10,'FontWeight','bold','Interpreter','tex');
end
function add_legend(f,cfg)
labels=[{'Reference'},cfg.name]; xs=[.035 .235 .475 .715];
styles={'--','--','-.','-'}; cols={[0 0 0],cfg.col{:}}; lws=[1.0 cfg.lw]; y=.918;
for j=1:numel(labels)
 annotation(f,'line',[xs(j) xs(j)+.018],[y y],'Color',cols{j},'LineStyle',styles{j},'LineWidth',lws(j));
 annotation(f,'textbox',[xs(j)+.020 y-.017 .18 .034],'String',labels{j},'EdgeColor','none', ...
  'FontName',cfg.font,'FontSize',7.0,'VerticalAlignment','middle','Interpreter','none');
end
end

function plot_one(S,cfg,out)
f=figure('Units','inches','Position',[.4 .4 7.2 4.2],'Color','w');
add_title(f,S.title,cfg); add_legend(f,cfg);
[x1,y1]=read_xy(S.c1); [x2,y2]=read_xy(S.c2); [xp,yp]=read_xy(S.p);
[xr,yr]=dlc_ref();
X=read_x(S.C1);
tsp=split_time(S.C1.t,X,S.xsplit);

ax=panel_ax(f,1,1); hold(ax,'on');
plot(ax,xr,yr,'k--','LineWidth',1.0);
draw(ax,x1,y1,cfg,1); draw(ax,x2,y2,cfg,2); draw(ax,xp,yp,cfg,3);
xline(ax,S.xsplit,'k--','LineWidth',.9);
text(ax,S.xsplit+3,4.55,sprintf('\\mu %.2f\\rightarrow%.2f',S.mu1,S.mu2), ...
 'FontName',cfg.font,'FontSize',6.6,'BackgroundColor','w','Margin',1);
fmt(ax,cfg); xlabel(ax,'X [m]'); ylabel(ax,'Y [m]'); title(ax,'(a) Path','FontWeight','normal');
xlim(ax,[0 200]); ylim(ax,[-2.4 4.8]);

ax=panel_ax(f,1,2); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(1,:),cfg,1); draw(ax,S.C2.t,S.C2.D(1,:),cfg,2); draw(ax,S.P.t,S.P.D(1,:),cfg,3);
split_line(ax,tsp,S,cfg); fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'e_y [m]');
title(ax,'(b) Lateral error','FontWeight','normal');

ax=panel_ax(f,1,3); hold(ax,'on');
draw(ax,S.C1.t,rad2deg(S.C1.D(21,:)),cfg,1); draw(ax,S.C2.t,rad2deg(S.C2.D(21,:)),cfg,2); draw(ax,S.P.t,rad2deg(S.P.D(21,:)),cfg,3);
split_line(ax,tsp,S,cfg); fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'r [deg/s]');
title(ax,'(c) Yaw rate','FontWeight','normal');

ax=panel_ax(f,2,1); hold(ax,'on');
draw(ax,S.C1.t,rad2deg(S.C1.on.beta),cfg,1); draw(ax,S.C2.t,rad2deg(S.C2.on.beta),cfg,2); draw(ax,S.P.t,rad2deg(S.P.on.beta),cfg,3);
split_line(ax,tsp,S,cfg); fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'\beta [deg]');
title(ax,'(d) Sideslip','FontWeight','normal');

ax=panel_ax(f,2,2); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(18,:),cfg,1); draw(ax,S.C2.t,S.C2.D(18,:),cfg,2); draw(ax,S.P.t,S.P.D(18,:),cfg,3);
split_line(ax,tsp,S,cfg); yline(ax,0,'Color',[.45 .45 .45],'LineWidth',.6);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'M_z [N\cdotm]');
title(ax,'(e) Yaw moment','FontWeight','normal');

ax=panel_ax(f,2,3); hold(ax,'on');
draw(ax,S.C1.t,zeros(size(S.C1.t)),cfg,1); draw(ax,S.C2.t,S.etaC2,cfg,2); draw(ax,S.P.t,S.etaP,cfg,3);
split_line(ax,tsp,S,cfg); fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'\eta [-]');
title(ax,'(f) Urgency','FontWeight','normal'); ylim(ax,[-.03 1.05]); yticks(ax,0:.2:1);
text(ax,.03,.04,'C1: \eta = 0','Units','normalized','FontName',cfg.font,'FontSize',6.2, ...
 'Color',cfg.col{1},'BackgroundColor','w','Margin',1);

exportgraphics(f,fullfile(out,['v30_' S.id '_preview.pdf']),'ContentType','vector');
exportgraphics(f,fullfile(out,['v30_' S.id '_preview.png']),'Resolution',300);
savefig(f,fullfile(out,['v30_' S.id '_preview.fig'])); close(f);
fprintf('V30_PREVIEW %s\n',S.id);
end
function split_line(ax,tsp,S,cfg)
xline(ax,tsp,'k--','LineWidth',.9);
end

function eta=eta_prop(C,P,mu1,mu2,xsplit)
N=numel(C.t); eta=nan(N,1); X=read_x(C);
delta=deg2rad(C.D(19,:).')./P.vehicle.isw + P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).');
for i=1:N
 v=C.D(20,i); if ~isfinite(v)||v<=0.1, continue; end
 mu=mu1; if X(i)>=xsplit, mu=mu2; end
 [~,~,~,e]=tti_eval(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(v,1), ...
  delta(i),mu,C.D(6,i),P,1,.20,1.0);
 eta(i)=e;
end
end
function eta=eta_static(C,P,mu1,mu2,xsplit)
N=numel(C.t); eta=nan(N,1); X=read_x(C); V=P.vehicle;
Fzr=V.m*V.g*V.lf/V.L;
for i=1:N
 v=C.D(20,i); if ~isfinite(v)||v<=0.1, continue; end
 mu=mu1; if X(i)>=xsplit, mu=mu2; end
 Vx=max(v,1); r=C.D(21,i); beta=C.on.beta(i);
 ar=beta-V.lr*r/Vx; rlim=.85*mu*V.g/Vx;
 arlim=.85*atan(3*mu*Fzr/max(abs(V.CarHat),1));
 fz=max(C.on.Fz(:,i),0); ltrm=(fz(1)+fz(2)-fz(3)-fz(4))/max(sum(fz),1);
 rho=max([abs(ar)/max(arlim,1e-9),abs(r)/max(rlim,1e-9),abs(ltrm)/.80]);
 eta(i)=min(max((rho-.70)/.30,0),1);
end
end

function [x,y]=read_xy(matfile)
vs=replace_ext(matfile,'.vs'); vb=replace_ext(matfile,'.vsb');
hdr=jsondecode(fileread(vs)); ch=hdr.VsChannelGroup.Channels; if iscell(ch),ch=[ch{:}];end
names=cell(numel(ch),1); for i=1:numel(ch), a=ch(i).NameAliases; if iscell(a),names{i}=a{1};else,names{i}=a;end,end
ix=find(strcmp(names,'Xcg_TM'),1); iy=find(strcmp(names,'Ycg_TM'),1);
fid=fopen(vb,'r','ieee-le'); fseek(fid,24,'bof'); a=fread(fid,inf,'float32=>double'); fclose(fid);
m=floor(numel(a)/numel(ch)); M=reshape(a(1:m*numel(ch)),numel(ch),m).';
x=M(:,ix).'; y=M(:,iy).';
end
function X=read_x(C)
C2=load_x(C.mat_file); X=interp1(C2.t,C2.x,C.t,'linear');
end
function S=load_x(matfile)
vs=replace_ext(matfile,'.vs'); vb=replace_ext(matfile,'.vsb');
hdr=jsondecode(fileread(vs)); ch=hdr.VsChannelGroup.Channels; if iscell(ch),ch=[ch{:}];end
names=cell(numel(ch),1); for i=1:numel(ch), a=ch(i).NameAliases; if iscell(a),names{i}=a{1};else,names{i}=a;end,end
ix=find(strcmp(names,'Xcg_TM'),1); it=find(strcmp(names,'T_Record'),1);
fid=fopen(vb,'r','ieee-le'); fseek(fid,24,'bof'); a=fread(fid,inf,'float32=>double'); fclose(fid);
m=floor(numel(a)/numel(ch)); M=reshape(a(1:m*numel(ch)),numel(ch),m).';
S.t=M(:,it).'; S.x=M(:,ix).';
end
function ts=split_time(t,X,xs)
i=find(X>=xs,1); if isempty(i)||i==1, ts=t(1); else, ts=interp1(X(i-1:i),t(i-1:i),xs); end
end
function p=replace_ext(p,ext)
[d,n,~]=fileparts(p); p=fullfile(d,[n ext]);
end
function [x,y]=dlc_ref()
x=(0:0.5:200)';
y=3.556/2*(1+tanh(4/27.852*(x-80.059)))-3.556/2*(1+tanh(4/24.008*(x-132.357)));
end
