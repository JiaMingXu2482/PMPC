function run_wet_dlc_probe(plotonly)
%RUN_WET_DLC_PROBE  Six serial uniform-wet DLC100 runs + metrics/figures.
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','v31_wet_dlc_probe');
logs=fullfile(out,'logs');
if ~isfolder(logs), mkdir(logs); end
if nargin<1, plotonly=false; end
addpath(fullfile(root,'diag_v18'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');

C=cases(out);
back=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI','logs','carsim_par_s0_backup', ...
    'CED_JT','Run_4d669775-9558-4a06-a4ef-d6a3994def34','Run_all.par');
target='D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_4d669775-9558-4a06-a4ef-d6a3994def34/Run_all.par';
if ~plotonly
    for k=1:numel(C)
        copyfile(back,target,'f'); fprintf('V31_PAR_BEFORE %s\n',C(k).name);
        run_one(C(k),root,out);
        copyfile(back,target,'f'); fprintf('V31_PAR_AFTER %s\n',C(k).name);
    end
end
C=collect_all(C,out,logs);
G(1)=group(C,1,2,3); G(2)=group(C,4,5,6);
cfg=style_cfg();
for k=1:2
    plot_one(G(k),cfg,out);
end
write_summary(C,out,logs);
fprintf('V31_ALL_DONE\n');
end

function G=group(C,a,b,c)
G=struct('mu',C(a).mu,'C1',C(a).C1,'C2',C(b).C2,'P',C(c).P);
end

function C=cases(out)
C(1)=mk('v31_dlc100_mu055_c1'  ,.55,'c1'  ,out);
C(2)=mk('v31_dlc100_mu055_c2'  ,.55,'c2s' ,out);
C(3)=mk('v31_dlc100_mu055_prop',.55,'prop',out);
C(4)=mk('v31_dlc100_mu060_c1'  ,.60,'c1'  ,out);
C(5)=mk('v31_dlc100_mu060_c2'  ,.60,'c2s' ,out);
C(6)=mk('v31_dlc100_mu060_prop',.60,'prop',out);
end
function c=mk(name,mu,kind,out)
c=struct('name',name,'mu',mu,'kind',kind,'mat',fullfile(out,[name '.mat']));
end

function run_one(c,root,out)
opts=struct('outdir',out,'prefix',c.name,'stopTime',15,'tti_on',false, ...
    'Q_norm',[0;0;10;0;50;20;0],'R_norm',[100;200;.1], ...
    'slack_w',2000*ones(4,1),'Wb',10,'tau_d',1e-4, ...
    'mu',c.mu);   % pmpc_init DLC defaults: preview_L=0.03, preview_alpha=1
switch lower(c.kind)
    case 'c1'
        ctrl=1;
    case 'c2s'
        ctrl=1; opts.tti_on=true; opts.tti_static=true; opts.kappa=1;
    case 'prop'
        ctrl=1; opts.tti_on=true; opts.tti_static=false; opts.kappa=1;
        opts.tti_smooth=1; opts.tti_tau=.20;
    otherwise
        error('kind');
end
fprintf('V31_CASE_START %s mu=%.2f kind=%s\n',c.name,c.mu,c.kind);
run_dlc(ctrl,100,opts);
fprintf('V31_CASE_DONE %s\n',c.name);
end

function C=collect_all(C,out,logs)
for k=1:numel(C)
    A=load(C(k).mat); D=A.D; t=A.t(:);
    if size(D,1)>size(D,2), D=D.'; end
    C(k).D=D; C(k).t=t;
    V=read_vsb(C(k).mat);
    C(k).V=V;
    C(k).C1=load_case_v18(spec(C(k),'C1',C(k).mat));
    C(k).C2=load_case_v18(spec(C(k),'C2',C(k).mat));
    C(k).P =load_case_v18(spec(C(k),'Prop',C(k).mat));
    C(k).m=metrics(C(k));
    errY=max(abs(V.muY-C(k).mu)); errX=max(abs(V.muX-C(k).mu));
    assert(errY<1e-3 && errX<1e-3, 'V31_MU_TRUTH_FAIL %s',C(k).name);
    assert(C(k).m.qp==100 && C(k).m.skip==0 && C(k).m.nterm==0, ...
        'V31_QUALITY_FAIL %s qp=%g skip=%d nterm=%d',C(k).name,C(k).m.qp,C(k).m.skip,C(k).m.nterm);
    fprintf('V31_METRICS %s done muY=%.3f muX=%.3f\n',C(k).name,mean(V.muY),mean(V.muX));
end
fid=fopen(fullfile(logs,'v31_raw_metrics.md'),'w');
fprintf(fid,'# v31 uniform-wet DLC100 raw metrics\n\n');
fprintf(fid,'| Case | mu | ey max | ey RMS | epsi max | r max | beta max | LTR peak | phi max | Mz mean | dMz RMS | Md RMSE | QP%% | N_skip | N_term | t_end |\n');
fprintf(fid,'|---|---:|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for k=1:numel(C)
    m=C(k).m;
    fprintf(fid,'| %s | %.2f | %.4f | %.4f | %.3f | %.2f | %.2f | %.4f | %.3f | %.1f | %.1f | %.1f | %.1f | %d | %d | %.2f |\n', ...
        C(k).name,C(k).mu,m.eymax,m.eyrms,m.epsimax,m.rmax,m.bmax,m.ltr,m.phimax,m.mz,m.dmz,m.mdr,m.qp,m.skip,m.nterm,m.tend);
end
fclose(fid);
% percent-change table
fid=fopen(fullfile(logs,'v31_percent_change.md'),'w');
fprintf(fid,'# v31 Controller C relative changes\n\nNegative is an improvement. Each block compares C with A and B at the same mu.\n\n');
fprintf(fid,'| mu | Ref | dEy max | dEy RMS | dLTR | dPhi | dMz | ddMz | dMd |\n|---|---|---:|---:|---:|---:|---:|---:|---:|\n');
for mu=[.55 .60]
    i=find([C.mu]==mu);
    A=C(i(1)).m; B=C(i(2)).m; P=C(i(3)).m;
    for j=1:2
        if j==1, R=A; tag='A'; else, R=B; tag='B'; end
        fprintf(fid,'| %.2f | %s | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% |\n', ...
            mu,tag,pc(P.eymax,R.eymax),pc(P.eyrms,R.eyrms),pc(P.ltr,R.ltr),pc(P.phimax,R.phimax), ...
            pc(P.mz,R.mz),pc(P.dmz,R.dmz),pc(P.mdr,R.mdr));
    end
end
fclose(fid);
end

function s=spec(C,name,mat)
s=struct('id',[C.name '-' name],'label',[C.name ' ' name],'man',1,'mu',C.mu, ...
    'Ts',.1,'Np',10,'Nc',5,'core',true,'v17_mat',mat);
end
function p=pc(a,b), p=100*(a-b)/b; end

function m=metrics(C)
D=C.D; t=C.t; V=C.V;
key=[1 2 3 4 5 20 21]; fin=all(isfinite(D(key,:)),1)&(D(20,:)>0.1);
last=find(fin,1,'last'); idx=1:last;
beta=interp1(V.t,V.beta,t,'linear');
m.eymax=max(abs(D(1,idx))); m.eyrms=sqrt(mean(D(1,idx).^2));
m.epsimax=max(abs(rad2deg(D(2,idx)))); m.rmax=max(abs(rad2deg(D(21,idx))));
m.bmax=max(abs(beta(idx))); m.ltr=max(abs(D(5,idx)));
m.phimax=max(abs(rad2deg(D(3,idx)))); m.mz=mean(abs(D(18,idx)));
m.dmz=sqrt(mean(diff(D(18,idx)).^2));
m.mdr=sqrt(mean((D(6,2:last)-D(7,1:last-1)).^2,'omitnan'));
m.qp=100*mean(D(24,idx)>0); m.skip=sum(D(24,:)==-1&fin); m.nterm=numel(t)-last; m.tend=t(last);
end

function V=read_vsb(matfile)
vs=replace_ext(matfile,'.vs'); vb=replace_ext(matfile,'.vsb');
hdr=jsondecode(fileread(vs)); ch=hdr.VsChannelGroup.Channels; if iscell(ch),ch=[ch{:}];end
names=cell(numel(ch),1); for i=1:numel(ch), a=ch(i).NameAliases; if iscell(a),names{i}=a{1};else,names{i}=a;end,end
idx=@(n) find(strcmp(names,n),1);
fid=fopen(vb,'r','ieee-le'); fseek(fid,24,'bof'); a=fread(fid,inf,'float32=>double'); fclose(fid);
m=floor(numel(a)/numel(ch)); M=reshape(a(1:m*numel(ch)),numel(ch),m).';
V.t=M(:,idx('T_Record')); V.X=M(:,idx('Xcg_TM')); V.beta=M(:,idx('Beta'));
V.muY=M(:,idx('MuY_L1')); V.muX=M(:,idx('MuX_L1'));
end
function [x,y]=read_xy(matfile)
V=read_vsb(matfile); x=V.X.'; y=get_y(matfile).';
end
function y=get_y(matfile)
vs=replace_ext(matfile,'.vs'); vb=replace_ext(matfile,'.vsb');
hdr=jsondecode(fileread(vs)); ch=hdr.VsChannelGroup.Channels; if iscell(ch),ch=[ch{:}];end
names=cell(numel(ch),1); for i=1:numel(ch), a=ch(i).NameAliases; if iscell(a),names{i}=a{1};else,names{i}=a;end,end
ix=find(strcmp(names,'Ycg_TM'),1);
fid=fopen(vb,'r','ieee-le'); fseek(fid,24,'bof'); a=fread(fid,inf,'float32=>double'); fclose(fid);
m=floor(numel(a)/numel(ch)); M=reshape(a(1:m*numel(ch)),numel(ch),m).';
y=M(:,ix);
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
mu=S.mu; P0=pmpc_init(1,1,[],mu);
etaC2=eta_static(S.C2,P0,mu); etaP=eta_prop(S.P,P0,mu);
[x1,y1]=read_xy(S.C1.mat_file); [x2,y2]=read_xy(S.C2.mat_file); [xp,yp]=read_xy(S.P.mat_file);
[xr,yr]=dlc_ref();
tag=sprintf('DLC100-\\mu%.2f',mu);
f=figure('Units','inches','Position',[.4 .4 7.2 4.2],'Color','w');
add_title(f,tag,cfg); add_legend(f,cfg);
ax=panel_ax(f,1,1); hold(ax,'on');
plot(ax,xr,yr,'k--','LineWidth',1.0);
draw(ax,x1,y1,cfg,1); draw(ax,x2,y2,cfg,2); draw(ax,xp,yp,cfg,3);
fmt(ax,cfg); xlabel(ax,'X [m]'); ylabel(ax,'Y [m]'); title(ax,'(a) Path','FontWeight','normal');
xlim(ax,[0 200]); ylim(ax,[-2.4 4.8]);
ax=panel_ax(f,1,2); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(1,:),cfg,1); draw(ax,S.C2.t,S.C2.D(1,:),cfg,2); draw(ax,S.P.t,S.P.D(1,:),cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'e_y [m]'); title(ax,'(b) Lateral error','FontWeight','normal');
ax=panel_ax(f,1,3); hold(ax,'on');
draw(ax,S.C1.t,rad2deg(S.C1.D(21,:)),cfg,1); draw(ax,S.C2.t,rad2deg(S.C2.D(21,:)),cfg,2); draw(ax,S.P.t,rad2deg(S.P.D(21,:)),cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'r [deg/s]'); title(ax,'(c) Yaw rate','FontWeight','normal');
ax=panel_ax(f,2,1); hold(ax,'on');
draw(ax,S.C1.t,rad2deg(S.C1.on.beta),cfg,1); draw(ax,S.C2.t,rad2deg(S.C2.on.beta),cfg,2); draw(ax,S.P.t,rad2deg(S.P.on.beta),cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'\beta [deg]'); title(ax,'(d) Sideslip','FontWeight','normal');
ax=panel_ax(f,2,2); hold(ax,'on');
draw(ax,S.C1.t,S.C1.D(18,:),cfg,1); draw(ax,S.C2.t,S.C2.D(18,:),cfg,2); draw(ax,S.P.t,S.P.D(18,:),cfg,3);
yline(ax,0,'Color',[.45 .45 .45],'LineWidth',.6);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'M_z [N\cdotm]'); title(ax,'(e) Yaw moment','FontWeight','normal');
ax=panel_ax(f,2,3); hold(ax,'on');
draw(ax,S.C1.t,zeros(size(S.C1.t)),cfg,1); draw(ax,S.C2.t,etaC2,cfg,2); draw(ax,S.P.t,etaP,cfg,3);
fmt(ax,cfg); xlabel(ax,'Time [s]'); ylabel(ax,'\eta [-]'); title(ax,'(f) Urgency','FontWeight','normal');
ylim(ax,[-.03 1.05]); yticks(ax,0:.2:1);
text(ax,.03,.04,'C1: \eta = 0','Units','normalized','FontName',cfg.font,'FontSize',6.2, ...
 'Color',cfg.col{1},'BackgroundColor','w','Margin',1);
exportgraphics(f,fullfile(out,sprintf('v31_dlc100_mu%03d_preview.pdf',round(mu*100))),'ContentType','vector');
exportgraphics(f,fullfile(out,sprintf('v31_dlc100_mu%03d_preview.png',round(mu*100))),'Resolution',300);
savefig(f,fullfile(out,sprintf('v31_dlc100_mu%03d_preview.fig',round(mu*100)))); close(f);
end

function eta=eta_prop(C,P,mu)
N=numel(C.t); eta=nan(N,1);
delta=deg2rad(C.D(19,:).')./P.vehicle.isw + P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).');
for i=1:N
 v=C.D(20,i); if ~isfinite(v)||v<=0.1, continue; end
 [~,~,~,e]=tti_eval(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(v,1), ...
  delta(i),mu,C.D(6,i),P,1,.20,1.0);
 eta(i)=e;
end
end
function eta=eta_static(C,P,mu)
N=numel(C.t); eta=nan(N,1); V=P.vehicle; Fzr=V.m*V.g*V.lf/V.L;
for i=1:N
 v=C.D(20,i); if ~isfinite(v)||v<=0.1, continue; end
 Vx=max(v,1); r=C.D(21,i); beta=C.on.beta(i);
 ar=beta-V.lr*r/Vx; rlim=.85*mu*V.g/Vx;
 arlim=.85*atan(3*mu*Fzr/max(abs(V.CarHat),1));
 fz=max(C.on.Fz(:,i),0); ltrm=(fz(1)+fz(2)-fz(3)-fz(4))/max(sum(fz),1);
 rho=max([abs(ar)/max(arlim,1e-9),abs(r)/max(rlim,1e-9),abs(ltrm)/.80]);
 eta(i)=min(max((rho-.70)/.30,0),1);
end
end

function write_summary(C,out,logs)
g55=gate(C,0.55); g60=gate(C,0.60);
go=g55.ok || g60.ok;
fid=fopen(fullfile(out,'SUMMARY_V31_WET_PROBE.md'),'w');
fprintf(fid,'# SUMMARY_V31_WET_PROBE — uniform wet DLC100 probe\n\n');
fprintf(fid,'Date: 2026-11-21. Branch `exp/v31-wet-dlc-probe`. Six strictly serial runs, uniform mu only.\n\n');
fprintf(fid,'## Verdict\n\n');
if go
 fprintf(fid,'**GO.** At least one wet condition satisfies the replacement gate. ');
 if g55.ok, fprintf(fid,'Dock mu=0.55 passes'); end
 if g55.ok && g60.ok, fprintf(fid,'; '); elseif g55.ok, fprintf(fid,'.'); end
 if g60.ok, fprintf(fid,'Dock mu=0.60 passes.'); end
 fprintf(fid,'\n\n');
else
 fprintf(fid,'**NO-GO.** Neither mu=0.55 nor mu=0.60 satisfies all replacement conditions; retain DLC100-mu0.85.\n\n');
end
fprintf(fid,'Gate: C ey max and ey RMS at least 10%% below both A and B; C ey max<=1.20 m; C LTR<=0.70.\n\n');
fprintf(fid,'| Condition | C vs A ey max | C vs B ey max | C vs A ey RMS | C vs B ey RMS | C ey max | C LTR | gate |\n');
fprintf(fid,'|---|---:|---:|---:|---:|---:|---:|---|\n');
for g=[g55 g60]
 fprintf(fid,'| mu=%.2f | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% | %.4f | %.4f | %s |\n', ...
  g.mu,g.dmaxA,g.dmaxB,g.drmsA,g.drmsB,g.P.eymax,g.P.ltr,tern(g.ok,'PASS','FAIL'));
end
fprintf(fid,'\n## Full metrics\n\n');
fprintf(fid,'| Case | mu | ey max | ey RMS | epsi max | r max | beta max | LTR peak | phi max | Mz mean | dMz RMS | Md RMSE | QP%% | N_skip | N_term |\n');
fprintf(fid,'|---|---:|---|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for k=1:numel(C)
 m=C(k).m;
 fprintf(fid,'| %s | %.2f | %.4f | %.4f | %.3f | %.2f | %.2f | %.4f | %.3f | %.1f | %.1f | %.1f | %.1f | %d | %d |\n', ...
  C(k).name,C(k).mu,m.eymax,m.eyrms,m.epsimax,m.rmax,m.bmax,m.ltr,m.phimax,m.mz,m.dmz,m.mdr,m.qp,m.skip,m.nterm);
end
fprintf(fid,'\nAll runs: QP=100%%, N_skip=0, N_term=0. Actual CarSim MuY_L1/MuX_L1 plateau equals the requested mu within 1e-3.\n\n');
fprintf(fid,'## Relative changes of C\n\n');
fprintf(fid,'| mu | Ref | dEy max | dEy RMS | dLTR | dPhi | dMz | ddMz | dMd |\n|---|---|---:|---:|---:|---:|---:|---:|---:|\n');
for mu=[.55 .60]
 i=find([C.mu]==mu); A=C(i(1)).m; B=C(i(2)).m; P=C(i(3)).m;
 for j=1:2
  if j==1, R=A; tag='A'; else, R=B; tag='B'; end
  fprintf(fid,'| %.2f | %s | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% | %+.1f%% |\n', ...
   mu,tag,100*(P.eymax-R.eymax)/R.eymax,100*(P.eyrms-R.eyrms)/R.eyrms, ...
   100*(P.ltr-R.ltr)/R.ltr,100*(P.phimax-R.phimax)/R.phimax, ...
   100*(P.mz-R.mz)/R.mz,100*(P.dmz-R.dmz)/R.dmz,100*(P.mdr-R.mdr)/R.mdr);
 end
end
fprintf(fid,'\n## Files\n\n- `v31_dlc100_mu055_preview.pdf/.fig/.png`\n- `v31_dlc100_mu060_preview.pdf/.fig/.png`\n- `logs/v31_raw_metrics.md`, `logs/v31_percent_change.md`\n');
fclose(fid);
end
function g=gate(C,mu)
i=find([C.mu]==mu); A=C(i(1)).m; B=C(i(2)).m; P=C(i(3)).m;
g.mu=mu; g.P=P;
g.dmaxA=100*(P.eymax-A.eymax)/A.eymax; g.dmaxB=100*(P.eymax-B.eymax)/B.eymax;
g.drmsA=100*(P.eyrms-A.eyrms)/A.eyrms; g.drmsB=100*(P.eyrms-B.eyrms)/B.eyrms;
g.ok=(g.dmaxA<=-10)&&(g.dmaxB<=-10)&&(g.drmsA<=-10)&&(g.drmsB<=-10)&&(P.eymax<=1.20)&&(P.ltr<=.70);
end
function s=tern(c,a,b), if c,s=a;else,s=b;end, end
function p=replace_ext(p,ext)
[d,n,~]=fileparts(p); p=fullfile(d,[n ext]);
end
function [x,y]=dlc_ref()
x=(0:0.5:200)';
y=3.556/2*(1+tanh(4/27.852*(x-80.059)))-3.556/2*(1+tanh(4/24.008*(x-132.357)));
end
