function v12_collect()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(fullfile(root,'pmpc_core'),'-begin');
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
V12=fullfile(outdir,'v12_matrix');
rows={};
rows=addrow(rows,fullfile(outdir,'s1_base_dlc80.mat'),'DLC80-mu04',80,0.40,170,'Base',1);
rows=addrow(rows,fullfile(outdir,'s5_tti_k1_dlc80.mat'),'DLC80-mu04',80,0.40,170,'TTI',1);
rows=addrow(rows,fullfile(outdir,'s1_base_fh80.mat'),'FH80-c170',80,0.90,170,'Base',4);
rows=addrow(rows,fullfile(outdir,'s5_tti_k1_fh80.mat'),'FH80-c170',80,0.90,170,'TTI',4);
rows=addrow(rows,fullfile(V12,'v12_dlc60_mu04_base.mat'),'DLC60-mu04',60,0.40,170,'Base',1);
rows=addrow(rows,fullfile(V12,'v12_dlc60_mu04_tti.mat'),'DLC60-mu04',60,0.40,170,'TTI',1);
rows=addrow(rows,fullfile(V12,'v12_dlc70_mu04_base.mat'),'DLC70-mu04',70,0.40,170,'Base',1);
rows=addrow(rows,fullfile(V12,'v12_dlc70_mu04_tti.mat'),'DLC70-mu04',70,0.40,170,'TTI',1);
rows=addrow(rows,fullfile(V12,'v12_dlc80_mu06_base.mat'),'DLC80-mu06',80,0.60,170,'Base',1);
rows=addrow(rows,fullfile(V12,'v12_dlc80_mu06_tti.mat'),'DLC80-mu06',80,0.60,170,'TTI',1);
rows=addrow(rows,fullfile(V12,'v12_dlc100_mu085_base.mat'),'DLC100-mu085',100,0.85,170,'Base',1);
rows=addrow(rows,fullfile(V12,'v12_dlc100_mu085_tti.mat'),'DLC100-mu085',100,0.85,170,'TTI',1);
rows=addrow(rows,fullfile(V12,'v12_sla65_mu085_base.mat'),'SLA65-mu085',65,0.85,170,'Base',2);
rows=addrow(rows,fullfile(V12,'v12_sla65_mu085_tti.mat'),'SLA65-mu085',65,0.85,170,'TTI',2);
rows=addrow(rows,fullfile(V12,'v12_sla80_mu085_base.mat'),'SLA80-mu085',80,0.85,170,'Base',2);
rows=addrow(rows,fullfile(V12,'v12_sla80_mu085_tti.mat'),'SLA80-mu085',80,0.85,170,'TTI',2);
rows=addrow(rows,fullfile(V12,'v12_fh80_c190_base.mat'),'FH80-c190',80,0.90,190,'Base',4);
rows=addrow(rows,fullfile(V12,'v12_fh80_c190_tti.mat'),'FH80-c190',80,0.90,190,'TTI',4);

fid=fopen(fullfile(outdir,'logs','v12_matrix_raw.md'),'w');
fprintf(fid,'| scenario | mode | ey_max | ey_rms | beta_max | r_max | LTR | phi_max | Mz_mean | Mz_max | QP%% | N_sched | N_skip | N_term |\n');
fprintf(fid,'|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for k=1:numel(rows)
    r=rows{k};
    fprintf(fid,'| %s | %s | %.4f | %.4f | %.4f | %.3f | %.4f | %.3f | %.1f | %.1f | %.1f | %d | %d | %d |\n', ...
        r.scen,r.mode,r.eymax,r.eyrms,r.beta,r.rmax,r.ltr,r.phi,r.mzmean,r.mzmax,r.qp,r.ns,r.skip,r.nterm);
end
fclose(fid);
fprintf('V12_COLLECT_DONE rows=%d\n',numel(rows));
end

function rows=addrow(rows,matfile,scen,speed,mu,cargo,mode,maneuver)
S=load(matfile); D=S.D; t=S.t(:).'; if size(D,1)>size(D,2), D=D.'; end
key=[1 2 3 4 5 20 21]; finite=all(isfinite(D(key,:)),1)&(D(20,:)>0.1);
idx=find(finite); last=idx(end); sched=finite&((1:numel(t))<=last);
ns=sum(sched); skip=sum((D(24,:)==-1)&sched); nterm=max(0,numel(t)-last);
ey=D(1,:); ltr=D(5,:); phi=D(3,:); mz=D(18,:); rr=D(21,:);
P=pmpc_init(maneuver,1,[]); V=P.vehicle;
SW=D(19,:); Vx=max(D(20,:),1);
if maneuver==4
    parfile='D:/Program Files/CarSim2019.0/CarSim2019.0_Data/Results/Run_81631180-fa65-4272-a318-93dc477b6e33/Run_all.par';
    [tt,ss]=read_steer_table(parfile);
    sw=interp1(tt,ss,min(max(t,tt(1)),tt(end)),'linear');
    delta=deg2rad(sw/V.isw);
else
    delta=deg2rad(SW/V.isw);
end
Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
beta=nan(1,numel(t));
for j=1:numel(t)
    if ~isfinite(Vx(j))||Vx(j)<=0.1, continue; end
    b=0; if j>1 && isfinite(beta(j-1)), b=beta(j-1); end
    af=b+V.lf*rr(j)/Vx(j)-delta(j); ar=b-V.lr*rr(j)/Vx(j);
    Fyf=fiala(af,abs(V.CafHat),mu,Fz_f);
    Fyr=fiala(ar,abs(V.CarHat),mu,Fz_r);
    dVy=(Fyf*cos(delta(j))+Fyr)/V.m - Vx(j)*rr(j);
    dtj=0.01; if j>1, dtj=t(j)-t(j-1); end
    beta(j)=b+dtj*dVy/Vx(j);
end
r=struct(); r.scen=scen; r.mode=mode; r.speed=speed; r.mu=mu; r.cargo=cargo;
r.eymax=max(abs(ey(sched))); r.eyrms=sqrt(mean(ey(sched).^2));
r.beta=max(abs(rad2deg(beta(sched)))); r.rmax=max(abs(rad2deg(rr(sched))));
r.ltr=max(abs(ltr(sched))); r.phi=max(abs(rad2deg(phi(sched))));
r.mzmean=mean(abs(mz(sched))); r.mzmax=max(abs(mz(sched)));
r.qp=100*mean(D(24,sched)>0); r.ns=ns; r.skip=skip; r.nterm=nterm;
rows{end+1}=r;
end

function [tt,ss]=read_steer_table(parfile)
txt=fileread(parfile); lines=regexp(txt,'\r?\n','split');
i0=find(contains(lines,'STEER_SW_TABLE'),1);
i1=i0+find(contains(lines(i0+1:end),'ENDTABLE'),1);
tab=lines(i0+1:i1-1); tt=nan(numel(tab),1); ss=nan(numel(tab),1);
for k=1:numel(tab)
    v=sscanf(strrep(tab{k},',',' '),'%f %f');
    if numel(v)==2, tt(k)=v(1); ss(k)=v(2); end
end
ok=isfinite(tt)&isfinite(ss); tt=tt(ok); ss=ss(ok);
[tt,ia]=unique(tt,'stable'); ss=ss(ia);
end

function Fy=fiala(alpha,C,mu,Fz)
a=min(max(alpha,-1.45),1.45); tt=tan(a); C=max(abs(C),1); Fz=max(Fz,1); mu=max(mu,1e-3);
tsl=3*mu*Fz/C;
if abs(tt)<tsl
    Fy=-C*tt+(C^2/(3*mu*Fz))*tt*abs(tt)-(C^3/(27*(mu*Fz)^2))*tt^3;
else
    Fy=-sign(tt)*mu*Fz;
end
end
