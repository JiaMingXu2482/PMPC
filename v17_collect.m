function v17_collect()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI';
addpath(fullfile(root,'pmpc_core'),'-begin');
outdir=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
V=fullfile(outdir,'v17_coupled');
specs={ ...
 'v17_tti_dlc60','TTI-DLC60',1,0.40,60,170; ...
 'v17_tti_dlc70','TTI-DLC70',1,0.40,70,170; ...
 'v17_tti_dlc80','TTI-DLC80mu04',1,0.40,80,170; ...
 'v17_tti_dlc80mu06','TTI-DLC80mu06',1,0.60,80,170; ...
 'v17_tti_dlc100','TTI-DLC100',1,0.85,100,170; ...
 'v17_tti_sla65','TTI-SLA65',2,0.85,65,170; ...
 'v17_tti_sla80','TTI-SLA80',2,0.85,80,170; ...
 'v17_tti_fh80','TTI-FH80c170',4,NaN,80,170; ...
 'v17_tti_fh80c190','TTI-FH80c190',4,NaN,80,190; ...
 'v17_c6fix_dlc60','C6fix-DLC60',1,0.40,60,170; ...
 'v17_c6fix_dlc70','C6fix-DLC70',1,0.40,70,170; ...
 'v17_c6fix_dlc80','C6fix-DLC80mu04',1,0.40,80,170; ...
 'v17_c6fix_dlc80mu06','C6fix-DLC80mu06',1,0.60,80,170; ...
 'v17_c6fix_dlc100','C6fix-DLC100',1,0.85,100,170; ...
 'v17_c6fix_sla65','C6fix-SLA65',2,0.85,65,170; ...
 'v17_c6fix_sla80','C6fix-SLA80',2,0.85,80,170; ...
 'v17_c6fix_fh80','C6fix-FH80c170',4,NaN,80,170; ...
 'v17_c6fix_fh80c190','C6fix-FH80c190',4,NaN,80,190; ...
 'v17_c1_fh80_c190','C1-FH80c190',4,NaN,80,190; ...
 'v17_reg_base_dlc80','C1-BaseDLC80',1,0.40,80,170; ...
 'v17_reg_base_fh80','C1-BaseFH80c170',4,NaN,80,170};
rows=cell(1,size(specs,1));
for k=1:size(specs,1)
    rows{k}=one_case(fullfile(V,[specs{k,1} '.mat']),specs{k,2},specs{k,3},specs{k,4},specs{k,5},specs{k,6});
end
fid=fopen(fullfile(outdir,'logs','v17_matrix_raw.md'),'w');
fprintf(fid,'| case | ey_max | ey_rms | beta_max | r_max | LTR | phi_max | Mz_mean | Mz_max | Md_RMSE | QP%% | N_sched | N_skip | N_term |\n');
fprintf(fid,'|---|---|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for k=1:numel(rows)
    r=rows{k};
    fprintf(fid,'| %s | %.4f | %.4f | %.4f | %.3f | %.4f | %.3f | %.1f | %.1f | %.1f | %.1f | %d | %d | %d |\n', ...
        r.name,r.eymax,r.eyrms,r.beta,r.rmax,r.ltr,r.phi,r.mzmean,r.mzmax,r.mdrmse,r.qp,r.ns,r.skip,r.nterm);
end
fclose(fid);
pairs={ {'DLC80',fullfile(outdir,'s1_base_dlc80.mat'),fullfile(V,'v17_reg_base_dlc80.mat')}, ...
        {'FH80', fullfile(outdir,'s1_base_fh80.mat'), fullfile(V,'v17_reg_base_fh80.mat')} };
fid=fopen(fullfile(outdir,'logs','v17_reg_check.md'),'w');
fprintf(fid,'# v17 Base regression\n\n');
fprintf(fid,'| Case | s1 shape | v17 shape | t identical | max|dD| | verdict |\n|---|---|---|---|---|---|\n');
for k=1:2
    A=load(pairs{k}{2}); B=load(pairs{k}{3}); Da=A.D; Db=B.D; ta=A.t(:); tb=B.t(:);
    if size(Da,1)>size(Da,2), Da=Da.'; end
    if size(Db,1)>size(Db,2), Db=Db.'; end
    same=isequal(size(Da),size(Db)) && numel(ta)==numel(tb) && max(abs(ta-tb))<=1e-12;
    if same, dd=abs(Da-Db); dd(isnan(Da)&isnan(Db))=0; mx=max(dd(:)); else, mx=NaN; end
    ok=same && mx<=1e-6; if ok, st='PASS'; else, st='FAIL'; end
    fprintf(fid,'| %s | %dx%d | %dx%d | %d | %.3g | %s |\n',pairs{k}{1},size(Da,1),size(Da,2),size(Db,1),size(Db,2),same,mx,st);
end
fclose(fid);
fprintf('V17_COLLECT_DONE rows=%d\n',numel(rows));
end

function r=one_case(f,label,man,mu,speed,cargo)
S=load(f); D=S.D; t=S.t(:).'; if size(D,1)>size(D,2), D=D.'; end
key=[1 2 3 4 5 20 21]; finite=all(isfinite(D(key,:)),1)&(D(20,:)>0.1);
idx=find(finite); last=idx(end); sched=finite&((1:numel(t))<=last);
P=pmpc_init(man,1,[]); V=P.vehicle;
SW=D(19,:); Vx=max(D(20,:),1);
if man==4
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
    af=b+V.lf*D(21,j)/Vx(j)-delta(j); ar=b-V.lr*D(21,j)/Vx(j);
    Fyf=fiala(af,abs(V.CafHat),mu,Fz_f); Fyr=fiala(ar,abs(V.CarHat),mu,Fz_r);
    dVy=(Fyf*cos(delta(j))+Fyr)/V.m - Vx(j)*D(21,j);
    dtj=0.01; if j>1, dtj=t(j)-t(j-1); end
    beta(j)=b+dtj*dVy/Vx(j);
end
ok=sched(2:end)&sched(1:end-1);
mdact=D(6,2:end); mdcmd=D(7,1:end-1); ok=ok&isfinite(mdact)&isfinite(mdcmd);
r=struct(); r.name=label; r.man=man; r.cargo=cargo;
r.eymax=max(abs(D(1,sched))); r.eyrms=sqrt(mean(D(1,sched).^2));
r.beta=max(abs(rad2deg(beta(sched)))); r.rmax=max(abs(rad2deg(D(21,sched))));
r.ltr=max(abs(D(5,sched))); r.phi=max(abs(rad2deg(D(3,sched))));
r.mzmean=mean(abs(D(18,sched))); r.mzmax=max(abs(D(18,sched)));
r.mdrmse=sqrt(mean((mdact(ok)-mdcmd(ok)).^2));
r.qp=100*mean(D(24,sched)>0); r.ns=sum(sched);
r.skip=sum((D(24,:)==-1)&sched); r.nterm=max(0,numel(t)-last);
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
