function run_v19_grid()
%RUN_V19_GRID  Step 15b: Grid1 vs Grid2 trajectories and TTI.
root=fileparts(fileparts(mfilename('fullpath')));
out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v19_ltv_design');
if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v19'),'-begin');
addpath(fullfile(root,'pmpc_core'),'-begin');
cases=v19_cases(); V=v19_variants(); var=V(2); % A2 k=2/3 T=.4 lin
fid=fopen(fullfile(diag,'logs','v19_grid_compare.md'),'w');
fprintf(fid,'# v19 Step 15b - Grid 1 vs Grid 2\n\n');
fprintf(fid,'Grid 1: MPC `p.y` + `p.Y(:,2)*(-Mz_prev)`, piecewise-linear first crossing. Grid 2: same continuous `(A_c,B_c,D_c)`, ZOH `dt=0.02 s`, no DYC, `kap=0`.\n\n');
fprintf(fid,'Comparison at every 0.05 s start over 0.40 s. TTI uses `%s`.\n\n',var.name);
fprintf(fid,'| Case | starts | RMSE af [rad] | RMSE ar [rad] | RMSE r [rad/s] | RMSE LTR | mean |dTTI| [s] | max |dTTI| [s] | same event %% |\n|---|---|---|---|---|---|---|---|---|---|\n');
for k=1:numel(cases)
 c=cases(k); if ~c.core, continue; end
 C=load_case_v18(c); P=pmpc_init(c.man,1,struct('Ts',c.Ts,'Np',c.Np,'Nc',c.Nc)); P.M.tau_d=1e-4;
 dt=0.01; key=[1 2 3 4 5 20 21]; fin=all(isfinite(C.D(key,:)),1)&(C.D(20,:)>0.1); last=find(fin,1,'last');
 i0s=1:round(0.05/dt):(last-round(0.40/dt)-1);
 E=[]; dT=[]; same=[];
 for i0=i0s
  cc=v19_make_c(C,P,i0);
  [t1,af1,ar1,r1,l1]=v19_grid1(cc,P);
  j1=find(t1<=0.4001); t1=t1(j1); af1=af1(j1); ar1=ar1(j1); r1=r1(j1); l1=l1(j1);
  [t2,af2,ar2,r2,l2]=v19_grid2(cc,P,0.40,0.02);
  q=min(max(t2,t1(1)),t1(end));
  e=[interp1(t1,af1,q)-af2; interp1(t1,ar1,q)-ar2; ...
     interp1(t1,r1,q)-r2; interp1(t1,l1,q)-l2];
  E=[E e]; %#ok<AGROW>
  [T1,~,C1]=v19_candidate_vx(t1,af1,ar1,r1,l1,cc.v,P,var.kind,var.k,var.Tth,var.eta_mode);
  [T2,~,C2]=v19_candidate_vx(t2,af2,ar2,r2,l2,cc.v,P,var.kind,var.k,var.Tth,var.eta_mode);
  dT(end+1)=T1-T2; same(end+1)=double(C1==C2); %#ok<AGROW>
 end
 rm=sqrt(mean(E.^2,2));
 fprintf(fid,'| %s | %d | %.4g | %.4g | %.4g | %.4g | %.4g | %.4g | %.1f |\n', ...
   c.label,numel(i0s),rm(1),rm(2),rm(3),rm(4),mean(abs(dT)),max(abs(dT)),100*mean(same));
end
fprintf(fid,'\n## Verdict\n\n');
fprintf(fid,'Grid 1 is the online-efficient path; Grid 2 is the 0.02 s reference. Differences are reported rather than hidden. If the TTI difference is comparable to the 0.10-0.20 s scheduling band, Grid 1 interpolation needs a finer node or Grid 2 is required.\n');
fclose(fid); fprintf('V19_GRID_DONE\n');
end
