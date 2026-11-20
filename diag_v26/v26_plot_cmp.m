function v26_plot_cmp()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI'); V26=fullfile(out,'v26_smooth_tti'); V25=fullfile(out,'v25_secant_vs_static');
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
S=struct('id',{},'label',{},'man',{},'mu',{},'c1',{},'c2',{},'v12',{},'a',{},'b',{});
S(1)=mk('dlc80','DLC80-mu0.40',1,.40,fullfile(out,'s1_base_dlc80.mat'),fullfile(V25,'v25_c2_dlc80.mat'),fullfile(V26,'v26_v12_dlc80.mat'),fullfile(V26,'v26_a_dlc80.mat'),fullfile(V26,'v26_b_dlc80.mat'));
S(2)=mk('dlc100','DLC100-mu0.85',1,.85,fullfile(V25,'v25_c1_dlc100.mat'),fullfile(V25,'v25_c2_dlc100.mat'),fullfile(V26,'v26_v12_dlc100.mat'),fullfile(V26,'v26_a_dlc100.mat'),fullfile(V26,'v26_b_dlc100.mat'));
S(3)=mk('fh170','FH80-c170 (CarSim mu=.8 / ctrl mu=.9)',4,.90,fullfile(V26,'v26_base_fh80.mat'),fullfile(V25,'v25_c2_fh80.mat'),fullfile(V26,'v26_v12_fh80.mat'),fullfile(V26,'v26_a_fh80.mat'),fullfile(V26,'v26_b_fh80.mat'));
for k=1:3
 s=S(k); [A,tA]=ld(s.c1); [B,tB]=ld(s.c2); [C,tC]=ld(s.v12); [D,tD]=ld(s.a); [F,tF]=ld(s.b);
 P=pmpc_init(s.man,1,struct('Ts',.1,'Np',10,'Nc',5),s.mu); if s.man==4,P.M.Ts=.05;P.M.Np=12;P.M.Nc=6;end;P.M.tau_d=1e-4;
 [E12,R12]=eta_of(s.v12,s,P,0,.2); [E1,R1]=eta_of(s.a,s,P,1,.2); [E2,R2]=eta_of(s.b,s,P,2,.2); [Es,Rs]=static_of(s.c2,s,P);
 f=figure('Color','w','Position',[20 20 1500 1200]); sgtitle(s.label);
 subplot(4,1,1); hold on;
 if s.man==4, vals={A(5,:),B(5,:),C(5,:),D(5,:),F(5,:)}; ylab='LTR';
 else, vals={A(1,:),B(1,:),C(1,:),D(1,:),F(1,:)}; ylab='e_y [m]'; end
 ts={tA,tB,tC,tD,tF}; for j=1:5, plot(ts{j},vals{j}); end; grid on; ylabel(ylab); legend({'C1','C2-Static','v12','1a','1b'},'Location','best'); title('tracking/roll');
 subplot(4,1,2); if s.man==4, plot(tA,rad2deg(A(3,:)),tB,rad2deg(B(3,:)),tC,rad2deg(C(3,:)),tD,rad2deg(D(3,:)),tF,rad2deg(F(3,:))); ylabel('\phi [deg]'); title('roll angle'); else, plot(tA,A(21,:),tB,B(21,:),tC,C(21,:),tD,D(21,:),tF,F(21,:)); ylabel('r [rad/s]'); title('yaw rate'); end; grid on; legend({'C1','C2','v12','1a','1b'},'Location','best');
 subplot(4,1,3); plot(tA,A(18,:),tB,B(18,:),tC,C(18,:),tD,D(18,:),tF,F(18,:)); grid on; ylabel('M_z [N\cdotm]'); title('yaw moment'); legend({'C1','C2','v12','1a','1b'},'Location','best');
 subplot(4,1,4); yyaxis left; plot(1:numel(E12),E12,'k-',1:numel(E1),E1,'b-',1:numel(E2),E2,'r-',1:numel(Es),Es,'m--'); ylabel('\eta'); grid on;
 yyaxis right; plot(1:numel(E1),log10(P.M.R_norm(2)*10.^(-E1)),'b--'); hold on; plot(1:numel(E2),log10(P.M.R_norm(2)*10.^(-E2)),'r--'); ylabel('log_{10} R_{Mz}'); legend({'v12 \eta','1a \eta','1b \eta','C2 \eta_{static}','1a R','1b R'},'Location','best'); title('\eta and R_{Mz}');
 savefig(f,fullfile(V26,['v26_cmp_' s.id '.fig'])); exportgraphics(f,fullfile(V26,['v26_cmp_' s.id '.pdf']),'ContentType','vector'); close(f);
end
end
function [E,R]=eta_of(mat,s,P,sm,tau)
C=cs(mat,s,P); N=numel(C.t); E=nan(N,1); R=E;
if s.man==4, delta=C.on.delta(:); else, delta=deg2rad(C.D(19,:).')./P.vehicle.isw+P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).'); end
for i=1:N
 if ~isfinite(C.D(20,i))||C.D(20,i)<=.1, continue; end
 [~,~,~,E(i),~,~]=tti_eval(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(C.D(20,i),1),delta(i),P.vehicle.mu,C.D(6,i),P,sm,tau,1.0); R(i)=P.M.R_norm(2)*10.^(-E(i));
end
end
function [E,R]=static_of(mat,s,P)
C=cs(mat,s,P); N=numel(C.t); E=nan(N,1); R=E;
if s.man==4, delta=C.on.delta(:); else, delta=deg2rad(C.D(19,:).')./P.vehicle.isw+P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).'); end
for i=1:N
 if ~isfinite(C.D(20,i))||C.D(20,i)<=.1, continue; end
 [~,~,~,~,~,rho]=tti_eval(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(C.D(20,i),1),delta(i),P.vehicle.mu,C.D(6,i),P,0,.2,1.0); E(i)=min(max((rho-.7)/.3,0),1); R(i)=P.M.R_norm(2)*10.^(-E(i));
end
end
function C=cs(mat,s,P)
C=load_case_v18(struct('id',s.id,'label',s.label,'man',s.man,'mu',P.vehicle.mu,'Ts',P.M.Ts,'Np',P.M.Np,'Nc',P.M.Nc,'core',true,'v17_mat',mat));
end
function s=mk(id,label,man,mu,c1,c2,v12,a,b)
s=struct('id',id,'label',label,'man',man,'mu',mu,'c1',c1,'c2',c2,'v12',v12,'a',a,'b',b);
end
function [D,t]=ld(f), S=load(f); D=S.D; if size(D,1)>size(D,2),D=D.';end; t=S.t(:).'; end
