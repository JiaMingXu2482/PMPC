function v25_plot()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI'); V25=fullfile(out,'v25_secant_vs_static');
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'diag_v25'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
S=struct('id',{},'label',{},'man',{},'mu',{},'c1',{},'c2',{},'p',{},'v12',{});
S(1)=mk('dlc80','DLC80-mu0.40',1,.40,fullfile(V25,'v25_c1_dlc80.mat'),fullfile(V25,'v25_c2_dlc80.mat'),fullfile(V25,'v25_p_dlc80.mat'),fullfile(out,'s5_tti_k1_dlc80.mat'));
S(2)=mk('dlc100','DLC100-mu0.85',1,.85,fullfile(V25,'v25_c1_dlc100.mat'),fullfile(V25,'v25_c2_dlc100.mat'),fullfile(V25,'v25_p_dlc100.mat'),fullfile(out,'v12_matrix','v12_dlc100_mu085_tti.mat'));
S(3)=mk('fh170','FH80-c170 (CarSim mu=.8 / ctrl mu=.9)',4,.90,fullfile(V25,'v25_c1_fh80.mat'),fullfile(V25,'v25_c2_fh80.mat'),fullfile(V25,'v25_p_fh80.mat'),fullfile(out,'s5_tti_k1_fh80.mat'));
for k=1:3
 s=S(k); [A,tA]=ld(s.c1); [B,tB]=ld(s.c2); [C,tC]=ld(s.p); [D,tD]=ld(s.v12);
 P=pmpc_init(s.man,1,struct('Ts',.1,'Np',10,'Nc',5),s.mu); if s.man==4, P.M.Ts=.05; P.M.Np=12; P.M.Nc=6; end; P.M.tau_d=1e-4;
 [Ty,Tr,Ey,Er,Rho,ID]=online(s.p,s,P); [es,rho_s]=static_eta(s.c2,s,P); [E12]=v12eta(s.v12,s);
 f=figure('Color','w','Position',[20 20 1500 1200]); sgtitle(s.label);
 subplot(4,1,1); hold on; vals={A,B,C,D}; ts={tA,tB,tC,tD}; mv={A(18,:),B(18,:),C(18,:),D(18,:)};
 if s.man==4, for j=1:4, plot(ts{j},rad2deg(abs(vals{j}(3,:)))); end; ylabel('|\phi| [deg]'); else, for j=1:4, plot(ts{j},abs(vals{j}(1,:))); end; ylabel('|e_y| [m]'); end
 yyaxis right; for j=1:4, plot(ts{j},abs(mv{j}),':'); end; ylabel('|M_z| [N\cdotm]'); grid on; title('C1/C2-Static/Proposed/v12 performance and |Mz|'); legend({'C1','C2-Static','Proposed','v12'},'Location','best');
 subplot(4,1,2); yyaxis left; plot(1:numel(Ty),Ty,'r-',1:numel(Tr),Tr,'m-'); ylabel('TTI [s]'); grid on; title('Proposed TTI_{yaw}/TTI_{roll} and C2-Static rho0');
 yyaxis right; plot(1:numel(Rho),Rho,'b--'); ylabel('\rho_0'); legend({'P yaw','P roll','rho0'},'Location','best');
 subplot(4,1,3); plot(1:numel(Ey),Ey,'r-',1:numel(Er),Er,'m-',1:numel(es),es,'b--',1:numel(E12),E12,'k:'); grid on; ylabel('\eta'); legend({'P \eta_{TTI}','P \eta_{yaw}','C2 \eta_{static}','v12 \eta'},'Location','best'); title('eta comparison');
 subplot(4,1,4); yyaxis left; plot(1:numel(Ey),log10(P.M.R_norm(2)*10.^(-Ey)),'r-',1:numel(es),log10(P.M.R_norm(2)*10.^(-es)),'b--'); ylabel('log_{10} R_{Mz}'); grid on;
 yyaxis right; plot(1:numel(ID),ID,'r:'); ylim([-.2 4.2]); yticks(0:4); ylabel('channel ID'); xlabel('sample'); title('R_{Mz} and channel ID');
 savefig(f,fullfile(V25,['v25_cmp_' s.id '.fig'])); exportgraphics(f,fullfile(V25,['v25_cmp_' s.id '.pdf']),'ContentType','vector'); close(f); fprintf('V25_FIG %s\n',s.id);
end
end
function [Ty,Tr,Ey,Er,Rho,ID]=online(mat,s,P)
C=cs(mat,s,P); N=numel(C.t); Ty=nan(N,1); Tr=Ty; Ey=Ty; Er=Ty; Rho=Ty; ID=zeros(N,1);
for i=1:N
 if ~isfinite(C.D(20,i))||C.D(20,i)<=.1, continue; end
 c=v25_make_c(C,P,i); [T,ty,tr,e,ey,rho]=tti_eval(atan2(c.zeta(1),c.v),c.zeta(2),c.zeta(3),c.zeta(4),c.v,c.delta,P.vehicle.mu,c.zeta(7),P,c,[]);
 Ty(i)=ty; Tr(i)=tr; Ey(i)=e; Er(i)=ey; Rho(i)=rho; if ty<=tr, ID(i)=1; else, ID(i)=4; end
end
end
function [E,Rho]=static_eta(mat,s,P)
C=cs(mat,s,P); N=numel(C.t); E=nan(N,1); Rho=E;
for i=1:N
 if ~isfinite(C.D(20,i))||C.D(20,i)<=.1, continue; end
 c=v25_make_c(C,P,i); [~,~,~,~,~,rho]=tti_eval(atan2(c.zeta(1),c.v),c.zeta(2),c.zeta(3),c.zeta(4),c.v,c.delta,P.vehicle.mu,c.zeta(7),P,c,[]);
 Rho(i)=rho; E(i)=min(max((rho-.70)/.30,0),1);
end
end
function E=v12eta(mat,s)
mu=Prmu(s); P=pmpc_init(s.man,1,struct('Ts',.1,'Np',10,'Nc',5),mu); if s.man==4,P.M.Ts=.05;P.M.Np=12;P.M.Nc=6;end
C=cs(mat,s,P); N=numel(C.t); E=nan(N,1);
if s.man==4, delta=C.on.delta(:); else, delta=deg2rad(C.D(19,:).')./P.vehicle.isw+P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).'); end
for i=1:N
 if ~isfinite(C.D(20,i))||C.D(20,i)<=.1, continue; end
 [~,~,~,E(i)]=tti_eval_v12_ref(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(C.D(20,i),1),delta(i),0,mu,C.D(6,i),P);
end
end
function C=cs(mat,s,P)
C=load_case_v18(struct('id',s.id,'label',s.label,'man',s.man,'mu',P.vehicle.mu,'Ts',P.M.Ts,'Np',P.M.Np,'Nc',P.M.Nc,'core',true,'v17_mat',mat));
end
function s=mk(id,label,man,mu,c1,c2,p,v12)
s=struct('id',id,'label',label,'man',man,'mu',mu,'c1',c1,'c2',c2,'p',p,'v12',v12);
end
function [D,t]=ld(f), S=load(f); D=S.D; if size(D,1)>size(D,2),D=D.';end; t=S.t(:).'; end
function mu=Prmu(s), if strcmp(s.id,'dlc80'), mu=.40; elseif strcmp(s.id,'dlc100'), mu=.85; else, mu=.80; end; end
