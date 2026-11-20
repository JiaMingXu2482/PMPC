function v23_plot_only()
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI'); diag=fullfile(out,'v23_dynamic_ay');
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'diag_v23'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
S=load(fullfile(diag,'v23_selection.mat')); v=S.V(S.top(1)); base=v21_cases();
for k=1:4
 cS=base(k); C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); P.M.tau_d=1e-4;
 if cS.man==4, delta=C.on.delta(:); else, delta=deg2rad(C.D(19,:).')./P.vehicle.isw+P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).'); end
 N=numel(C.t); TY=nan(N,1); TR=TY; EY=TY; ER=TY; ID=zeros(N,1); E12=nan(N,1); T12y=E12; T12r=E12;
 for i=1:N
  if ~isfinite(C.D(20,i))||C.D(20,i)<=.1, continue; end
  [~,T12y(i),T12r(i),E12(i)]=tti_eval_v12_ref(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(C.D(20,i),1),delta(i),0,P.vehicle.mu,C.D(6,i),P);
  c=v23_make_c(C,P,i); [t,ay,ar,ltr]=v23_model(c,P,.5);
  [TY(i),TR(i),EY(i),ER(i),~,ID(i)]=v23_tti_series(t,ay,ar,ltr,c,P,v.ka,v.kr,v.L,v.Tth,v.map);
 end
 f=figure('Color','w','Position',[20 20 1450 1150]); sgtitle(sprintf('%s - dynamic-ay TTI (%s)',cS.label,v.name));
 subplot(4,1,1); plot(C.t(:),abs(C.on.ay(:))/(cS.mu*P.vehicle.g),'k-',C.t(:),abs(C.D(21,:).')./max(cS.mu*P.vehicle.g./max(C.D(20,:).',1),1e-9),'b-'); grid on; ylabel('|A_y|/(\mug), |r|/(\mug/V_x)'); legend({'|A_y|/(\mug)','|r|/(\mug/V_x)'},'Location','best'); title('CarSim truth (normalized)');
 subplot(4,1,2); plot(C.t(:),TY(:),'r-',C.t(:),TR(:),'m-',C.t(:),T12y(:),'k--',C.t(:),T12r(:),'b--'); grid on; ylabel('TTI [s]'); legend({'v23 yaw','v23 roll','v12 yaw','v12 roll'},'Location','best'); title('TTI_{yaw} / TTI_{roll}');
 subplot(4,1,3); plot(C.t(:),EY(:),'r-',C.t(:),ER(:),'m-',C.t(:),E12(:),'k--'); grid on; ylabel('\eta'); legend({'v23 \eta_{yaw}','v23 \eta_{roll}','v12 \eta'},'Location','best'); title('decoupled eta');
 subplot(4,1,4); plot(C.t(:),ID(:),'k-'); ylim([-.2 4.2]); yticks(0:4); grid on; xlabel('t [s]'); ylabel('channel ID'); title('channel: 1=ay, 2=ar, 4=roll');
 savefig(f,fullfile(diag,['v23_ay_tti_' cS.id '.fig'])); exportgraphics(f,fullfile(diag,['v23_ay_tti_' cS.id '.pdf']),'ContentType','vector'); close(f); fprintf('V23_FIG %s\n',cS.id);
end
fprintf('V23_PLOT_DONE\n');
end
