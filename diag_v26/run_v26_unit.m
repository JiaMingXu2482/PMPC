function run_v26_unit()
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI'); diag=fullfile(out,'v26_smooth_tti');
if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
cases=v21_cases(); d=zeros(1,4); ns=0;
for k=[1 8 3]
 cS=cases(k); C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); P.M.tau_d=1e-4;
 if cS.man==4, delta=C.on.delta(:); else, delta=deg2rad(C.D(19,:).')./P.vehicle.isw+P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).'); end
 key=[1 2 3 4 5 20 21]; fin=all(isfinite(C.D(key,:)),1)&(C.D(20,:)>0.1); idx=find(fin); idx=idx(1:2:end);
 for i=idx
  [T,Ty,Tr,E]=tti_eval(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(C.D(20,i),1),delta(i),P.vehicle.mu,C.D(6,i),P,0,.20,1.0);
  [T0,Ty0,Tr0,E0]=tti_eval_v12_ref(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(C.D(20,i),1),delta(i),0,P.vehicle.mu,C.D(6,i),P);
  d=max(d,[abs(T-T0),abs(Ty-Ty0),abs(Tr-Tr0),abs(E-E0)]); ns=ns+1;
 end
end
fprintf('V26_EQ n=%d maxd=[%g %g %g %g]\n',ns,d(1),d(2),d(3),d(4));
assert(all(d==0),'V12_EQ_FAIL');
% Step3
P9=pmpc_init(1,1,struct('Ts',.1,'Np',10,'Nc',5),.9); P9.M.tau_d=1e-4;
[T12r,T12yr,T12rr,E12r]=step3(P9,.10); [T12t,T12yt,T12rt,E12t]=step3(P9,0);
[T1r,T1yr,T1rr,E1r]=step3s(P9,.10,1); [T1t,T1yt,T1rt,E1t]=step3s(P9,0,1);
[T2r,T2yr,T2rr,E2r]=step3s(P9,.10,2); [T2t,T2yt,T2rt,E2t]=step3s(P9,0,2);
[~,~,~,Er,~,rho_r]=tti_eval(atan(tan(.08)),0,0,0,80/3.6,.10,.9,0,P9,0,.2,1.0);
[~,~,~,Et,rho_t]=tti_eval(atan(tan(.08)),0,0,0,80/3.6,0,.9,0,P9,0,.2,1.0);
esr=min(max((rho_r-.7)/.3,0),1); est=min(max((rho_t-.7)/.3,0),1);
g1=(T1t-T1r>=.15)&&(E1r>=.5)&&(E1t<=.01); g2=(T2t-T2r>=.15)&&(E2r>=.5)&&(E2t<=.01);
% continuity over delta
dg=linspace(-.12,.12,121); T1=zeros(size(dg)); T2=T1;
for i=1:numel(dg), [T1(i),~,~,~]=tti_eval(.08,0,0,0,80/3.6,dg(i),.9,0,P9,1,.2,1.0); [T2(i),~,~,~]=tti_eval(.08,0,0,0,80/3.6,dg(i),.9,0,P9,2,.2,1.0); end
q1=sum(abs(T1*100-round(T1*100))>1e-6); q2=sum(abs(T2*100-round(T2*100))>1e-6);
fid=fopen(fullfile(diag,'logs','v26_unit_step3.md'),'w');
fprintf(fid,'# v26 Step 22a - equivalence, Step 3, continuity\n\n- v12 equivalence: %d samples, max|dTTI|=%.3g, max|dTTI_yaw|=%.3g, max|dTTI_roll|=%.3g, max|deta|=%.3g\n',ns,d(1),d(2),d(3),d(4));
fprintf(fid,'\n| Case | TTI | eta |\n|---|---|---|\n| v12 radial | %.4f | %.4f |\n| v12 tangential | %.4f | %.4f |\n| 1a radial | %.4f | %.4f |\n| 1a tangential | %.4f | %.4f |\n| 1b radial | %.4f | %.4f |\n| 1b tangential | %.4f | %.4f |\n',T12r,E12r,T12t,E12t,T1r,E1r,T1t,E1t,T2r,E2r,T2t,E2t);
fprintf(fid,'\n- 1a gate: %s (dt=%.4f, eta_rad=%.4f, eta_tan=%.3g)\n- 1b gate: %s (dt=%.4f, eta_rad=%.4f, eta_tan=%.3g)\n- C2-Static delta eta: %.3g\n- Smooth non-grid TTI samples: 1a=%d, 1b=%d\n',tern(g1,'PASS','FAIL'),T1t-T1r,E1r,E1t,tern(g2,'PASS','FAIL'),T2t-T2r,E2r,E2t,abs(esr-est),q1,q2);
fclose(fid);
f=figure('Color','w','Position',[60 60 1300 750]); sgtitle('v26 smoothing kernels and Step 3');
subplot(1,2,1); tau=.2; tt=linspace(0,1,500); plot(tt,min(max((.4-tt)/.3,0),1),'k-',tt,exp(-.5*(tt/tau).^2),'b-',tt,exp(-(tt/tau).^2),'r-'); grid on; xlabel('TTI [s]'); ylabel('\eta'); legend({'v12 linear','1a standard','1b compact'},'Location','best'); title('smoothing maps');
subplot(1,2,2); plot(rad2deg(dg),T1,'b-',rad2deg(dg),T2,'r-'); grid on; xlabel('\delta [deg]'); ylabel('TTI [s]'); legend({'1a','1b'},'Location','best'); title('TTI vs held steering');
savefig(f,fullfile(diag,'v26_smooth_kernel_and_step3.fig')); exportgraphics(f,fullfile(diag,'v26_smooth_kernel_and_step3.pdf'),'ContentType','vector'); close(f);
assert(g1&&g2&&q1>0&&q2>0&&abs(esr-est)==0,'STEP3_OR_CONT_FAIL');
% benchmark
N=10000; tic; for i=1:N, tti_eval(.03,0,0,0,80/3.6,.03,.9,0,P9,1,.2,1.0); end; us=toc/N*1e6;
fprintf('V26_BENCH us=%.1f\n',us); assert(us<1000,'BENCH_FAIL');
fprintf('V26_UNIT_PASS\n');
end
function [T,Ty,Tr,E]=step3(P,d)
[T,Ty,Tr,E]=tti_eval(atan(tan(.08)),0,0,0,80/3.6,d,.9,0,P,0,.2,1.0);
end
function [T,Ty,Tr,E]=step3s(P,d,s)
[T,Ty,Tr,E]=tti_eval(atan(tan(.08)),0,0,0,80/3.6,d,.9,0,P,s,.2,1.0);
end
function s=tern(c,a,b), if c,s=a;else,s=b;end,end
