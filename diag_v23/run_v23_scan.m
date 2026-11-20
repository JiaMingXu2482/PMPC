function run_v23_scan()
%RUN_V23_SCAN  Step 19b/c: dynamic-ay scan, gate, Step 3, four figures.
root=fileparts(fileparts(mfilename('fullpath'))); out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI');
diag=fullfile(out,'v23_dynamic_ay'); if ~isfolder(fullfile(diag,'logs')), mkdir(fullfile(diag,'logs')); end
addpath(fullfile(root,'diag_v18'),'-begin'); addpath(fullfile(root,'diag_v21'),'-begin'); addpath(fullfile(root,'diag_v23'),'-begin'); addpath(fullfile(root,'pmpc_core'),'-begin');
base=v21_cases(); CSE=base;
for k=[3 4]
 q=base(k); q.id=[q.id 'mu9']; q.label=[q.label '-mu0.9']; q.mu=.90; CSE=[CSE q]; %#ok<AGROW>
end
% v12 DLC first eta>0
Cdlc=load_case_v18(base(1)); P12=pmpc_init(1,1,struct('Ts',.1,'Np',10,'Nc',5),.4); ton12=Inf;
for i=1:numel(Cdlc.t)
 if ~isfinite(Cdlc.D(20,i))||Cdlc.D(20,i)<=.1, continue; end
 [~,~,~,e]=tti_eval_v12_ref(Cdlc.on.beta(i),Cdlc.D(21,i),Cdlc.D(3,i),Cdlc.D(4,i),max(Cdlc.D(20,i),1),Cdlc.on.delta(i),0,.4,Cdlc.D(6,i),P12);
 if e>0, ton12=Cdlc.t(i); break; end
end
KA=[.80 .85 .90 .95]; KR=[.85 1.0]; LL=[.80 .75]; TT=[.40 .50]; MP={'D1','D2'};
V=struct('name',{},'ka',{},'kr',{},'L',{},'Tth',{},'map',{});
for a=1:numel(KA), for b=1:numel(KR), for c=1:numel(LL), for d=1:numel(TT), for e=1:2
 V(end+1)=struct('name',sprintf('ka%.2f-kr%.2f-L%.2f-T%.2f-%s',KA(a),KR(b),LL(c),TT(d),MP{e}),'ka',KA(a),'kr',KR(b),'L',LL(c),'Tth',TT(d),'map',MP{e}); %#ok<AGROW>
end, end, end, end, end
NV=numel(V); NC=numel(CSE); meanY=zeros(NV,NC); meanR=meanY; maxE=meanY; rollP=meanY; chC=zeros(NV,NC,3); firstW=inf(NV,NC); ton=inf(NV,NC); peakT=zeros(1,NC); nS=zeros(1,NC);
for k=1:NC
 cS=CSE(k); C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); P.M.tau_d=1e-4;
 if cS.man==4, [~,ip]=max(abs(C.D(5,:))); else, [~,ip]=max(abs(C.D(1,:))); end
 peakT(k)=C.t(ip); key=[1 2 3 4 5 20 21]; fin=all(isfinite(C.D(key,:)),1)&(C.D(20,:)>0.1); last=find(fin,1,'last');
 i0s=1:round(.05/.01):(last-round(.5/.01)); nS(k)=numel(i0s);
 for i0=i0s
  c=v23_make_c(C,P,i0); [t,ay,ar,ltr]=v23_model(c,P,.5);
  for vi=1:NV
   v=V(vi); [ty,tr,ey,er,e,ch]=v23_tti_series(t,ay,ar,ltr,c,P,v.ka,v.kr,v.L,v.Tth,v.map);
   meanY(vi,k)=meanY(vi,k)+ey; meanR(vi,k)=meanR(vi,k)+er; maxE(vi,k)=max(maxE(vi,k),e);
   rollP(vi,k)=rollP(vi,k)+double(tr<v.Tth);
   if ch==0, chC(vi,k,1)=chC(vi,k,1)+1; elseif ch==1||ch==2, chC(vi,k,2)=chC(vi,k,2)+1; else, chC(vi,k,3)=chC(vi,k,3)+1; end
   if e>0 && isinf(firstW(vi,k)), firstW(vi,k)=C.t(i0); end
   if ey>0 && isinf(ton(vi,k)), ton(vi,k)=C.t(i0); end
  end
 end
 fprintf('V23_CASE %d/%d %s n=%d\n',k,NC,cS.label,nS(k));
end
meanY=100*meanY./nS; meanR=100*meanR./nS; rollP=100*rollP./nS; lead=peakT-firstW;
lab={CSE.label}; iSLA=find(strcmp(lab,'C1-SLA65'),1); iDLC=find(strcmp(lab,'C1-DLC80-mu0.4'),1);
i17a=find(strcmp(lab,'C1-FH80-c170'),1); i17b=find(strcmp(lab,'C1-FH80-c170-mu0.9'),1);
i19a=find(strcmp(lab,'C1-FH80-c190'),1); i19b=find(strcmp(lab,'C1-FH80-c190-mu0.9'),1);
pass=zeros(NV,4);
for vi=1:NV
 pass(vi,1)=meanY(vi,iSLA)<=10&&meanR(vi,iSLA)<=10;
 pass(vi,2)=maxE(vi,iDLC)>=.70&&meanY(vi,iDLC)>=25&&(ton(vi,iDLC)-ton12)<=.15;
 pass(vi,3)=all([rollP(vi,i17a) rollP(vi,i17b)]>0)&&all([maxE(vi,i17a) maxE(vi,i17b)]>=.70)&&all([lead(vi,i17a) lead(vi,i17b)]>0);
 pass(vi,4)=all([rollP(vi,i19a) rollP(vi,i19b)]>0)&&all([maxE(vi,i19a) maxE(vi,i19b)]>=.70)&&all([lead(vi,i19a) lead(vi,i19b)]>0);
end
np=sum(pass,2); four=find(np==4);
score=min(maxE(:,[i17a i17b i19a i19b]),[],2)+0.1*meanY(:,iDLC)-0.01*(ton(:,iDLC)-ton12);
if isempty(four), [~,ord]=sort(score,'descend'); top=ord(1:min(5,NV)); else, top=four; end
fid=fopen(fullfile(diag,'logs','v23_candidate_matrix.md'),'w');
fprintf(fid,'# v23 Step 19b - dynamic-ay candidate matrix\n\nv12 DLC first eta>0: %.3f s. Mean eta columns are percentages (0-100). CH = none/ yaw / roll.\n\n',ton12);
fprintf(fid,'| Variant | Case | mean eta_yaw | mean eta_roll | max eta | roll_active%% | ch none%% | ch yaw%% | ch roll%% | dt_on DLC | lead | passes |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for vi=1:NV
 for k=1:NC
  fprintf(fid,'| %s | %s | %.2f | %.2f | %.3f | %.1f | %.1f | %.1f | %.1f | %.3f | %.3f | %d |\n',V(vi).name,CSE(k).label,meanY(vi,k),meanR(vi,k),maxE(vi,k),rollP(vi,k),100*chC(vi,k,1)/nS(k),100*chC(vi,k,2)/nS(k),100*chC(vi,k,3)/nS(k),ton(vi,iDLC)-ton12,lead(vi,k),np(vi));
 end
end
fprintf(fid,'\n## Core gate summary\n\n| Variant | SLA both<=10 | DLC max/mean/dt | FH170 both mu | FH190 both mu | passes | top |\n|---|---|---|---|---|---|---|\n');
for vi=1:NV
 fprintf(fid,'| %s | %d | %d | %d | %d | %d | %s |\n',V(vi).name,pass(vi,1),pass(vi,2),pass(vi,3),pass(vi,4),np(vi),tern(ismember(vi,top),'YES',''));
end
fclose(fid);
save(fullfile(diag,'v23_selection.mat'),'V','CSE','meanY','meanR','maxE','rollP','lead','ton','pass','top','ton12','iSLA','iDLC','i17a','i17b','i19a','i19b');
% tradeoff
f=figure('Color','w','Position',[30 30 1400 900]); sgtitle('v23 dynamic-ay candidate tradeoff');
D=ton(:,iDLC)-ton12; D(~isfinite(D))=NaN;
subplot(2,2,1); scatter(meanY(:,iDLC)/100,maxE(:,iDLC),35,D,'filled'); grid on; xlabel('mean \eta_{yaw}'); ylabel('max \eta'); title('DLC80'); yline(.7,'k:'); xline(.25,'k:'); colorbar;
subplot(2,2,2); scatter(meanY(:,iSLA)/100,meanR(:,iSLA)/100,35,np,'filled'); grid on; xlabel('mean \eta_{yaw}'); ylabel('mean \eta_{roll}'); title('SLA65'); xline(.1,'r:'); yline(.1,'r:'); colorbar;
subplot(2,2,3); scatter(maxE(:,i17a),rollP(:,i17a),35,np,'filled'); grid on; xlabel('max \eta (mu .8)'); ylabel('roll active %'); title('FH c170'); yline(0,'k:'); colorbar;
subplot(2,2,4); scatter(maxE(:,i19a),rollP(:,i19a),35,np,'filled'); grid on; xlabel('max \eta (mu .8)'); ylabel('roll active %'); title('FH c190'); yline(0,'k:'); colorbar;
savefig(f,fullfile(diag,'v23_candidate_tradeoff.fig')); exportgraphics(f,fullfile(diag,'v23_candidate_tradeoff.pdf'),'ContentType','vector'); close(f);
% Step 3
P9=pmpc_init(1,1,struct('Ts',.1,'Np',10,'Nc',5),.9); P9.M.tau_d=1e-4;
fid=fopen(fullfile(diag,'logs','v23_discriminant.md'),'w'); fprintf(fid,'# v23 Step 19c - Step 3 discriminant\n\n| Variant | TTI rad | eta rad | ch | TTI tan | eta tan | ch | dt | gate |\n|---|---|---|---|---|---|---|---|---|\n');
for vi=top(:)'
 v=V(vi); [Tr,Er,Cr]=disc(P9,v,.10); [Tt,Et,Ct]=disc(P9,v,0); g=(Tt-Tr>=.15)&&(Er>=.5)&&(Et<=.1);
 fprintf(fid,'| %s | %.4f | %.4f | %d | %.4f | %.4f | %d | %.4f | %d |\n',v.name,Tr,Er,Cr,Tt,Et,Ct,Tt-Tr,g);
end
fclose(fid);
% four figures
vi=top(1); v=V(vi);
for k=1:4
 cS=base(k); C=load_case_v18(cS); P=pmpc_init(cS.man,1,struct('Ts',cS.Ts,'Np',cS.Np,'Nc',cS.Nc),cS.mu); P.M.tau_d=1e-4;
 if cS.man==4, delta=C.on.delta(:); else, delta=deg2rad(C.D(19,:).')./P.vehicle.isw+P.vehicle.cs_fy*(C.on.Fy(1,:).'+C.on.Fy(3,:).'); end
 N=numel(C.t); TY=nan(N,1); TR=TY; EY=TY; ER=TY; ET=TY; ID=zeros(N,1); E12=nan(N,1); T12y=E12; T12r=E12;
 for i=1:N
  if ~isfinite(C.D(20,i))||C.D(20,i)<=.1, continue; end
  [~,T12y(i),T12r(i),E12(i)]=tti_eval_v12_ref(C.on.beta(i),C.D(21,i),C.D(3,i),C.D(4,i),max(C.D(20,i),1),delta(i),0,P.vehicle.mu,C.D(6,i),P);
  c=v23_make_c(C,P,i); [t,ay,ar,ltr]=v23_model(c,P,.5);
  [TY(i),TR(i),EY(i),ER(i),ET(i),ID(i)]=v23_tti_series(t,ay,ar,ltr,c,P,v.ka,v.kr,v.L,v.Tth,v.map);
 end
 f=figure('Color','w','Position',[20 20 1450 1150]); sgtitle(sprintf('%s - dynamic-ay TTI (%s)',cS.label,v.name));
 subplot(4,1,1); plot(C.t,abs(C.on.ay)/(cS.mu*P.vehicle.g),'k-',C.t,abs(C.D(21,:))./max(cS.mu*P.vehicle.g./max(C.D(20,:),1),1e-9),'b-'); grid on; ylabel('|A_y|/(\mug), |r|/(\mug/V_x)'); legend({'|A_y|/(\mug)','|r|/(\mug/V_x)'},'Location','best'); title('CarSim truth (normalized)');
 subplot(4,1,2); plot(C.t(:),TY(:),'r-',C.t(:),TR(:),'m-',C.t(:),T12y(:),'k--',C.t(:),T12r(:),'b--'); grid on; ylabel('TTI [s]'); legend({'v23 yaw','v23 roll','v12 yaw','v12 roll'},'Location','best'); title('TTI_{yaw} / TTI_{roll}');
 subplot(4,1,3); plot(C.t,EY,'r-',C.t,ER,'m-',C.t,E12,'k--'); grid on; ylabel('\eta'); legend({'v23 \eta_{yaw}','v23 \eta_{roll}','v12 \eta'},'Location','best'); title('decoupled eta');
 subplot(4,1,4); plot(C.t(:),ID(:),'k-'); ylim([-.2 4.2]); yticks(0:4); grid on; xlabel('t [s]'); ylabel('channel ID'); title('channel: 1=ay, 2=ar, 4=roll');
 savefig(f,fullfile(diag,['v23_ay_tti_' cS.id '.fig'])); exportgraphics(f,fullfile(diag,['v23_ay_tti_' cS.id '.pdf']),'ContentType','vector'); close(f); fprintf('V23_FIG %s\n',cS.id);
end
fprintf('V23_SCAN_DONE\n');
end
function [T,E,ch]=disc(P,v,delta)
c=v21_point_c(P,.08,delta,80/3.6); c=v23_fix_point(c,P); [t,ay,ar,ltr]=v23_model(c,P,1.0);
[T,~,E,~,~,ch]=v23_tti_series(t,ay,ar,ltr,c,P,v.ka,v.kr,v.L,v.Tth,v.map);
end
function s=tern(c,a,b), if c,s=a;else,s=b;end,end
