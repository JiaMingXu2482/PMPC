function v26_tau_collect()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI'); V=fullfile(out,'v26_smooth_tti'); L=fullfile(V,'logs');
taus=[.15 .20 .25]; dlc={fullfile(V,'v26_a15_dlc80.mat'),fullfile(V,'v26_a_dlc80.mat'),fullfile(V,'v26_a25_dlc80.mat')}; fh={fullfile(V,'v26_a15_fh80.mat'),fullfile(V,'v26_a_fh80.mat'),fullfile(V,'v26_a25_fh80.mat')};
E=zeros(3,6);
for i=1:3
 D=ld(dlc{i}); E(i,1)=max(abs(D(1,:))); E(i,2)=sqrt(mean(D(1,:).^2)); E(i,3)=mean(abs(D(18,:))); E(i,4)=sqrt(mean(diff(D(18,:)).^2));
 F=ld(fh{i}); E(i,5)=max(abs(F(5,:))); E(i,6)=max(abs(rad2deg(F(3,:))));
end
fid=fopen(fullfile(L,'v26_tau_sens.md'),'w'); fprintf(fid,'# v26 tau_c sensitivity (1a)\n\n| tau_c | DLC80 ey max | DLC80 ey RMS | FH LTR | FH phi | DLC80 Mz mean | DLC80 dMz RMS |\n|---|---|---|---|---|---|---|\n');
for i=1:3, fprintf(fid,'| %.2f | %.4f | %.4f | %.4f | %.3f | %.1f | %.1f |\n',taus(i),E(i,1),E(i,2),E(i,5),E(i,6),E(i,3),E(i,4)); end
ok=all(E(:,2)<=.45)&all(E(:,5)<=.78); fprintf(fid,'\n- Robustness gate (DLC80 eyRMS<=0.45, FH LTR<=0.78): **%s**\n',tern(ok,'PASS','FAIL')); fclose(fid);
f=figure('Color','w','Position',[40 40 1200 700]);
subplot(1,2,1); plot(taus,E(:,1),'o-',taus,E(:,2),'s--'); ylabel('e_y [m]'); grid on; xlabel('\tau_c [s]'); title('DLC80'); ylim([.35 1.05]); legend({'max |e_y|','RMS e_y'},'Location','best'); yline(.45,'k:','HandleVisibility','off');
subplot(1,2,2); plot(taus,E(:,5),'o-'); ylabel('LTR'); grid on; xlabel('\tau_c [s]'); title('FH c170'); ylim([.70 .80]); yline(.78,'k:','HandleVisibility','off');
savefig(f,fullfile(V,'v26_tau_sensitivity.fig')); exportgraphics(f,fullfile(V,'v26_tau_sensitivity.pdf'),'ContentType','vector'); close(f);
if ~ok, error('TAU_ROBUST_FAIL'); end
fprintf('V26_TAU_DONE\n');
end
function D=ld(f), S=load(f); D=S.D; if size(D,1)>size(D,2),D=D.';end; end
function s=tern(c,a,b), if c,s=a;else,s=b;end,end
