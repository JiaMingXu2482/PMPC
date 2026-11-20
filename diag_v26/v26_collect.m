function v26_collect()
root='D:/OneDrive - mail.scut.edu.cn/Thesis/Code/Controller/EXP_DUALRES_TTI'; out=fullfile(root,'PMPC_Results','EXP_DUALRES_TTI'); V=fullfile(out,'v26_smooth_tti'); L=fullfile(V,'logs');
S={'v26_base_dlc80','Base-DLC80';'v26_base_fh80','Base-FH80c170'; ...
'v26_v12_dlc80','v12-DLC80';'v26_v12_dlc100','v12-DLC100';'v26_v12_fh80','v12-FH80c170'; ...
'v26_a_dlc80','1a-DLC80';'v26_a_dlc100','1a-DLC100';'v26_a_fh80','1a-FH80c170'; ...
'v26_b_dlc80','1b-DLC80';'v26_b_dlc100','1b-DLC100';'v26_b_fh80','1b-FH80c170'};
fid=fopen(fullfile(L,'v26_raw_metrics.md'),'w'); fprintf(fid,'# v26 raw metrics\n\n| Case | ey max | ey RMS | LTR | phi max | Mz mean | dMz RMS | Md RMSE | QP%% | N_skip | N_term |\n|---|---|---|---|---|---|---|---|---|---|---|\n');
for k=1:size(S,1)
 A=load(fullfile(V,[S{k,1} '.mat'])); D=A.D; t=A.t(:).'; if size(D,1)>size(D,2),D=D.';end
 key=[1 2 3 4 5 20 21]; fin=all(isfinite(D(key,:)),1)&(D(20,:)>0.1); last=find(fin,1,'last'); idx=1:last;
 e=D(1,idx); eyr=sqrt(mean(e.^2)); eym=max(abs(e)); ltr=max(abs(D(5,idx))); ph=max(abs(rad2deg(D(3,idx)))); mz=mean(abs(D(18,idx))); dmz=sqrt(mean(diff(D(18,idx)).^2)); mdr=sqrt(mean((D(6,2:end)-D(7,1:end-1)).^2,'omitnan')); qp=100*mean(D(24,idx)>0); sk=sum(D(24,:)==-1&fin); nt=max(0,numel(t)-last);
 fprintf(fid,'| %s | %.4f | %.4f | %.4f | %.3f | %.1f | %.1f | %.1f | %.1f | %d | %d |\n',S{k,2},eym,eyr,ltr,ph,mz,dmz,mdr,qp,sk,nt);
end
fclose(fid);
pairs={ {'DLC80-base',fullfile(out,'s1_base_dlc80.mat'),fullfile(V,'v26_base_dlc80.mat')},{'FH170-base',fullfile(out,'s1_base_fh80.mat'),fullfile(V,'v26_base_fh80.mat')},{'DLC80-v12',fullfile(out,'s5_tti_k1_dlc80.mat'),fullfile(V,'v26_v12_dlc80.mat')} };
fid=fopen(fullfile(L,'v26_reg_check.md'),'w'); fprintf(fid,'# v26 Base and v12-clean regression\n\n| Case | shape | t same | max|dD| | verdict |\n|---|---|---|---|---|\n');
for k=1:3
 A=load(pairs{k}{2}); B=load(pairs{k}{3}); Da=A.D; Db=B.D; ta=A.t(:); tb=B.t(:); if size(Da,1)>size(Da,2),Da=Da.';end; if size(Db,1)>size(Db,2),Db=Db.';end
 same=isequal(size(Da),size(Db))&&numel(ta)==numel(tb)&&max(abs(ta-tb))<=1e-12; if same, dd=abs(Da-Db); dd(isnan(Da)&isnan(Db))=0; mx=max(dd(:)); else, mx=NaN; end
 ok=same&&mx<=1e-6; fprintf(fid,'| %s | %dx%d | %d | %.3g | %s |\n',pairs{k}{1},size(Db,1),size(Db,2),same,mx,tern(ok,'PASS','FAIL'));
end
fclose(fid); fprintf('V26_COLLECT_DONE\n');
end
function s=tern(c,a,b), if c,s=a;else,s=b;end,end
