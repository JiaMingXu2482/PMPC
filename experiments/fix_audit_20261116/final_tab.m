function final_tab(pr,label)
a=load(['results/' pr '_nc.mat']); b=load(['results/' pr '_cp.mat']);
A=a.D;B=b.D;m=min(size(A,2),size(B,2));A=A(:,1:m);B=B(:,1:m);t=a.t(1:m);k=t>=1;
pk=@(X,i)max(abs(X(i,k))); rm=@(X,i)sqrt(mean(X(i,k).^2));
ex=@(X) sum(diff(t(k))).*(0);  % 占位
fprintf('\n### %s (t>=1s, n=%d)\n',label,sum(k));
fprintf('%-16s %12s %12s %12s\n','指标','noComp','Comp','差值');
fprintf('%-16s %12.4f %12.4f %+12.4f\n','|LTR|峰值',pk(A,5),pk(B,5),pk(B,5)-pk(A,5));
fprintf('%-16s %12.4f %12.4f %+12.4f\n','ey峰值 m',pk(A,1),pk(B,1),pk(B,1)-pk(A,1));
fprintf('%-16s %12.4f %12.4f %+12.4f\n','ey RMS m',rm(A,1),rm(B,1),rm(B,1)-rm(A,1));
fprintf('%-16s %12.4f %12.4f %+12.4f\n','roll峰值 deg',max(abs(rad2deg(A(3,k)))),max(abs(rad2deg(B(3,k)))),max(abs(rad2deg(B(3,k))))-max(abs(rad2deg(A(3,k)))));
fprintf('%-16s %12.2f %12.2f %+12.2f\n','Mz_cmd峰值',pk(A,18),pk(B,18),pk(B,18)-pk(A,18));
fprintf('%-16s %12.2f %12.2f %+12.2f\n','Md_act峰值',pk(A,6),pk(B,6),pk(B,6)-pk(A,6));
fprintf('%-16s %12.2f %12.2f %+12.2f\n','Md_cmd峰值',pk(A,7),pk(B,7),pk(B,7)-pk(A,7));
fprintf('%-16s %12.3f %12.3f %+12.3f\n','Vx_min km/h',3.6*min(A(20,k)),3.6*min(B(20,k)),3.6*(min(B(20,k))-min(A(20,k))));
fprintf('%-16s %12.1f %12.1f %+12.1f\n','QP成功%%',100*mean(A(24,k)),100*mean(B(24,k)),0);
fprintf('%-16s %12.1f %12.1f %+12.1f\n','SW峰值 deg',pk(A,19),pk(B,19),pk(B,19)-pk(A,19));
end
