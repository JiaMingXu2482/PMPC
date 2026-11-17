a=load('results/Q1_hold.mat'); b=load('results/Q2_uni_exp.mat');
A=a.D; B=b.D; t=reshape(a.t,1,[]); m=min(size(A,2),size(B,2)); A=A(:,1:m); B=B(:,1:m); t=t(1:m);
k = t>=1;
bad = k & (abs(B(5,:))>0.80);
fprintf('Q2 越界帧数 %d / %d (%.1f%%), 时间 %s\n', sum(bad), sum(k), 100*sum(bad)/sum(k), mat2str(t(bad),3));
if any(bad)
  i=find(bad,1,'first'); j=find(bad,1,'last');
  fprintf('\n越界窗口 t=%.2f..%.2f\n', t(i), t(j));
  fprintf('%-10s %10s %10s\n','量','Q1','Q2');
  nm={'ey','epsi','phi','p','LTR','Md_act','Md_cmd','Mdlo','Mdhi'};
  for r=1:9
    fprintf('%-10s %10.3f %10.3f\n', nm{r}, mean(A(r,i:j)), mean(B(r,i:j)));
  end
  fprintf('%-10s %10.1f %10.1f\n','Mz', mean(A(18,i:j)), mean(B(18,i:j)));
end
% 全局：Md 命令相对力界的位置
for nm={'Q1','Q2'}; end
fprintf('\n贴下界时间占比: Q1 %.1f%%, Q2 %.1f%%\n', ...
  100*mean( (A(7,k)-A(8,k))./max(A(9,k)-A(8,k),eps) < 0.05 ), ...
  100*mean( (B(7,k)-B(8,k))./max(B(9,k)-B(8,k),eps) < 0.05 ));
