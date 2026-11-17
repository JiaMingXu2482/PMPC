a=load('results/Q1_hold.mat'); b=load('results/Q2_uni_exp.mat');
A=a.D; B=b.D; t=reshape(a.t,1,[]); m=min(size(A,2),size(B,2)); A=A(:,1:m); B=B(:,1:m); t=t(1:m);
bad=find( (t>=1) & (abs(B(5,:))>0.80) );
fprintf('%-6s %-7s %-7s %-7s %-8s %-8s %-8s %-8s\n','t','LTR_Q1','LTR_Q2','dLTR','MdQ1','MdQ2','MzQ1','MzQ2');
for i=bad
  fprintf('%-6.2f %-7.3f %-7.3f %+7.3f %-8.0f %-8.0f %-8.0f %-8.0f\n', t(i), A(5,i), B(5,i), B(5,i)-A(5,i), A(7,i), B(7,i), A(18,i), B(18,i));
end
fprintf('\nQ2 的 LTR 峰值 %.3f, Q1 %.3f\n', max(abs(B(5,t>=1))), max(abs(A(5,t>=1))));
% 越界前 0.5 s 内 Md 命令是否已压到力界
for i=bad(1)
  w=max(1,i-50):i;
  fprintf('\nt=%.2f 前 0.5 s: Md_cmd 轨迹[min,max]=[%.0f,%.0f], 力界[%.0f,%.0f]\n', ...
    t(i), min(B(7,w)), max(B(7,w)), min(B(8,w)), max(B(9,w)));
end
