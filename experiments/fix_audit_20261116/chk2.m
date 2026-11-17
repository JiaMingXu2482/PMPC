a=load('results/ctau_nc.mat'); b=load('results/ctau_cp.mat');
A=a.D; B=b.D; m=min(size(A,2),size(B,2)); A=A(:,1:m); B=B(:,1:m); t=a.t(1:m); k=t>=1;
lbl={'ey','epsi','phi','p','LTR','Md_act','Md_cmd','Mdlo','Mdhi'};
for i=1:9
  d=max(abs(A(i,k)-B(i,k)));
  fprintf('%-8s max|d|=%.4g  peak=%.4g\n',lbl{i},d,max(abs(A(i,k))));
end
fprintf('SW     max|d|=%.4g  peak=%.4g\n', max(abs(A(19,k)-B(19,k))), max(abs(A(19,k))));
fprintf('Vx     min %.4f / %.4f m/s = %.2f / %.2f km/h\n', min(A(20,k)),min(B(20,k)),3.6*min(A(20,k)),3.6*min(B(20,k)));
fprintf('Icmd   max|d|=%.4g\n', max(abs(a.Icmd(:)-b.Icmd(:))));
fprintf('QP ok  %.3f / %.3f\n', mean(A(24,k)), mean(B(24,k)));
