a=load('results/pair_sla80_nc.mat'); b=load('results/pair_sla80_cp.mat');
A=a.D; B=b.D; m=min(size(A,2),size(B,2)); A=A(:,1:m); B=B(:,1:m);
t=a.t(1:m); k=t>=1;
fprintf('n=%d (t>=1s: %d)\n',m,sum(k));
rows={'LTR峰值','LTR>0.8时长s','ey_max','ey_rms','roll_max_deg','SW_max','Mz_max','Md_max','QP_ok%%','Vx_min'};
ltr=@(X) max(abs(X(6,:)));
for i=1:numel(rows)
  switch i
    case 1, va=ltr(A); vb=ltr(B);
    case 2, va=sum(abs(A(6,k))>0.8)*0.01; vb=sum(abs(B(6,k))>0.8)*0.01;
    case 3, va=max(abs(A(5,k))); vb=max(abs(B(5,k)));
    case 4, va=sqrt(mean(A(5,k).^2)); vb=sqrt(mean(B(5,k).^2));
    case 5, va=max(abs(rad2deg(A(3,k)))); vb=max(abs(rad2deg(B(3,k))));
    case 6, va=max(abs(A(19,k))); vb=max(abs(B(19,k)));
    case 7, va=max(abs(A(7,k))); vb=max(abs(B(7,k)));
    case 8, va=max(abs(A(6,k))); vb=max(abs(B(6,k)));
    case 9, va=100*mean(A(24,k)); vb=100*mean(B(24,k));
    case 10, va=min(A(20,k)); vb=min(B(20,k));
  end
  fprintf('%-14s %9.4f %9.4f  %+7.2f%%\n',rows{i},va,vb,100*(vb-va)/max(abs(va),eps));
end
