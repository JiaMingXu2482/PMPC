a=load('results/diag_fh_m3.mat'); b=load('results/diag_fh_m4.mat');
A=a.D; B=b.D; m=min(size(A,2),size(B,2)); A=A(:,1:m); B=B(:,1:m);
lbl={'1 zeta5','2 zeta6','3 phi','4 p','5 Fzdiff','6 Bd''Fd/Md','7 Mzcmd','8 Mdlo','9 Mdhi','10 Fd1','11 Fd2','12 Fd3','13 Fd4','14 Fdes1','15 Fdes2','16 Fdes3','17 Fdes4','18 Mz_cmd','19 SW','20 Vx','21 r','22 dMz','23 duMax','24 QP_ok','25 cand','26 wr','27 wl'};
fprintf('%-14s %12s %12s %12s %8s\n','量','max|m3-m4|','m3_max','m4_max','相对');
for i=1:min(27,size(A,1))
  d=max(abs(A(i,:)-B(i,:)));
  if d>1e-9
    sc=max([abs(A(i,:)),abs(B(i,:))]);
    fprintf('%-14s %12.5g %12.5g %12.5g %7.3f%%\n',lbl{i},d,max(abs(A(i,:))),max(abs(B(i,:))),100*d/max(sc,eps));
  end
end
fprintf('\nD 数组尺寸: m3 %dx%d, m4 %dx%d\n',size(a.D,1),size(a.D,2),size(b.D,1),size(b.D,2));
fprintf('QP_ok 均值 m3=%.4f m4=%.4f ; cand 均值 m3=%.4f m4=%.4f\n',mean(A(24,:)),mean(B(24,:)),mean(A(25,:)),mean(B(25,:)));
