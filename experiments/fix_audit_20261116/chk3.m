for pr={'fh','ctau'}
  a=load(['results/' pr{1} '_nc.mat']); b=load(['results/' pr{1} '_cp.mat']);
  A=a.D; B=b.D; m=min(size(A,2),size(B,2)); A=A(:,1:m); B=B(:,1:m); t=a.t(1:m); k=t>=1;
  fprintf('\n===== %s  (t>=1s, n=%d) =====\n', pr{1}, sum(k));
  f={'ey','epsi','phi','p','LTR','Md_act','Md_cmd'};
  for i=1:7
    fprintf('%-7s |d|max=%8.4f  peak=%9.3f  rel=%5.2f%%\n', f{i}, max(abs(A(i,k)-B(i,k))), max(abs(A(i,k))), 100*max(abs(A(i,k)-B(i,k)))/max(max(abs(A(i,k))),eps));
  end
  fprintf('SW      |d|max=%8.4f  peak=%9.3f\n', max(abs(A(19,k)-B(19,k))), max(abs(A(19,k))));
  fprintf('Vx_min  %7.3f / %7.3f km/h  (delta %.3f)\n', 3.6*min(A(20,k)), 3.6*min(B(20,k)), 3.6*(min(B(20,k))-min(A(20,k))));
  fprintf('QP      %5.1f%% / %5.1f%%\n', 100*mean(A(24,k)), 100*mean(B(24,k)));
end
