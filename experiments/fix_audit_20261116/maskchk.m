for c={'P1_uni_hold','P2_uni_exp','R1_fh_pass'}
  f=['results/' c{1} '.mat']; if ~isfile(f), continue; end
  S=load(f); D=S.D; t=reshape(S.t,1,[]);
  k1=true(1,numel(t));            % 全程
  k2=t>=1;                        % 日志口径
  fprintf('%-13s Md峰: 全程%6.0f  t>=1s%6.0f | Mz峰: 全程%6.0f  t>=1s%6.0f\n', c{1}, ...
     max(abs(D(6,k1))), max(abs(D(6,k2))), max(abs(D(18,k1))), max(abs(D(18,k2))));
end
fprintf('\nP1->P2 全程口径: Md %+.1f%%, Mz %+.1f%%\n', ...
 100*(3231-4420)/4420, 100*(9523-8814)/8814);
