function V=v19_variants()
%V19_VARIANTS  A-1, A-2 grid, A-3 smooth-eta variants.
V=struct('name',{},'kind',{},'k',{},'Tth',{},'eta_mode',{});
V(end+1)=mk('A1-r+ar_sl+LTR','A1',1,0.40,'lin');
for k=[2/3 1.0]
  for T=[0.20 0.30 0.40]
    V(end+1)=mk(sprintf('A2-k%.2f-T%.2f',k,T),'A2',k,T,'lin'); %#ok<AGROW>
  end
end
for k=[2/3 1.0]
  for T=[0.20 0.30 0.40]
    V(end+1)=mk(sprintf('A3lin-k%.2f-T%.2f',k,T),'A2',k,T,'lin'); %#ok<AGROW>
    V(end+1)=mk(sprintf('A3quad-k%.2f-T%.2f',k,T),'A2',k,T,'quad'); %#ok<AGROW>
  end
end
end
function s=mk(n,k,t,th,m)
s=struct('name',n,'kind',k,'k',t,'Tth',th,'eta_mode',m);
end
