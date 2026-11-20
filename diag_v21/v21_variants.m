function V=v21_variants()
V=struct('name',{},'kind',{},'k',{},'Tth',{},'Tmin',{},'eta_mode',{});
V(end+1)=mk('B1-r+ar_sl+LTR','B1',1,0.40,0.10,'lin');
for k=[2/3 1.0]
 for T=[0.20 0.30 0.40]
  if T==0.20, tm=0.05; else, tm=0.10; end
  V(end+1)=mk(sprintf('B2-k%.2f-T%.2f',k,T),'B2',k,T,tm,'lin'); %#ok<AGROW>
  V(end+1)=mk(sprintf('B3-k%.2f-T%.2f',k,T),'B2',k,T,tm,'quad'); %#ok<AGROW>
 end
end
end
function s=mk(n,k,t,th,tm,m)
s=struct('name',n,'kind',k,'k',t,'Tth',th,'Tmin',tm,'eta_mode',m);
end
