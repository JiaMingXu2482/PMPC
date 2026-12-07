function lg = fullLegend(h,hs,labs,tag,loc)
%FULLLEGEND  Matched legend for the locked full panel (see newFullFig.m).
%   fs 6.2 pt, swatch 7.74 pt, borderpad 0.22, frame 0.40 pt.
if nargin < 5 || isempty(loc), loc = 'northeast'; end
if isfield(h,'half') && h.half
    fs = 6.0; tok = 8.5; row = 7.2; pad = 1.2;
else
    fs = 6.2; tok = 10.0; row = 7.3; pad = 1.4;
end
st = struct('fs',fs,'row',row,'rowS',row,'padY',pad,'padL',pad,'padR',pad+0.2, ...
            'tok',tok,'gap',2.0,'patch',3.0,'colGap',2.0,'ncols',1);
[lg,n,loc2] = compactLegend(h.f,h.ax,hs,labs,loc,st,tag,2*2.54/300,true);
lg.Units = 'centimeters'; lp = lg.Position;
fprintf('AUDIT %s legend fs=6.2 loc=%s overlap=%d box=%.2fx%.2f axes=%.2fx%.2f\n', ...
    tag,upper(loc2),n,lp(3),lp(4),h.fw,h.fh);
if n > 0
    fprintf('WARNING_OVERLAP %s count=%d\n',tag,n);
end
end
