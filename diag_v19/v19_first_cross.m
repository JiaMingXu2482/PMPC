function [tt,ii]=v19_first_cross(t,y,thr)
%V19_FIRST_CROSS  First |y|>=thr with linear interpolation.
y=abs(y(:)).'; t=t(:).'; ii=0; tt=t(end);
if y(1)>=thr, tt=t(1); ii=1; return; end
for k=2:numel(y)
    if y(k)>=thr
        y0=y(k-1); y1=y(k);
        if y1<=y0, f=0; else, f=(thr-y0)/(y1-y0); end
        tt=t(k-1)+f*(t(k)-t(k-1)); ii=k; return;
    end
end
end
