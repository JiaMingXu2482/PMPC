function [ty,tr,ey,er,e,ch]=v23_tti_series(t,ay,ar,ltr,c,P,ka,kr,Llim,Tth,map)
%V23_TTI_SERIES  Dynamic-ay yaw channels + independent roll channel.
V=P.vehicle; t=t(:).';
aylim=ka*V.mu*V.g; arlim=kr*c.alpha_r_sl;
[tay,iay]=v21_first_cross(t,abs(ay),aylim);
[tar,iar]=v21_first_cross(t,abs(ar),arlim);
[tro,iro]=v21_first_cross(t,abs(ltr),Llim);
yaw_t=min([tay tar]); roll_t=tro;
ty=yaw_t; tr=roll_t;
u=min(max((Tth-ty)/(Tth-.10),0),1); v=min(max((Tth-tr)/(Tth-.10),0),1);
if strcmpi(map,'D2'), u=u.^2; v=v.^2; end
ey=u; er=v; e=max(ey,er);
% channel: 1=ay, 2=ar, 4=roll; yaw wins ties
if yaw_t<=roll_t
    if iay>0 && iar>0
        if tay<=tar, ch=1; else, ch=2; end
    elseif iay>0, ch=1; elseif iar>0, ch=2; else, ch=0; end
else
    ch=4;
end
end
