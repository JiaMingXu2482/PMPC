function [tti,eta,ch,tti_roll,tti_yaw]=v20_candidate(t,af,ar,r,ltr,c,P,kind,k,Tth,Tmin,eta_mode)
%V20_CANDIDATE  B1/B2/B3 channels, fixed T_min, independent roll TTI.
V=P.vehicle; t=t(:).'; af=abs(af(:)).'; ar=abs(ar(:)).'; r=abs(r(:)).'; ltr=abs(ltr(:)).';
tsf=c.tsl_f; tsr=c.tsl_r; ltr_thr=0.80;
if strcmpi(kind,'B1')
    chans={r,V.mu*V.g/max(c.v,1), ar,atan(tsr), ltr,ltr_thr};
    names=[1 1 2 2 4 4];
else
    chans={af,atan(k*tsf), ar,atan(k*tsr), ltr,ltr_thr};
    names=[3 3 2 2 4 4];
end
tt=inf; id=0; ttiy=inf;
for j=1:numel(names)/2
    [tj,ij]=v20_first_cross(t,chans{2*j-1},chans{2*j});
    if ij>0 && tj<tt, tt=tj; id=names(2*j-1); end
    if ij>0 && names(2*j-1)~=4 && tj<ttiy, ttiy=tj; end
end
if ~isfinite(tt), tt=t(end); id=0; end
if ~isfinite(ttiy), ttiy=t(end); end
[tr,ir]=v20_first_cross(t,ltr,ltr_thr); if ir==0, tr=t(end); end
tti_roll=tr;
if id==0, eta=0; else
    u=(Tth-tt)/(Tth-Tmin); u=min(max(u,0),1);
    if strcmpi(eta_mode,'quad'), u=u.^2; end
    eta=u;
end
ch=id; tti=tt; tti_yaw=ttiy;
end
