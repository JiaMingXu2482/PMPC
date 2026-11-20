function [tti,eta,ch]=v19_candidate_vx(t,af,ar,r,ltr,Vx,P,kind,k,Tth,eta_mode)
%V19_CANDIDATE_VX  Pure-state TTI channels (A-1/A-2/A-3).
V=P.vehicle; mu=V.mu;
Fz_f=V.m*V.g*V.lr/V.L; Fz_r=V.m*V.g*V.lf/V.L;
tsl_f=3*mu*Fz_f/abs(V.CafHat); tsl_r=3*mu*Fz_r/abs(V.CarHat);
ltr_thr=0.80; t=t(:).'; af=abs(af(:)).'; ar=abs(ar(:)).'; r=abs(r(:)).'; ltr=abs(ltr(:)).';
if strcmpi(kind,'A1')
    chans={r,mu*V.g/max(Vx,1),ar,atan(tsl_r),ltr,ltr_thr};
    names=[1 1 2 2 4 4];
else
    ath=atan(k*tsl_f); arh=atan(k*tsl_r);
    chans={af,ath,ar,arh,ltr,ltr_thr};
    names=[3 3 2 2 4 4];
end
tt=inf; id=0; nch=numel(names)/2;
for j=1:nch
    [tj,ij]=v19_first_cross(t,chans{2*j-1},chans{2*j});
    if ij>0 && tj<tt, tt=tj; id=names(2*j-1); end
end
if ~isfinite(tt), tt=t(end); id=0; end
if id==0, eta=0; else
    u=(Tth-tt)/(Tth-0.10); u=min(max(u,0),1);
    if strcmpi(eta_mode,'quad'), u=u.^2; end
    eta=u;
end
ch=id; tti=tt;
end
