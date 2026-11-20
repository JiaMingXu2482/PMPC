function tsl=v23_tsl_no_xf(T,Fz_ax)
%V23_TSL_NO_XF  Fiala tan(alpha_sl) without any xf scaling.
z=min(max(Fz_ax,T.fzlo),T.fzhi);
C=max(Fz_ax,0)*polyval(T.cq,z); peak=max(max(Fz_ax,0)*polyval(T.mq,z),1);
C=max(C/(1+T.kcs*C),1);
tsl=3*peak/max(C,1);
end
