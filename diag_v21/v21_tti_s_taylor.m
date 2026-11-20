function [tti,eta,ch,tr,ty]=v21_tti_s_taylor(c,P,var)
[t,af,ar,r,ltr]=v21_model_s_taylor4(c,P,.4,.02);
[tti,eta,ch,tr,ty]=v21_candidate(t,af,ar,r,ltr,c,P,var.kind,var.k,var.Tth,var.Tmin,var.eta_mode);
end
