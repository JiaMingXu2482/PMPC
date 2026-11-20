function [tti,eta,ch,tr,ty]=v20_tti_s_expm(c,P,var)
[t,af,ar,r,ltr]=v20_model_s_expm(c,P,.4,.02);
[tti,eta,ch,tr,ty]=v20_candidate(t,af,ar,r,ltr,c,P,var.kind,var.k,var.Tth,var.Tmin,var.eta_mode);
end
