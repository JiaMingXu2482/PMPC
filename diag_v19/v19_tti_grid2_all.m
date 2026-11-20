function [tti,eta,ch]=v19_tti_grid2_all(c,P,var)
[t,af,ar,r,ltr]=v19_grid2(c,P,0.40,0.02);
[tti,eta,ch]=v19_candidate_vx(t,af,ar,r,ltr,c.v,P,var.kind,var.k,var.Tth,var.eta_mode);
end
