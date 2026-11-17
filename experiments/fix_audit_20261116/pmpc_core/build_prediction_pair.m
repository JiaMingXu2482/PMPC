function [p,pR]=build_prediction_pair(c,P,plan,tauIn,capScale) %#codegen
%BUILD_PREDICTION_PAIR 一次调用返回【正常】与【能力不足】两套预测。
% 目的：EML 块内同一拍只调用本函数一次，避免两次调用 build_prediction
% 触发的尺寸推断失败。capScale>=1 时 pR 与 p 完全相同（关闭防护）。
p=build_prediction(c,P,plan,tauIn,1);
if capScale>=1
    pR=p;
else
    pR=build_prediction(c,P,plan,tauIn,capScale);
end
end
