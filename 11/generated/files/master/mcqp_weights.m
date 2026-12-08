function wt = mcqp_weights(kind, C, D, S, P)
%MCQP_WEIGHTS Fixed (arm B) or continuously adaptive (arms C, D) weights.
% Adaptive laws (all continuous, no road-type switch):
%  s_yaw  = max(yaw_risk input, rear lateral-utilisation excess)  in [0,1]
%  wM = wM0 (1 + kM s_yaw)
%  wF = wF0 (1 + kF_soft p_soft_mean)(1 - kF_yaw s_yaw)
%  wU_i = wU0 (1 + kU ((eta_i - eta0)+/(1-eta0))^2)(1 + kConf (1-conf_i))
%  wD = wD0 clamp(exp(kD_rate * rho_cap), wD_min, wD_max), rho_cap = relative
%       capability change rate [1/s]: falling capability lowers wD (fast
%       redistribution), rising capability raises it (release-slow).
q = P.qp; n = numel(C);
wt = struct('wF',q.wF,'wM',q.wM,'wU',q.wU*ones(n,1),'wD',q.wD,'s_yaw',0,'rho_cap',0);
if strcmp(kind,'fixed'), return, end
y = P.dyn;
latR = max([C(3:4).eta_lat]);
s_lat = min(max((latR - y.lat_util0)/y.lat_util_span, 0), 1);
s_yaw = min(max(max(D.yaw_risk, s_lat), 0), 1);
psoft = mean(D.p_soft_est);
wt.wM = q.wM*(1 + y.kM*s_yaw);
wt.wF = q.wF*(1 + y.kF_soft*psoft)*(1 - y.kF_yaw*s_yaw);
eta = S.eta_prev(:);
for i = 1:n
    e = max(eta(i) - y.eta0, 0)/(1 - y.eta0);
    wt.wU(i) = q.wU*(1 + y.kU*e^2)*(1 + y.kConf*(1 - C(i).conf));
end
capNow = sum([C.Fx_raw_N]); capPrev = S.cap_sum_prev;
rho = 0; if isfinite(capPrev) && capPrev > 1, rho = (capNow - capPrev)/capPrev/P.Ts; end
wt.wD = q.wD*min(max(exp(y.kD_rate*rho), y.wD_min), y.wD_max);
wt.s_yaw = s_yaw; wt.rho_cap = rho;
end
