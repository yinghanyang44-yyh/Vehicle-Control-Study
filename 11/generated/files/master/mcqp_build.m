function Q = mcqp_build(M, C, D, wt, P, opt)
%MCQP_BUILD One mode-conditioned capability-aware QP.
% u = [T_F; T_R; dT]  (N*m, axle-total wheel plane; dT = T_RR - T_RL)
%  min  wF((Fx_gross(u)-Fx_req-sum Rc)/Fn)^2 + wM((Mz(u)-Mz_req)/Mn)^2
%     + sum_i wU_i (Fx_i(u)/cap_i)^2 + wD||(u-u_prev)/Tn||^2 + reg||u/Tn||^2
%  s.t. actuator box (mode), TV deltaT rate, rear wheel non-negativity,
%       shared power, and per-wheel 2D capability slice Fx_i(u) <= cap_i(Fy_i).
% D: demand/state struct (Fx_req_N, Mz_req_Nm, v_mps, TF_avail_Nm, rear_cap_scale,
%    u_prev, steady (true = ignore rate/continuity, used for mode scoring)).
% opt.cap: '2D' (default) | 'circle' | 'none'   opt.useRc: true/false
R = P.R; tr = P.veh.track; n = 4;
G = [1 0 0; 1 0 0; 0 1 -1; 0 1 1]/(2*R);          % wheel gross Fx = G*u (front open differential)
dF = [1 1 0]/R; dM = [0 0 tr/(2*R)];
switch opt.cap
    case '2D',     cap = [C.Fx_slice_N]';
    case 'circle', cap = [C.Fx_circle_N]';
    otherwise,     cap = inf(n,1);
end
Rc = 0; if opt.useRc, Rc = sum([C.Rc_N]); end
tF = D.Fx_req_N + Rc; up = D.u_prev(:);
Fn = P.qp.Fn; Mn = P.qp.Mn; Tn = P.qp.Tn;
wD = wt.wD; if D.steady, wD = 0; end
H = wt.wF*(dF'*dF)/Fn^2 + wt.wM*(dM'*dM)/Mn^2 + (wD+P.qp.reg)*eye(3)/Tn^2;
f = -(wt.wF*tF*dF'/Fn^2 + wt.wM*D.Mz_req_Nm*dM'/Mn^2 + wD*up/Tn^2);
capU = [C.Fx_slice_N]';                           % utilisation always normalised by the 2D slice
for i = 1:n
    ci = max(capU(i), 50);                        % 50 N floor only for the normaliser, never for the bound
    H = H + wt.wU(i)*(G(i,:)'*G(i,:))/ci^2;
end
H = 2*H; f = 2*f; H = (H+H')/2;
% ---- bounds ----
TRmax = M.TR_max*D.rear_cap_scale;
lb = [0; 0; 0]; ub = [max(0,D.TF_avail_Nm); TRmax; 0];
rate_override = false;
if M.tv
    lo = -M.dT_max; hi = M.dT_max;
    if ~D.steady
        lo = max(lo, up(3) - P.rear.deltaT_rate_Nmps*P.Ts);
        hi = min(hi, up(3) + P.rear.deltaT_rate_Nmps*P.Ts);
    end
    dmin = min(max(0, lo), hi);                   % smallest |dT| inside the rate window
    rearFeasible = lo <= hi && abs(dmin) <= TRmax && abs(dmin)/R <= min(cap(3:4));
    if ~rearFeasible
        lo = min(lo, 0); hi = max(hi, 0); rate_override = true;  % capability drop overrides the rate (drop-fast)
        lo = max(lo,-M.dT_max); hi = min(hi, M.dT_max);
    end
    lb(3) = lo; ub(3) = hi;
end
% ---- inequalities ----
A = [0 -1 1; 0 -1 -1]; b = [0; 0];                % T_RL >= 0, T_RR >= 0 (drive-only, as R13)
if D.v_mps > 0
    A = [A; dF*D.v_mps]; b = [b; P.power.hv_drive_W + P.power.engine_W];
end
fin = isfinite(cap);
A = [A; G(fin,:)]; b = [b; max(cap(fin),0)];
Q = struct('H',H,'f',f,'A',A,'b',b,'lb',lb,'ub',ub,'G',G,'dF',dF,'dM',dM,'tF',tF,'Rc',Rc, ...
    'cap',cap,'capU',capU,'rate_override',rate_override,'n_cap_rows',nnz(fin));
end
