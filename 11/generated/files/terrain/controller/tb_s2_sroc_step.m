function [Tc, st, dg] = tb_s2_sroc_step(sens, st, prm, arm, CT, t)
% Legacy arms run the frozen PR25 closure_step unchanged (identity guaranteed).
if ~ismember(arm,{'CAP','CAP-ELL','CAP-2D'})
    [Tc,st,dg]=closure_step(sens,st,prm,arm,CT,t);dg.sroc=sroc_nan_diag();return;
end
% V4 experimental sensor-only controller. SI units, FL/FR/RL/RR order.
% Original NLS/KF retained; shared Rc(x_use); no native force/load/soil truth.
n = 4;  dt = prm.dt;
brk = prm.obs.r_hat/prm.r;  b0k = brk - 1;
% ---- observation contract -------------------------------------------------
[obs, st.ofs] = alignment_observe(sens, st.ofs, prm);
obs.vx = sens.vx;  obs.ay = sens.ay;  obs.r = sens.r;
obs.steer_sw_deg=sens.steer_sw_deg;obs.T_raw=sens.T;obs.alp_external=zeros(4,1);
obs.Fd = sens.Fd;  obs.r_des = sens.r_des;  obs.rdot_des = sens.rdot_des;
a = prm.obs.tau_r/(prm.obs.tau_r + dt);
st.rf = a*st.rf + (1-a)*obs.r;
% wheel-frame kinematics below use current measured encoder signals.
st.vyh = st.vyh + dt*(obs.ay - st.rf*obs.vx - st.vyh/prm.obs.tau_vy);
[obs.kappa,alp,wheel_v]=alignment_slip(sens.om,obs.vx,st.vyh,st.rf,sens.steer_sw_deg,prm);
obs.alp_external=alp;
if isfield(prm,'lossqp')
    obs.lossqp_wheel_v=wheel_v;
    if isfield(prm,'neural'),obs.nn_brake=sens.nn_brake;end
    % t is passed as Simulink CurrentTime - 1 s; compare integer 2 kHz ticks.
    tick=round(t/prm.dt);
    obs.window_r2=tick>=9000 && tick<13000;
end
% Match the NLS kinematic channels to the Q observation bandwidth.
if ~isfield(st,'fitkin'),st.fitkin=[obs.kappa;alp];st.fitkin2=st.fitkin;end
ao=prm.obs.tau_om/(prm.obs.tau_om+dt);bf=prm.obs.tau_F/(prm.obs.tau_F+dt);
st.fitkin=ao*st.fitkin+(1-ao)*[obs.kappa;alp];
st.fitkin2=bf*st.fitkin2+(1-bf)*st.fitkin;
% ---- frozen v17 estimator (0.20 s window, information gate, UNKNOWN policy)
[st.stN, st.xi] = est_nls_xi2(st.stN, st.fitkin2(1:4), obs.Fx_f, obs.Fz, st.fitkin2(5:8), t, prm.nls2);
% ---- capability statement, refreshed every 20 steps (10 ms) ---------------
if isempty(st.rep_x) || mod(st.k, 20) == 0
    [st.rep_x,st.rep_y,st.rep_rc,st.use_rc,st.support_h]=convergence_rep_caps('TRC',prm,CT,st.xi,obs.kappa,alp,sens.level);
end
st.k = st.k + 1;
% ---- single QP, unified actuator convention ------------------------------
aux = struct('cap_tau', prm.cap_tau, 'px_ovr', st.xi.x_use, 'no_mask', true, ...
             'rep_x', st.rep_x, 'rep_y', st.rep_y, ...
             'rc', st.rep_rc, 'use_rc', st.use_rc);
aux.support_h=st.support_h;aux.new_model=true;aux.arm=arm;
[Tc, st.cs, dg] = tb_s2_sroc_control(obs, st.cs, prm, 'A2', CT, aux);
% ---- diagnostics out ------------------------------------------------------
dg.xi = st.xi;  dg.alp = alp;  dg.kappa = obs.kappa;  dg.Fx_obs = obs.Fx_f;
dg.rc = st.rep_rc;  dg.use_rc = st.use_rc;  dg.rep_x = st.rep_x;  dg.rep_y = st.rep_y;
end