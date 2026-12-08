function [Tc, cs, dg] = tb_s2_sroc_control(obs, cs, prm, ctrl, CT, aux)
% Copy of frozen PR25 closure_control (sha cc50e56d...). The ONLY changes are
% marked SROC: arms CAP/CAP-ELL/CAP-2D replace the response authority by the
% slip-referenced observable capability and call sroc_allocate. Legacy arms are
% routed to the frozen closure_step by sroc_step and never execute this file.
% V4 experimental joint coordinator; original NLS/KF and cap_update retained.
% One min-risk budget filter, measured motor-input incremental yaw control,
% signed shape slice and per-wheel native motor bounds. See report030.
n = 4; dt = prm.dt;
if nargin < 6, aux = struct(); end
if ~cs.init
    cs.px = 0.5*ones(n,1); cs.gx = ones(n,1); cs.gy = ones(n,1);
    cs.tm = zeros(2,n); cs.Fxc_prev = zeros(n,1); cs.kap_prev = zeros(n,1);
    cs.anom_x = zeros(n,1); cs.rec_x = zeros(n,1);
    cs.anom_y = zeros(n,1); cs.rec_y = ones(n,1);
    cs.r_f = obs.r;  cs.r_prev_f = obs.r;  cs.vy_hat = 0;
    nback = max(1, round(0.020/dt));
    cs.kbuf = repmat(obs.kappa, 1, nback+1);
    cs.se_t = zeros(n,1);  cs.kf = struct('init',false);
    cs.ld_cnt = zeros(2,1);  cs.kf_fyf = 0;  cs.kf_fyr = 0;
    cs.kf_sdf = 0;  cs.kf_valid = false;  cs.init = true;
end

% ---- IMU-derived yaw acceleration and slip-angle estimate ----------------
a = prm.obs.tau_r/(prm.obs.tau_r + dt);
cs.r_f = a*cs.r_f + (1-a)*obs.r;
rdot_est = (cs.r_f - cs.r_prev_f)/dt;
cs.r_prev_f = cs.r_f;
cs.vy_hat = cs.vy_hat + dt*(obs.ay - cs.r_f*obs.vx - cs.vy_hat/prm.obs.tau_vy);
alp = zeros(n,1);
for i = 1:n
    vxi = obs.vx - cs.r_f*prm.yw(i);
    vyi = cs.vy_hat + cs.r_f*prm.xw(i);
    alp(i) = atan2(vyi, max(vxi, 1.0));
end

% ---- axle lateral force from IMU + own previous longitudinal command ----
% ---- yaw-moment input of the KF: commanded / oracle / observed ----------
if ~isfield(prm,'mz_mode'), prm.mz_mode = 'base'; end
Mz_cmd = prm.geom.mz'*cs.Fxc_prev;
if isfield(aux,'Fx_true'), Mz_true = prm.geom.mz'*aux.Fx_true; else, Mz_true = Mz_cmd; end
Mz_obs = prm.geom.mz'*obs.Fx_f;
switch prm.mz_mode
    case 'oracle'
        Mz_long = Mz_true;
    case 'sensor'
        Mz_long = Mz_obs;
    otherwise
        Mz_long = Mz_cmd;
end
Fyf = (prm.Iz*rdot_est - Mz_long + prm.b*prm.m*obs.ay)/(prm.a + prm.b);
Fyr = prm.m*obs.ay - Fyf;
% ---- three-state lateral Kalman filter (observer only) -------------------
[kfo_fyf, kfo_fyr] = deal(0, 0);
[cs.kf, kfo] = kf_lateral(obs, cs.kf, prm, Mz_long);
cs.kf_fyf = kfo.Fyf;  cs.kf_fyr = kfo.Fyr;
cs.kf_sdf = kfo.sd_f;  cs.kf_valid = kfo.valid;
kfo_fyf = kfo.Fyf;  kfo_fyr = kfo.Fyr;
Fyf_pre = NaN;  Fyr_pre = NaN;
dg_se = zeros(n,1);  dg_sr = zeros(n,1);  dg_fd = zeros(n,1);
dg_ldf = 0;  dg_ldr = 0;  ld_veh = 0;  ay_pre = 0;
dg_Fpred = zeros(n,1);  dg_util = zeros(n,1);

% ---- capability prior (module 1) ---------------------------------------
switch ctrl
    case 'A0'
        cs.px = 0.5*ones(n,1);
        cap_x = prm.Ax_cons*ones(n,1);
        cap_y = prm.Ay_cons*ones(n,1);
        Ax = prm.Ax_cons*ones(n,1);  Ay = prm.Ay_cons*ones(n,1);
        ks = prm.ks_cons*ones(n,1);
    otherwise
        % the stiffness ratio kappa/(Fx/Fz) is only a stiffness estimate
        % while the wheel is near zero sideslip and inside the linear range;
        % outside that window the prior is held (UNKNOWN-equivalent).
        for i = 1:n
            p_prior = 0.995*cs.px(i) + 0.005*0.5;
            % linear-regime gate: the slip/(force/load) ratio measures the
            % longitudinal stiffness only while the tyre is well inside the
            % combined-force limit.  Under a lateral demand the longitudinal
            % force is small for the same slip, which would otherwise read
            % as a soft surface.
            [mup, ~, ~] = tyre_blend(p_prior, prm);
            fya = abs(Fyf)/2;  if i >= 3, fya = abs(Fyr)/2; end
            sres = hypot(abs(obs.Fx_f(i)), fya);
            if abs(alp(i)) < deg2rad(3) && abs(cs.kap_prev(i)) > 0 && ...
                    sres < 0.75*mup*obs.Fz(i)
                [ps, ~, ~] = est_terrain_bayes(obs.Fx_f(i), obs.Fz(i), cs.kap_prev(i), p_prior, prm.est);
                cs.px(i) = ps;
            else
                cs.px(i) = p_prior;
            end
        end
        if isfield(aux,'px_ovr')
            % external continuous state replaces the Bayesian posterior
            cs.px = min(max(aux.px_ovr(:), 0), 1);
        end
        Ax = interp1(CT.p, CT.Ax, cs.px, 'linear');
        Ay = interp1(CT.p, CT.Ay, cs.px, 'linear');
        ks = interp1(CT.p, CT.ks0, cs.px, 'linear');
        no_mask = isfield(aux,'no_mask') && aux.no_mask;
        if ~no_mask
            unk = (cs.px > prm.est.p_lo) & (cs.px < prm.est.p_hi);
            Ax(unk) = prm.Ax_soft;  Ay(unk) = prm.Ay_soft;  ks(unk) = prm.ks_soft;
        end
        if strcmp(ctrl,'A2')
            % ---- observable risk evidence (module 2) -------------------
            % Longitudinal: the identified tyre predicts a force at the
            % current slip state; a sustained shortfall means the surface
            % delivers less than the prior believes.  A slip that merely
            % sits at the peak is NOT treated as a risk (the force there is
            % already at its maximum and does not run away).
            Fpred = zeros(n,1);
            for i = 1:n
                [muh, cxh, cyh] = tyre_blend(cs.px(i), prm);
                Fpred(i) = model_fx(cs.kap_prev(i), alp(i), obs.Fz(i), muh, cxh, cyh);
            end
            % Channel A: slip already past the peak-slip of the IDENTIFIED
            % surface.  ks comes from the 2-D grid at the current p, so it is
            % an observable quantity, not plant truth.
            se_k = max(0, abs(obs.kappa)./max(ks,1e-6) - 1);
            % Channel B: the commanded force is not being delivered by the
            % wheel (torque command is observable, and Fx_obs is the
            % measured reaction, so this compares command against delivery,
            % never against a model prediction of the maximum).
            se_t_raw = max(0, (abs(cs.Fxc_prev) - abs(obs.Fx_f))./max(abs(cs.Fxc_prev), 50) - 0.10)/prm.cap.deficit_ref;
            se_t_raw(abs(cs.Fxc_prev) < 0.15*obs.Fz) = 0;   % no command, no evidence
            se_t_raw = min(se_t_raw, 1.5);
            a_st = dt/(dt + 0.020);
            cs.se_t = a_st*cs.se_t + (1-a_st)*se_t_raw;
            % slip-rate evidence over a 20 ms baseline: a one-step difference
            % would react to the controller's own torque action and to
            % encoder noise, so the baseline is deliberately longer.
            nback = size(cs.kbuf,2) - 1;
            sr = max(0, abs(obs.kappa - cs.kbuf(:,end))) / (nback*dt) / prm.cap.rate_ref;
            cs.kbuf = [obs.kappa, cs.kbuf(:,1:end-1)];
            se = min(se_k, 1.5);
            fd = cs.se_t;
            util_hat = hypot(obs.Fx_f, [abs(Fyf)/2; abs(Fyf)/2; abs(Fyr)/2; abs(Fyr)/2]) ./ max(Ay, 1);
            % Only the slip channels drive the shrink.  The force-delivery
            % deficit (se_t) is kept as a diagnostic but is NOT used here:
            % it also fires whenever the allocator cannot hand out what the
            % wheel asked for (lateral reservation, actuator droop), which is
            % a controller state, not evidence about the surface.
            cs.anom_x = se + 0.3*max(0, sr-1);
            cs.rec_x = (se <= 0) & (sr < 1);
            % Lateral response deficit: measured axle Fy vs the force the
            % identified tyre predicts at the estimated slip angle.
            Fyf_pre = 0; Fyr_pre = 0;
            for i = 1:n
                [muh, cxh, cyh] = tyre_blend(cs.px(i), prm);
                fy = model_fy(cs.kap_prev(i), alp(i), obs.Fz(i), muh, cxh, cyh);
                if i <= 2
                    Fyf_pre = Fyf_pre + fy;
                else
                    Fyr_pre = Fyr_pre + fy;
                end
            end
            % Axle lateral force now comes from the 3-state Kalman filter,
            % not from a differentiated yaw rate: the same information is
            % used, but the filter propagates the yaw-rate model between
            % samples and therefore does not amplify IMU noise.
            ldf = 0;  ldr = 0;
            if cs.kf_valid
                ldf = lateral_deficit(cs.kf_fyf, Fyf_pre, prm.cap.lat_f_min);
                ldr = lateral_deficit(cs.kf_fyr, Fyr_pre, prm.cap.lat_f_min);
            end
            % Vehicle-level lateral residual: the identified tyre set
            % predicts a lateral acceleration at the estimated slip angles;
            % a sustained shortfall means the real lateral capability is
            % below the prior.  Axle-level attribution needs a trustworthy
            % yaw acceleration, which the IMU differentiation does not
            % deliver (noise dominates), so this is deliberately a
            % vehicle-level (not per-wheel) evidence channel -- stated as a
            % limitation, not hidden.
            ay_pre = (Fyf_pre + Fyr_pre)/prm.m;
            ld_veh = lateral_deficit(obs.ay, ay_pre, prm.cap.lat_ay_min);
            % onset hysteresis: the deficit must stay above the dead band for
            % lat_hold seconds before any wheel is derated, so that a single
            % IMU excursion cannot shrink the budget.
            ldx = [ldf; ldr];
            for a2 = 1:2
                if ldx(a2) > prm.cap.lat_dz
                    cs.ld_cnt(a2) = cs.ld_cnt(a2) + dt;
                else
                    cs.ld_cnt(a2) = 0;
                end
            end
            act = min(1, abs(obs.ay)/max(prm.cap.lat_ay_min, 1e-3));
            an = zeros(2,1);
            for a2 = 1:2
                if cs.ld_cnt(a2) >= prm.cap.lat_hold
                    an(a2) = act*clamp((ldx(a2) - prm.cap.lat_dz)/prm.cap.lat_span, 0, 1.5);
                end
            end
            cs.anom_y = [an(1); an(1); an(2); an(2)];
            cs.rec_y = double([ldx(1) < prm.cap.lat_dz; ldx(1) < prm.cap.lat_dz; ...
                               ldx(2) < prm.cap.lat_dz; ldx(2) < prm.cap.lat_dz]);
            dg_se = se;  dg_sr = sr;  dg_fd = fd;  dg_ldf = ldf;  dg_ldr = ldr;
            dg_Fpred = Fpred;  dg_util = util_hat;
            [cs.gx, cs.gy, cs.tm] = cap_update(cs.gx, cs.gy, cs.tm, ...
                cs.anom_x, double(cs.rec_x), cs.anom_y, cs.rec_y, dt, prm.cap);
        end
        if isfield(aux,'rep_x') && ~isempty(aux.rep_x)
            cap_x = cs.gx .* aux.rep_x(:);
            cap_y = cs.gy .* aux.rep_y(:);
        else
            cap_x = cs.gx .* Ax;
            cap_y = cs.gy .* Ay;
        end
        if isfield(aux,'cap_tau') && aux.cap_tau > 0
            if ~isfield(cs,'cap_x_f') || isempty(cs.cap_x_f)
                cs.cap_x_f = cap_x;  cs.cap_y_f = cap_y;
            end
            aa = dt/(aux.cap_tau + dt);
            cs.cap_x_f = cs.cap_x_f + aa*(cap_x - cs.cap_x_f);
            cs.cap_y_f = cs.cap_y_f + aa*(cap_y - cs.cap_y_f);
            cap_x = cs.cap_x_f;  cap_y = cs.cap_y_f;
        end
end
Fy_res = [abs(Fyf)/2; abs(Fyf)/2; abs(Fyr)/2; abs(Fyr)/2];

% ---- yaw controller feeding the SAME allocator -------------------------
if abs(obs.r_des) < prm.r_db
    Mz_cmd = 0;
else
    Mz_cmd = prm.Iz*obs.rdot_des + prm.Kp_r*(obs.r_des - cs.r_f);
    Mz_cmd = min(max(Mz_cmd, -prm.Mz_max), prm.Mz_max);
end
mzz = Mz_cmd - (prm.a*Fyf - prm.b*Fyr);
% unified actuator convention (round 21): the torque limits the GROSS force;
% cap_soft_core.m already nets Rc out, so the allocator caps gross and hands
% back net, and Tc = (Fx + Rc)*r is <= Tmax by construction.
if isfield(aux,'use_rc') && aux.use_rc && isfield(aux,'rc') && ~isempty(aux.rc)
    rc_v = aux.rc(:);
else
    rc_v = zeros(n,1);
end
% HOST_ACTUATIONFIX_001: the sole shared physical interface correction.
if ~isfield(cs,'act_gov'), cs.act_gov=[]; end
support_dg=struct('budget',zeros(4,1),'lateral_shortfall',zeros(4,1),...
    'direction',zeros(4,1),'active',0,'violation',0);
if aux.new_model
    signed_fy=[Fyf/2;Fyf/2;Fyr/2;Fyr/2];
    if ~isfield(cs,'response_auth'),cs.response_auth=[];end
    [authority,cs.response_auth,ad]=response_authority(obs,cs.response_auth,prm);
    sroc_on=ismember(aux.arm,{'CAP','CAP-ELL','CAP-2D'}); % SROC
    response_on=~ismember(aux.arm,{'MATCHED-TRC','YAW-ONLY'}) && ~sroc_on; % SROC
    shape_on=strcmp(aux.arm,'FULL');
    if response_on,risk=min(cs.gx,authority);else,risk=cs.gx;end
    % Shared prior is unshrunk here. Each slip event contributes once.
    target_axis=aux.rep_x(:).*risk;
    if ~isfield(cs,'v4_axis_f'),cs.v4_axis_f=target_axis;end
    cs.v4_axis_f=cs.v4_axis_f+dt/(prm.cap_tau+dt)*(target_axis-cs.v4_axis_f);
    axis=cs.v4_axis_f;effective_risk=min(max(axis./max(aux.rep_x(:),1),0),1);
    fr=min(Fy_res./max(cap_y,1e-6),.98);
    fallback_axis=max((axis+rc_v).*sqrt(max(0,1-fr.^2))-rc_v,0);
    if ~isfield(cs,'load_cache') || mod(cs.v4tick,20)==0
        [cs.load_cache,cs.h_cache,cs.load_valid,cs.load_width]=closure_load(ad.ax,obs.ay,prm);
    end
    if ~isfield(cs,'v4tick'),cs.v4tick=0;end;cs.v4tick=cs.v4tick+1;
    signed_s=obs.kappa./max(1+max(obs.kappa,0),.05);
    if shape_on
        [budget,hs,latshort,direction,shape_used,fallback,negative]=slice_v3(prm.v4.N,cs.h_cache,signed_fy,...
            aux.rep_x(:),effective_risk,min(cap_y./max(aux.rep_y(:),1),1),signed_s,obs.alp_external,fallback_axis);
        invalid=~cs.load_valid | signed_s<-.075 | abs(obs.alp_external)>deg2rad(12) | fallback>0;latshort(~isfinite(latshort))=-1;
        budget(invalid)=fallback_axis(invalid);negative(invalid)=budget(invalid);shape_used(invalid)=0;fallback(invalid)=1;
    else
        budget=fallback_axis;negative=budget;latshort=zeros(4,1);direction=zeros(4,1);shape_used=zeros(4,1);fallback=zeros(4,1);
    end
    if ~isfield(cs,'yaw_effect'),cs.yaw_effect=[];end
    [ym,cs.yaw_effect]=yaw_effectiveness(obs,cs.r_f,rdot_est,cs.yaw_effect,prm);
    if sroc_on % SROC: observable slip-referenced soft capability
        [soft_q,cs,sd]=sroc_budget(obs,cs,prm,signed_fy,aux.arm,rc_v);
        if isfield(sd,'nm_b') && any(isfinite(sd.nm_b)) % A3: lateral-coupled per-wheel budget (net)
            kb=isfinite(sd.nm_b);budget(kb)=max(sd.nm_b(kb)-rc_v(kb),0);
        end
        if isfield(prm,'lossqp')
            ym.lossqp=struct('wheel_v',obs.lossqp_wheel_v,'omega',obs.om_raw,'Qhat',obs.Fx_f,...
                'slope',sd.loss_slope,'source',sd.loss_source,'support',sd.loss_support);
            if isfield(prm.lossqp,'r2')
                angle=prm.align.steer_gain_rad_per_sw_deg*obs.steer_sw_deg;
                ym.lossqp.r2=struct('yaw_error',obs.r_des-cs.r_f,'steer',[angle;angle;0;0],...
                    'Fy_anchor',signed_fy,'rolling',sd.loss_rolling,'Fy_slope',sd.loss_Fy_slope,...
                    'axis_cap',axis,'qualified',[sd.dev.ok]','cap_dev',[sd.dev.F]',...
                    'slip_dev',[sd.dev.s]','fy_floor',sd.loss_Fy_floor,'fy_need',signed_fy,'blend',sd.dev_blend);
                ym.lossqp.r2.window_r2=obs.window_r2;
            end
        end
        soft_selected=soft_q-rc_v;
        if isfield(sd,'nn')
            [soft_selected,dg.nn]=nn_soft_gate(obs.Fd,budget,negative,soft_selected,sd.nn,prm,rc_v,obs.om_raw,sd.hard_q-rc_v,sd.engaged>.5);
        end
        [Fxc,ok,cap_qp,gross_qp,act_dg,cs.act_gov]=sroc_allocate(obs.Fd,ym,budget,negative,soft_selected,prm,rc_v,obs.om_raw,cs.act_gov,sd.hard_q-rc_v,sd.engaged>.5);
        cs.sroc.soft_net=soft_q-rc_v;cs.sroc.rc_prev=rc_v;sd.slack=act_dg.slack;sd.reach=act_dg.reach_err;dg.sroc=sd;
    else
        [Fxc,ok,cap_qp,gross_qp,act_dg,cs.act_gov]=closure_allocate(obs.Fd,ym,budget,negative,prm,rc_v,obs.om_raw,cs.act_gov,strcmp(aux.arm,'YAW-ONLY'));
    end
    desire=ym.desired;cs.rdot_v4=ym.acceleration;
    torque_moment=prm.geom.mz'*(obs.T_raw/prm.r-rc_v); % diagnostic only, no longer input inversion
    dg.yaw=[ym.g',ym.valid,ym.pe,ym.relative_error,act_dg.accel_desired,act_dg.accel_measured,act_dg.accel_predicted,act_dg.accel_lower,act_dg.accel_upper,act_dg.force_floor,act_dg.row',cs.load_width',act_dg.model_overrun',act_dg.rate_accel_lower,act_dg.rate_accel_upper];
    support_dg=struct('budget',budget,'lateral_shortfall',latshort,'direction',direction,...
        'active',act_dg.active,'violation',act_dg.max_violation);
    dg.v3=struct('authority',authority,'risk',double(ad.risk),'recover',double(ad.recover),...
        'probe',double(ad.probe),'information',double(ad.information),'shape_used',shape_used,...
        'fallback',fallback,'axis_budget',axis,'negative_budget',negative,'ax',ad.ax);
    dg.v4=struct('unified_risk',risk,'load_estimate',cs.load_cache,'load_valid',double(cs.load_valid),...
        'double_product',cs.gx.*authority,'desired_accel',desire,'measured_accel',cs.rdot_v4,...
        'yaw_gap',act_dg.yaw_deficit,'rate_relaxed',double(act_dg.rate_relaxed),'torque_proxy_moment',torque_moment,'perwheel_limit',act_dg.perwheel_torque_limit);
    cap_x=axis;cap_y=cs.gy.*aux.rep_y(:);

else
    [mzz,cs.act_gov,physical_Tmax,act_dg]=alignment_governor(mzz,obs.Fd,...
        cap_x,cap_y,Fy_res,prm,rc_v,obs.om_raw,cs.act_gov);
    [Fxc,ok,cap_qp,gross_qp]=alloc_qp_u(obs.Fd,mzz,cap_x,cap_y,Fy_res,...
        prm.geom,prm.w,physical_Tmax,prm.r,rc_v);
end
dg.support=support_dg;
Traw = (Fxc + rc_v)*prm.r;         % net demand -> gross torque
over = abs(Traw) > prm.Tmax*(1 + 1e-9);
Tc = min(max(Traw, -prm.Tmax), prm.Tmax);
tq_clip = sum(over);

dg.px = cs.px;  dg.gx = cs.gx;  dg.gy = cs.gy;
dg.Ax = Ax;  dg.Ay = Ay;  dg.cap_x = cap_x;  dg.cap_y = cap_y;
dg.cap_qp = cap_qp;  dg.gross_qp = gross_qp;  dg.rc = rc_v;  dg.tq_clip = tq_clip;
dg.anom_x = cs.anom_x;  dg.anom_y = cs.anom_y;
dg.Fpred = dg_Fpred;  dg.util_hat = dg_util;
dg.se = dg_se;  dg.sr = dg_sr;  dg.fd = dg_fd;  dg.ldf = dg_ldf;  dg.ldr = dg_ldr;  dg.ld_veh = ld_veh;  dg.ay_pre = ay_pre;
dg.ks = ks;  dg.Fxc = Fxc;  dg.Fyf_est = Fyf;  dg.Fyr_est = Fyr;
dg.Fyf_pre = Fyf_pre;  dg.Fyr_pre = Fyr_pre;  dg.rdot_est = rdot_est;  dg.ok = ok;
dg.Mz_true = Mz_true;  dg.Mz_cmd = Mz_cmd;  dg.Mz_obs = Mz_obs;  dg.Mz_used = Mz_long;
dg.kf_fyf = cs.kf_fyf;  dg.kf_fyr = cs.kf_fyr;  dg.kf_sdf = cs.kf_sdf;  dg.kf_valid = cs.kf_valid;
dg.actuation=act_dg;
cs.Fxc_prev = Fxc;  cs.kap_prev = obs.kappa;
end

function l = lateral_deficit(meas, pred, fmin)
if abs(pred) < fmin || sign(meas) ~= sign(pred) || pred == 0
    l = 0;
else
    l = max(0, 1 - meas/pred);
end
end

function y = clamp(x, lo, hi)
y = min(max(x, lo), hi);
end

function fx = model_fx(kap, alp, Fz, mu, cxn, cyn)
Cx = cxn*Fz;  Cy = cyn*Fz;
den = max(1 + kap, 0.05);
sx = Cx*kap/den;  sy = -Cy*tan(alp)/den;
s = hypot(sx, sy);
fx = 0;
if s > 1e-9
    lam = s/(3*mu*Fz);
    if lam < 1
        F = 3*mu*Fz*lam*(1 - lam + lam^2/3);
    else
        F = mu*Fz;
    end
    fx = (sx/s)*F;
end
end

function fy = model_fy(kap, alp, Fz, mu, cxn, cyn)
Cx = cxn*Fz;  Cy = cyn*Fz;
den = max(1 + kap, 0.05);
sx = Cx*kap/den;  sy = -Cy*tan(alp)/den;
s = hypot(sx, sy);
fy = 0;
if s > 1e-9
    lam = s/(3*mu*Fz);
    if lam < 1
        F = 3*mu*Fz*lam*(1 - lam + lam^2/3);
    else
        F = mu*Fz;
    end
    fy = (sy/s)*F;
end
end
