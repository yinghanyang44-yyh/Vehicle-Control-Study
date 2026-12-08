function [s,o] = r14_issue21_transition_step(s,u,p,m)
% Isolated TV extension: HG->TV retains Main and synchronizes Aux to B-HA.
% HG/LG/TC source logic and all thresholds are otherwise preserved.
% State codes: 0 HOLD, 1 UNLOAD, 2 NEUTRAL, 3 SYNC, 4 ENGAGE,
% 5 RESTORE, 6 COMPLETE, 7 FAULT. Does not alter H2.1/P1C0 cores.
% a38 (LOCAL_CLAUDE): RESTORE keeps shift_enable=1; TC RESTORE redistributes the
% held retained-path wheel torque to the TC split until the upstream request has
% physical authority (bounded by p.restore_authority_wait_s), then follows it.
% Thresholds, timeouts, phase gates and ACK conditions are unchanged.
if isempty(s)
    s=struct('phase',0,'target_mode',0,'timer_s',0,'dwell_s',0, ...
        'int_main',0,'int_aux',0,'cmd_main_Nm',0,'cmd_aux_Nm',0, ...
        'latched_main_Nm',0,'latched_aux_Nm',0,'fault',0, ...
        'restore_main_hold_Nm',0,'restore_aux_hold_Nm',0);
end
if ~isfield(s,'source_mode'),s.source_mode=u.mode_actual;end
if s.phase==6&&u.mode_actual==s.target_mode&&u.engagement_verified&&u.shift_status==4
 s.phase=0;s.target_mode=0;s.timer_s=0;s.dwell_s=0;
end
if s.phase==0&&ismember(u.mode_actual,[3 4])&&u.mode_target==1
 s.source_mode=u.mode_actual;s.target_mode=1;s.phase=1;s.timer_s=0;
 s.cmd_main_Nm=u.Tm_request_Nm;s.cmd_aux_Nm=u.Ta_request_Nm;
end
if s.target_mode==1&&ismember(s.source_mode,[3 4])&&s.phase>0
 [s,o]=m1_return_hg_step(s,u,p);return
end
if s.phase==0&&u.mode_actual==2&&u.mode_target==1
 s.source_mode=2;s.target_mode=1;s.phase=1;s.timer_s=0;s.dwell_s=0;
 s.cmd_main_Nm=u.Tm_request_Nm;s.cmd_aux_Nm=u.Ta_request_Nm;
end
if s.target_mode==1&&s.source_mode==2&&s.phase>0
 [s,o]=m1_lg_return_step(s,u,p,m);return
end
dt=p.Ts;
required=[u.omega_RL_radps,u.omega_RR_radps,u.omega_main_radps,u.omega_aux_radps, ...
    u.Tm_request_Nm,u.Ta_request_Nm,u.Tm_actual_Nm,u.Ta_actual_Nm, ...
    u.Tm_available_Nm,u.Ta_available_Nm,u.dog_A_X1_m,u.dog_B_X1_m];
if any(~isfinite(required))
    s.phase=7; s.fault=4;
end
omega_common=0.5*(u.omega_RL_radps+u.omega_RR_radps);
o=struct('mode_to_P1C0',u.mode_target,'shift_enable',u.shift_enable_request, ...
    'Tm_cmd_Nm',u.Tm_request_Nm,'Ta_cmd_Nm',u.Ta_request_Nm, ...
    'omega_main_target_radps',0,'omega_aux_target_radps',0, ...
    'speed_error_radps',0,'pre_engagement_delta_radps',0, ...
    'phase',s.phase,'fault',s.fault);
if s.phase==0
    s.cmd_main_Nm=u.Tm_request_Nm;
    s.cmd_aux_Nm=u.Ta_request_Nm;
    if u.mode_actual==1 && ismember(u.mode_target,[2 3 4])
        s.source_mode=u.mode_actual;
        s.target_mode=u.mode_target;
        s.latched_main_Nm=u.Tm_request_Nm;
        s.latched_aux_Nm=u.Ta_request_Nm;
        s.phase=1; s.timer_s=0; s.dwell_s=0;
    end
end
if s.phase>0 && s.phase<7
    if s.target_mode==2
        o.omega_main_target_radps=u.omega_main_target_native_radps;
        o.omega_aux_target_radps=0;
        delta=u.delta_omega_sync_A_radps;
    else
        o.omega_main_target_radps=u.omega_main_target_native_radps;
        o.omega_aux_target_radps=u.omega_aux_target_native_radps;
        delta=u.delta_omega_sync_B_radps;
    end
    o.pre_engagement_delta_radps=delta;
end
switch s.phase
    case 1 % Unload before moving either physical synchronizer.
        o.mode_to_P1C0=1;
        o.shift_enable=0;
        if ismember(s.target_mode,[3 4])
            % TC retains the already engaged HG main torque path.
            s.cmd_main_Nm=u.Tm_request_Nm;
        else
            s.cmd_main_Nm=ramp(s.cmd_main_Nm,0,p.unload_rate_main_Nmps*dt);
        end
        s.cmd_aux_Nm=ramp(s.cmd_aux_Nm,0,p.unload_rate_main_Nmps*dt);
        o.Tm_cmd_Nm=s.cmd_main_Nm; o.Ta_cmd_Nm=s.cmd_aux_Nm;
        mainReady=ismember(s.target_mode,[3 4]) || ...
            (abs(u.Tm_actual_Nm)<=p.unload_actual_tol_Nm && ...
             abs(s.cmd_main_Nm)<=p.unload_actual_tol_Nm);
        if mainReady && abs(u.Ta_actual_Nm)<=p.unload_actual_tol_Nm && ...
                abs(s.cmd_aux_Nm)<=p.unload_actual_tol_Nm
            s.phase=2; s.timer_s=0;
        end
    case 2 % Release A dog for LG; keep HG path for TC auxiliary coupling.
        if s.target_mode==2
            o.mode_to_P1C0=0; o.shift_enable=1;
            released=abs(u.dog_A_X1_m)<=p.dog_disengage_tol_m;
        else
            o.mode_to_P1C0=1; o.shift_enable=0;
            released=abs(u.dog_B_X1_m)<=p.dog_disengage_tol_m;
        end
        if ismember(s.target_mode,[3 4])
            s.cmd_main_Nm=u.Tm_request_Nm;
            o.Tm_cmd_Nm=s.cmd_main_Nm;
        else
            o.Tm_cmd_Nm=0;
        end
        o.Ta_cmd_Nm=0;
        s.timer_s=s.timer_s+dt;
        if released
            s.phase=3; s.timer_s=0; s.int_main=0; s.int_aux=0;
        elseif s.timer_s>p.neutral_timeout_s
            s.phase=7; s.fault=1;
        end
    case 3 % PI speed synchronization on the motor to be coupled.
        if s.target_mode==2
            o.mode_to_P1C0=0; o.shift_enable=1;
        else
            o.mode_to_P1C0=1; o.shift_enable=0;
        end
        % Bottom-level PI is the accepted class; no algorithm is copied here.
        if m(6)<0
            s.phase=7; s.fault=4;
            o.mode_to_P1C0=0; o.shift_enable=0;
            o.Tm_cmd_Nm=0; o.Ta_cmd_Nm=0;
            o.phase=s.phase; o.fault=s.fault; return;
        end
        e=m(2);
        if s.target_mode==2
            s.cmd_main_Nm=m(1); s.int_main=m(7); s.cmd_aux_Nm=0;
        else
            s.cmd_aux_Nm=m(1); s.int_aux=m(7); s.cmd_main_Nm=u.Tm_request_Nm;
        end
        o.Tm_cmd_Nm=s.cmd_main_Nm; o.Ta_cmd_Nm=s.cmd_aux_Nm;
        o.speed_error_radps=e;
        s.timer_s=s.timer_s+dt;
        gate=u.sync_delta_valid && u.torque_speed_polarity_verified && ...
            abs(e)<=p.speed_error_tol_radps && ...
            abs(delta)<=p.synchronizer_delta_tol_radps && ...
            ((s.target_mode==2 && abs(u.dog_A_X1_m)<=p.dog_disengage_tol_m) || ...
             (ismember(s.target_mode,[3 4]) && abs(u.dog_B_X1_m)<=p.dog_disengage_tol_m));
        s.dwell_s=m(4);
        if gate && m(3)>0.5
            s.phase=4; s.timer_s=0;
        elseif s.timer_s>mode_sync_timeout(p,s.target_mode)
            s.phase=7; s.fault=2;
        end
    case 4 % Permit the original physical synchronizer to engage.
        if s.timer_s==0 && (~u.sync_delta_valid || ~isfinite(delta) || ...
                abs(delta)>p.synchronizer_delta_tol_radps)
            s.phase=3; s.dwell_s=0; s.timer_s=0;
            if s.target_mode==2, o.mode_to_P1C0=0; o.shift_enable=1;
            else, o.mode_to_P1C0=1; o.shift_enable=0; end
        else
            o.mode_to_P1C0=s.target_mode; o.shift_enable=1;
            if ismember(s.target_mode,[3 4]), s.cmd_main_Nm=u.Tm_request_Nm; end
            o.Tm_cmd_Nm=s.cmd_main_Nm; o.Ta_cmd_Nm=s.cmd_aux_Nm;
            s.timer_s=s.timer_s+dt;
            if u.mode_actual==s.target_mode && u.engagement_verified && u.shift_status==4
                s.phase=5; s.timer_s=0;
                % a38: latch the equal-wheel-torque TC split of the torque that is
                % actually being delivered through the retained HG path.
                if ismember(s.target_mode,[3 4])
                    s.restore_main_hold_Nm=u.tc_hold_main_target_Nm;
                    s.restore_aux_hold_Nm=u.tc_hold_aux_target_Nm;
                end
            elseif s.timer_s>p.engage_timeout_s
                s.phase=7; s.fault=3;
            end
        end
    case 5 % Bumpless torque restoration after verified engagement.
        % a38: the shift servo keeps holding the verified engaged sleeve (the
        % position target lies beyond the dog end stop, so zero enable lets the
        % sleeve spring back and drops engagement verification).
        o.mode_to_P1C0=s.target_mode; o.shift_enable=1;
        if ismember(s.target_mode,[3 4])
            % a38: TC retains the HG main path. Until the upstream owner returns
            % a request with physical authority (native requests are zero without
            % it), redistribute the held wheel torque to the TC Main/Aux split;
            % afterwards follow the upstream split. Moves are along one line so
            % the Main+Aux sum (equal native gains) changes monotonically.
            s.timer_s=s.timer_s+dt;
            upstreamUsable=u.upstream_request_valid || s.timer_s>p.restore_authority_wait_s;
            if upstreamUsable
                tgtM=u.Tm_request_Nm; tgtA=u.Ta_request_Nm;
            else
                tgtM=s.restore_main_hold_Nm; tgtA=s.restore_aux_hold_Nm;
            end
            [s.cmd_main_Nm,s.cmd_aux_Nm]=blend(s.cmd_main_Nm,s.cmd_aux_Nm,tgtM,tgtA, ...
                p.restore_rate_main_Nmps*dt,p.restore_rate_aux_Nmps*dt);
            o.Tm_cmd_Nm=s.cmd_main_Nm; o.Ta_cmd_Nm=s.cmd_aux_Nm;
            if upstreamUsable && abs(s.cmd_main_Nm-u.Tm_request_Nm)<=p.restore_torque_tol_Nm && ...
                    abs(s.cmd_aux_Nm-u.Ta_request_Nm)<=p.restore_torque_tol_Nm
                s.phase=6;
            end
        else
            s.cmd_main_Nm=ramp(s.cmd_main_Nm,u.Tm_request_Nm,p.restore_rate_main_Nmps*dt);
            s.cmd_aux_Nm=ramp(s.cmd_aux_Nm,u.Ta_request_Nm,p.restore_rate_aux_Nmps*dt);
            o.Tm_cmd_Nm=s.cmd_main_Nm; o.Ta_cmd_Nm=s.cmd_aux_Nm;
            if abs(s.cmd_main_Nm-u.Tm_request_Nm)<=p.restore_torque_tol_Nm && ...
                    abs(s.cmd_aux_Nm-u.Ta_request_Nm)<=p.restore_torque_tol_Nm
                s.phase=6;
            end
        end
    case 6
        o.mode_to_P1C0=s.target_mode;
        o.Tm_cmd_Nm=u.Tm_request_Nm; o.Ta_cmd_Nm=u.Ta_request_Nm;
    case 7
        o.mode_to_P1C0=0; o.shift_enable=0;
        o.Tm_cmd_Nm=0; o.Ta_cmd_Nm=0;
end
o.phase=s.phase; o.fault=s.fault;
end

function timeout=mode_sync_timeout(p,target_mode)
timeout=p.sync_timeout_s;
if ismember(target_mode,[3 4]), timeout=p.tc_sync_timeout_s; end
end

function y=ramp(x,target,max_step)
y=x+min(max(target-x,-max_step),max_step);
end

function [m,a]=blend(m,a,tm,ta,stepM,stepA)
% a38: one common fraction toward (tm,ta) that respects both restore rates.
dm=tm-m; da=ta-a;
f=1;
if abs(dm)>stepM, f=min(f,stepM/abs(dm)); end
if abs(da)>stepA, f=min(f,stepA/abs(da)); end
m=m+f*dm; a=a+f*da;
end

