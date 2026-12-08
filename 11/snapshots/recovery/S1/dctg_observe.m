function Y=dctg_observe(k,U,P,z)
% The only online adapter; consumes the packets already sampled by SID168.
% No scenario label, ground truth, vendor Ft or future sample is an input.
Y.tick=k;Y.driver=U.driver_packet;Y.yaw_rate_radps=U.vehicle(3);
[~,~,~,Y.motion]=m1_recovery_s12(U);
Y.brake_request_Nm=reshape(U.brake_request_Nm,1,4);
Y.intent_N=U.Fx_req_N;Y.mass_kg=P.direct_mass_kg;Y.radius_m=P.radius_m;
Y.omega_radps=reshape(U.vehicle(8:11),1,4);
Y.omega_sample_500us=2*k-2;
Y.hardware_sample_1ms=k-1;
Y.front=struct('valid',false,'cap_valid',false,'gear_actual',NaN,'shift_active',NaN, ...
    'local_schedule',NaN,'shift_target',NaN,'shift_progress',NaN,'ratio_blend',NaN,'shift_factor',NaN, ...
    'gain',NaN,'source_actual_Nm',[NaN NaN],'engine_cap_Nm',NaN,'p2_cap_Nm',NaN, ...
    'p2_regen_cap_Nm',NaN,'shaft_speed_model_radps',NaN,'actual_Nm',NaN, ...
    'p2_dc_remaining_W',NaN,'p2_dc_W',NaN);
a=U.front_sample;
if k>0 && isstruct(a) && isfield(a,'tick') && a.tick==k-1 && ...
        a.gear==U.front.gear_actual && a.shift==U.front.shift_active
    f=Y.front;f.valid=U.front.valid && a.valid==1 && a.enable==1;
    f.cap_valid=a.cap_valid==1;
    if isfield(a,'local_schedule'),f.local_schedule=a.local_schedule;end
    f.gear_actual=a.gear;f.shift_active=a.shift;f.shift_target=a.inflight_target;
    f.shift_progress=a.shift_progress;f.ratio_blend=a.ratio;f.shift_factor=a.shift_factor;
    f.gain=a.ratio*a.shift_factor*P.modules.F1.Transmission.DriveEfficiency;
    f.source_actual_Nm=reshape(a.source_actual,1,2);f.actual_Nm=a.actual;
    if f.cap_valid
        f.engine_cap_Nm=a.engine_cap;f.p2_cap_Nm=a.p2_cap;
        if isfield(a,'p2_regen_cap'),f.p2_regen_cap_Nm=a.p2_regen_cap;end
    end
    f.shaft_speed_model_radps=a.p2_omega;f.p2_dc_remaining_W=a.p2_dc_remaining_W;
    if isfield(a,'p2_dc_W'),f.p2_dc_W=a.p2_dc_W;end
    Y.front=f;
end
Y.halfshaft_Nm=nan(1,4);
if isfield(U,'dctg_axle_tap') && k>0
    tap=U.dctg_axle_tap;aligned=abs(tap(1,:)-(k-1)*.001)<1e-10;
    Y.halfshaft_Nm(aligned)=tap(2,aligned);
end
r=U.rear;p=U.d1.protection7(:);x=U.d1.native26(:);
Y.rear=struct('phys_actual',r.actual_PHYS,'phase',r.transaction_phase, ...
    'busy',r.transition_busy,'accepted',r.transaction_accepted,'ack',r.synchronizer_ACK, ...
    'ready',r.physical_confirmed && r.ready_to_apply,'can_request',r.can_request, ...
    'fault',r.fault,'timeout',r.timeout,'source_actual_Nm',[r.main_actual_Nm r.aux_actual_Nm], ...
    'halfshaft_Nm',([r.actual_wheel_Nm-r.actual_delta_Nm r.actual_wheel_Nm+r.actual_delta_Nm])/2, ...
    'restored_cap_Nm',r.restored_wheel_cap_Nm,'last_final_cmd_Nm',p(3:4)', ...
    'drive_caps_Nm',x(15:16)','regen_caps_Nm',-abs(x(23:24))', ...
    'omega_native_radps',x(11:12)','source_valid',x(10)==1,'protection_valid',p(7)==1, ...
    'drive_allocated_W',p(1),'regen_allocated_W',p(2),'bus_V',p(5:6)');
Y.rear.aux_relative_radps=P.D1.V.k_aux*(-P.D1.V.l*Y.omega_radps(3)+P.D1.V.g*mean(Y.omega_radps(3:4)));
Y.halfshaft_Nm(3:4)=Y.rear.halfshaft_Nm;
Y.rear.TR_max_Nm=nan(1,4);Y.rear.dT_max_Nm=nan(1,4);
if p(7)==1 && x(10)==1 && k>0
    driveV=dctg_drive_envelope(P.D1.V);
    for mode=unique([2 4 r.actual_PHYS])
        if ~ismember(mode,1:4),continue,end
        E=d1_live_rear_request(driveV,[0;0;mode;0;0],x,Y.omega_radps(3:4),p,P.D1.grade);
        if ~E.valid,continue,end
        rows=E.capability_rows;positive=rows.A(:,2)>0;
        if any(positive),Y.rear.TR_max_Nm(mode)=min(rows.b(positive)./rows.A(positive,2));end
        if mode~=4,Y.rear.dT_max_Nm(mode)=0;else
            % Pure delta section at zero sum only. The simultaneous request is
            % subsequently checked against every signed row for the actual mode.
            nz=abs(rows.A(:,3))>0;
            if any(nz),Y.rear.dT_max_Nm(mode)=min(rows.b(nz)./abs(rows.A(nz,3)));end
        end
        if mode==r.actual_PHYS
            if isfield(r,'allocation_follows_source') && r.allocation_follows_source && r.transaction_phase==0
                Y.rear.restored_cap_Nm=Y.rear.TR_max_Nm(mode);
            end
            Y.rear.rows_A=rows.A(:,2:3);Y.rear.rows_b=rows.b;
        end
    end
end
Y.hv=struct('valid',U.hv.valid,'vdc_V',U.hv.Vdc_V,'soc',U.hv.SOC, ...
    'P_batt_drive_avail_W',U.hv.drive_power_W,'P_batt_regen_avail_W',NaN, ...
    'P_dc_main_W',NaN,'P_dc_aux_W',NaN,'P_dc_p2_W',Y.front.p2_dc_W);
if isstruct(a) && isfield(a,'hv_snapshot') && a.tick==k-1
    hv=a.hv_snapshot;Y.hv.P_batt_regen_avail_W=hv(1);
    Y.hv.P_dc_main_W=hv(2);Y.hv.P_dc_aux_W=hv(3);
end
if k==0
    Y.omega_radps(:)=NaN;Y.rear.source_valid=false;Y.rear.protection_valid=false;
    Y.rear.halfshaft_Nm(:)=NaN;Y.hv.valid=false;
end
Y.ground=dctg_ground(k,z);
Y.map=struct('Fx_max_N',nan(1,4),'valid',false(1,4),'sample_500us',nan(1,4), ...
    'regime',{cell(1,4)},'fault',{cell(1,4)});
% Native 9d509a9a has a legacy SC2D domain; only an identified #71
% emission qualifies. No field from the legacy host stands in for TinyMLP.
if isfield(U,'capability_71')
    C=U.capability_71;
    assert(strcmp(C.network_sha256,'575cb00b99c7224df4bc5eb7584af12f64fd3e4677c9e43c16f87a31f9f11def'),'DCTG:MapBinding')
    for i=1:4
        stamp=C.sample_500us(i);Y.map.regime{i}=C.regime{i};Y.map.fault{i}=C.fault(i);
        if k>0 && ismember(stamp,[2*k-2,2*k-1]) && C.valid(i) && C.fault(i)==0 && ...
                C.speed_mps(i)>2 && isfinite(C.Fx_max_N(i)) && C.Fx_max_N(i)>=0
            Y.map.sample_500us(i)=stamp;Y.map.Fx_max_N(i)=C.Fx_max_N(i);Y.map.valid(i)=true;
        end
    end
end
end
