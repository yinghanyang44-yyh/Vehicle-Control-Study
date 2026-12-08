function [frame,handback]=authority_tick(k,U,P,previous,cached)
% Called once per SID168 release, after the physical feedback adapter.
persistent owner prevWheel prevBrake prevTick terrainEnabled terrainRoot dctgState
if k==0
    dctgState=[];
    if ~isfield(P,'dctg'),owner=py.recovery_owner.Owner();end
    prevWheel=nan(4,1);prevBrake=NaN;prevTick=-2;
    terrainEnabled=strcmp(getenv('RECOVERY_TERRAIN_CAPTURE'),'1');
    if terrainEnabled
        terrainRoot=getenv('RECOVERY_TERRAIN_ROOT');
        assert(isfolder(terrainRoot),'RecoveryTerrain:Source');
        if isfield(P,'direct_terrain_root')
            [found,location]=fileattrib(char(P.direct_terrain_root));
            assert(found && strcmpi(location.Name,terrainRoot),'RecoveryTerrain:Source');
        end
    end
end
d=U.driver_packet;r=U.rear;f=U.front;
y=struct('k',k,'driver_tick',NaN,'enable',NaN,'auto',NaN,'success',NaN, ...
    'veto',NaN,'direction',NaN,'intent',NaN);
fields={'driver_tick','Recovery_Enable','automatic_source','auto_success','hmi_off_veto','gear_dir','Fx_req_N'};
dest={'driver_tick','enable','auto','success','veto','direction','intent'};
for i=1:numel(fields)
    if isstruct(d) && isfield(d,fields{i}),y.(dest{i})=double(d.(fields{i}));end
end
y.brake=max(U.brake_request_Nm);y.bus_intent=U.Fx_req_N;
y.hv_valid=double(U.hv.valid);y.fault=double(r.fault || r.timeout);
y.mss_phase=r.transaction_phase;y.ready=double(r.physical_confirmed && r.ready_to_apply);
y.busy=double(r.transition_busy);y.accepted=double(r.transaction_accepted);
y.can_request=double(r.can_request);y.mode=r.actual_PHYS;y.shift=f.shift_active;
a=U.front_sample;y.gear=NaN;y.front_valid=0;y.front_gain=NaN;y.radius=P.radius_m;
y.inflight_target=NaN;y.shift_progress=NaN;
y.actual=[NaN NaN r.main_actual_Nm r.aux_actual_Nm];
if isstruct(a) && isfield(a,'source_actual') && a.tick==k-1 && a.gear==f.gear_actual && a.shift==f.shift_active
    y.inflight_target=a.inflight_target;y.shift_progress=a.shift_progress;
    y.gear=a.gear;y.actual(1:2)=a.source_actual(:)';
    y.front_gain=a.ratio*a.shift_factor*P.modules.F1.Transmission.DriveEfficiency;
    y.front_valid=double(f.valid && a.valid==1 && a.cap_valid==1 && a.enable==1);
end
y.front=f.actual_Nm;y.rear=r.actual_wheel_Nm;y.delta=r.actual_delta_Nm;
V=P.D1.V;w=U.vehicle(8:11);y.wheel_speed=mean(w(3:4));
common=-V.g*y.wheel_speed;carrier=-V.l*w(3);
y.relative=(1+V.k_aux)*carrier-V.k_aux*common-carrier;
% Candidate numerical tolerances for zero delta/shaft, separately configurable.
y.delta_eps=1;y.source_eps=1;
if isfield(P,'direct_delta_eps_Nm'),y.delta_eps=P.direct_delta_eps_Nm;end
if isfield(P,'direct_source_eps_Nm'),y.source_eps=P.direct_source_eps_Nm;end
assert(all(isfinite([y.delta_eps y.source_eps])) && min(y.delta_eps,y.source_eps)>=0,'Direct:ReadbackTolerance');
[accel,known,~,motion]=m1_recovery_s12(U);
y.cg8_mode='';
if isfield(P,'direct_cg8_ceiling')
    y.cg8_mode=char(P.direct_cg8_ceiling);
    assert(ismember(string(y.cg8_mode),["GAP","DRIVER"]) && ~isfield(P,'direct_policy'),'Direct:CG8Config');
end
if isfield(P,'grade08_profile'),y.profile=P.grade08_profile;end
y.terrain=[];
readCuts=~isempty(y.cg8_mode) && (previous==1 || (y.enable==1 && y.auto==1));
terrainRead=[];dctgGround=[];
if terrainEnabled
    assert(~isfield(U,'terrain') && ~isfield(P,'direct_terrain_reader'), ...
        'RecoveryTerrain:MultipleInputs','Expected the native capture as the only terrain producer.');
    use='NORMAL_SHADOW';
    if previous~=0,use='RECOVERY';end
    terrainRead=struct('tick_1ms',k,'use',use,'valid_snapshot',false, ...
        'sample_500us',nan(1,4),'reaction_sample_500us',nan(1,4), ...
        'domain_code',nan(1,4),'probe_valid',false(1,4),'reaction_valid',false(1,4));
    try
        z=recovery_terrain_control(k,nan(1,4),use,terrainRoot,'R1');
        assert(z.tick_1ms==k,'RecoveryTerrain:ControlClock');
        if isfield(P,'dctg'),dctgGround=z;end
        terrainRead.valid_snapshot=true;
        terrainRead.sample_500us=z.sample_500us;
        terrainRead.reaction_sample_500us=z.reaction_sample_500us;
        terrainRead.domain_code=z.domain_code;
        terrainRead.probe_valid=z.probe_valid;
        terrainRead.reaction_valid=z.reaction_valid;
        if readCuts
            % On an AUTO entry, use the same observation for the cut in the
            % owner exchange. The NORMAL_SHADOW read never issues requests.
            stamp=z.sample_500us;stamp(~z.probe_valid)=NaN;
            y.terrain=struct('tick_1ms',k,'use','RECOVERY', ...
                'reaction_q_N',z.reaction_q_N,'reaction_sample_500us',z.reaction_sample_500us, ...
                'forward_probe_limit_Nm',z.forward_probe_limit_Nm,'forward_probe_sample_500us',stamp, ...
                'reaction_valid',z.reaction_valid,'probe_valid',z.probe_valid);
        elseif previous==1 && isfield(P,'direct_policy')
            z.use='RECOVERY';y.terrain=z;
        end
    catch ME
        y.terrain_error=ME.identifier;
    end
elseif readCuts || (previous==1 && isfield(P,'direct_policy'))
    if ~isfield(U,'terrain') && isfield(P,'direct_terrain_root')
        try
            % #27 numerical CONTROL packet has fixed FL/FR/RL/RR columns.
            profile='R1';if readCuts,profile='CG8';end
            z=recovery_terrain_control(k,nan(1,4),'RECOVERY',P.direct_terrain_root,profile);
            z.use='RECOVERY';U.terrain=z;
        catch ME
            y.terrain_error=ME.identifier;
        end
    elseif ~isfield(U,'terrain') && isfield(P,'direct_terrain_reader')
        try
            U.terrain=P.direct_terrain_reader(k);
        catch ME
            y.terrain_error=ME.identifier;
        end
    end
    if isfield(U,'terrain') && isstruct(U.terrain) && isscalar(U.terrain) && ...
            all(isfield(U.terrain,{'tick_1ms','use'})) && ...
            U.terrain.tick_1ms==k && strcmp(U.terrain.use,'RECOVERY')
        y.terrain=U.terrain;
    end
end
if readCuts
    y.speed_mps=motion.speed_mps;y.accel_mps2=accel;y.motion_tick=motion.sample_tick;
    y.mass_kg=P.direct_mass_kg;y.p2_cap=NaN;y.engine_cap=NaN;y.front_cap=NaN;
    y.w=w(:)';y.grade=char(P.D1.grade);y.wheel_accel=nan(1,4);y.prior_published=nan(1,3);
    if prevTick==k-1,y.wheel_accel=y.radius*(w(:)'-prevWheel(:)')/P.Ts;end
    if isstruct(cached) && isfield(cached,'schedule') && cached.schedule(1)==k-1
        prior=cached.O;
        y.prior_published=[prior.front_axle_request_Nm prior.rear_axle_request_Nm prior.DeltaT_rear_Nm];
    end
    y.p2_omega=NaN;y.p2_dc_remaining_W=NaN;
    y.p2_eff=P.modules.F1.P2.DriveEfficiency;y.rear_dc_eff=V.request_protection.etaElectrical;
    y.rear_cap=NaN;y.rear_cut_label='UNKNOWN';
    if y.front_valid && isfield(a,'p2_cap')
        y.p2_cap=a.p2_cap;y.engine_cap=a.engine_cap;y.front_cap=a.available;
        y.p2_omega=a.p2_omega;y.p2_dc_remaining_W=a.p2_dc_remaining_W;
    end
    if y.ready && ~y.busy && ismember(y.mode,[1 2]) && y.hv_valid
        % Intersect existing linear guard rows with delta=0, in actual mode.
        z=d1_live_rear_request(V,[0;0;y.mode;0;0],U.d1.native26,w(3:4),U.d1.protection7,P.D1.grade);
        if z.valid
            rows=z.capability_rows;
            active=find(rows.A(:,2)>0);
            [bound,j]=min(rows.b(active)./rows.A(active,2));
            y.rear_cap=min(bound,r.restored_wheel_cap_Nm);
            y.rear_cut_label=rows.labels{active(j)};
            if y.rear_cap<bound,y.rear_cut_label='MSS_RESTORE';end
        end
    end
end
y.h1=double(known && motion.speed_mps>=1/3.6 && accel>=-.2);
y.h2=0; resistance=NaN; handbackCapacity=NaN;
% #80 straight, consecutive, unbraked wheel-plane torque/encoder estimate.
valid=known && y.h1 && y.ready && y.hv_valid && y.front_valid && ...
    U.d1.protection7(7)==1 && U.vehicle(70)==1 && prevTick==k-1 && ...
    all(isfinite([w;prevWheel])) && prevBrake==0 && y.brake==0 && ...
    abs(U.vehicle(3))<=.1 && abs(d.steer_intent_rad)<=1e-6;
if valid
    shaft=[repmat(y.front/2,2,1);(y.rear-y.delta)/2;(y.rear+y.delta)/2];
    q=(shaft-[3.37;3.37;3.45;3.45].*(w-prevWheel)/P.Ts)/y.radius;
    resistance=sum(q)-P.direct_mass_kg*accel;
    frontLower=min(max(0,f.available_Nm)/y.radius,2*max(0,min(q(1:2))));
    rearLower=min(max(0,r.restored_wheel_cap_Nm)/y.radius,2*max(0,min(q(3:4))));
    handbackCapacity=frontLower+rearLower;
    if isfield(P,'grade08_profile')
        handbackCapacity=min(handbackCapacity,max(0,min(y.intent,y.bus_intent)));
    end
    margin=max(.03*2*5462.44476163372,19.1/y.radius);
    y.h2=double(isfinite(resistance) && resistance<=handbackCapacity-margin);
end
prevTick=k;prevWheel=w;prevBrake=y.brake;
if isfield(P,'dctg')
    Y=dctg_observe(k,U,P,dctgGround);
    Y.h1=y.h1;Y.h2=y.h2;Y.h3=y.ready && ~y.shift && ~y.busy && ~y.accepted && y.mss_phase==0;
    if isstruct(cached) && isfield(cached,'schedule') && cached.schedule(1)==k-1 && ~isempty(dctgState)
        last=cached.O;tr=last.rear_axle_request_Nm;dt=last.DeltaT_rear_Nm;
        dctgState.wheel=[repmat(last.front_axle_request_Nm/2,1,2) (tr-dt)/2 (tr+dt)/2];
    end
    [frame,dctgState]=dctg_tick(Y,dctgState,P.dctg);
else
proposal='null';
if previous==1 && y.driver_tick==k && y.veto==0 && y.brake<=1 && ...
        y.direction==1 && y.bus_intent>0 && isfield(P,'direct_policy')
    try
        y.entry_tick=double(owner.entry);
        y.entry_source_Nm=cellfun(@double,cell(owner.entry_sources));
        y.entry_gear=double(owner.entry_gear);
        q=P.direct_policy(y);
        assert(isnumeric(q)&&isreal(q)&&numel(q)==6);
        proposal=jsonencode(q(:)');
    catch
        proposal='[null,null,null,null,null,null]';
    end
end
frame=jsondecode(char(owner.exchange(jsonencode(y),proposal)));
end
frame.shaft=frame.shaft(:);frame.wheel=frame.wheel(:);handback=frame.handback;
frame.actual_source_Nm=y.actual(:);frame.measured_front_rear_delta=[y.front;y.rear;y.delta];
frame.delivered_front_wheel_Nm=y.front;frame.delivered_rear_wheel_Nm=y.rear;frame.delivered_dT_Nm=y.delta;
frame.front_sample_tick=NaN;if isstruct(a) && isfield(a,'tick'),frame.front_sample_tick=a.tick;end
frame.hardware_tick=k-1;frame.front_source_valid=logical(y.front_valid);frame.hv_valid=logical(y.hv_valid);frame.measured_gear=y.gear;frame.measured_mode=y.mode;
frame.previous_final_p2_Nm=NaN;
if y.front_valid && isfield(a,'p2_request'),frame.previous_final_p2_Nm=a.p2_request;end
if ~isempty(terrainRead),frame.terrain_read=terrainRead;end
if isfield(y,'terrain_error'),frame.terrain_error=y.terrain_error;end
frame.driver=struct('tick',y.driver_tick,'auto',y.auto,'enable',y.enable,'success',y.success, ...
    'veto',y.veto,'direction',y.direction,'intent_N',y.intent,'brake_request_Nm',U.brake_request_Nm);
frame.h1=y.h1;frame.h2=y.h2;frame.h3=double(y.ready && ~y.shift && ~y.busy && ~y.accepted && y.mss_phase==0);
frame.phase_actual=r.transaction_phase;frame.ack_actual=r.synchronizer_ACK;
frame.resistance_N=resistance;frame.handback_capacity_N=handbackCapacity;
end
