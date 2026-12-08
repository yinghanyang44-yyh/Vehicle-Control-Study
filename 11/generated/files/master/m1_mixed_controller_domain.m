function [domain,S,audit]=m1_mixed_controller_domain(t,~,~,packet,P,S)
% Use the delayed, actually applied per-wheel contact on both surfaces.
% The capacity below is an engineering reference. SC2D-TYC is shadow only.
if isempty(S),S=struct('instances',[],'control_cap_N',zeros(4,1),'observed_prev',false(1,4));end
s=max(0,t-P.Ts);
d=struct('valid',false,'time_s',s,'Fz_N',0,'Fy_query_N',0,'Fx_max_N',0, ...
    'witness',[],'support_points',[],'source','M1_APPLIED_MIXED_CONTACT', ...
    'reason','CONTACT_PACKET_NOT_READY','native_proof',struct('passed',false), ...
    'rhoz_range_m',[],'max_conditioned_Fz_residual_N',0,'capability_valid',false, ...
    'use_sc2dtyc',false,'control_path','REFERENCE','fault','CONTACT_PACKET_NOT_READY', ...
    'force_basis','NET','native_kappa',0,'Fn_terrain_N',0,'v_tangent_mps',0);
domain=repmat(d,1,4);
audit=struct('status','M1_SHADOW_AWAITING_APPLIED_CONTACT','host_time_s',t);
if t<P.Ts,return,end
assert(isequal(size(packet),[23 4])&&all(isfinite(packet),'all'), ...
    'M1:MixedObservationInterface','Expected a finite 23-by-4 native packet.');
% The tire publishes its prior completed 500 us capture into a 1 ms hold.
% Use the source timestamp carried by the packet, within the existing age contract.
s=packet(1,1);
assert(all(abs(packet(1,:)-s)<1e-10)&&s<=t+1e-10&&s>=t-P.Ts-1e-9, ...
    'M1:MixedObservationClock','Control tick %.9g s received contact ticks %s.',t,mat2str(packet(1,:)));
map=m1_mixed_observation('read',s);
assert(~isempty(map),'M1:MixedObservationSource','Missing applied contact owner at %.9g s.',s);
soft=logical(map(1:4));mu=map(5:8);
terrain=repmat({'PAVEMENT'},1,4);terrain(soft)={'SOFT_SOIL'};
ref=P.D1.mixed_reference;
for i=1:4
    fz=packet(14,i);fy=packet(13,i);r=packet(19,i);
    loaded=packet(22,i)==1&&fz>0&&r>0;
    d.time_s=s;d.Fz_N=fz;d.Fy_query_N=fy;d.native_proof.passed=true;
    d.native_kappa=packet(20,i);d.Fn_terrain_N=fz;d.v_tangent_mps=packet(4,i);
    d.valid=loaded;d.capability_valid=loaded;d.fault='NONE';
    if soft(i)
        d.source='M1_TMRW_STRAIGHT_REFERENCE';
        % Below the first measured load, taper the reference to zero;
        % above the measured range, hold the last tabulated capacity.
        peak=interp1([0;ref.load_N(:)],[0;ref.longitudinal_N(:)], ...
            min(ref.load_N(end),max(0,fz)),'linear');
    else
        d.source='M1_MF_ROUTE_MU_REFERENCE';
        peak=mu(i)*max(0,fz);
    end
    d.Fx_max_N=sqrt(max(0,peak^2-fy^2))*double(loaded);
    d.reason='APPLIED_CONTACT_ENGINEERING_REFERENCE';
    if ~loaded,d.fault='CONTACT_UNLOADED';d.reason=d.fault;end
    domain(i)=d;
    om=packet(2,i);
    torque=packet(10,i)+packet(11,i)-P.TMRW.rotational_damping_Nms(i)*om;
    meas(i)=struct('Fz_N',fz,'vx_mps',packet(4,i),'om_radps',om, ... %#ok<AGROW>
        'om_dot_radps2',packet(3,i),'alpha_rad',packet(21,i),'kappa',packet(20,i), ...
        'T_Nm',torque,'T_brake_Nm',0,'Fx_net_N',packet(12,i),'MyRR_Nm',packet(18,i), ...
        'Fy_query_N',fy,'t_s',s,'valid',loaded,'force_basis','NET');
end
ctx=struct('t_s',t,'dt',P.Ts,'terrain_class',{terrain},'Fy_req',[meas.Fy_query_N]', ...
    'applied_prev_N',[meas.T_Nm]'./packet(19,:).','mode','2D','require_channel_timestamp',true, ...
    'fx_max_passthrough',[domain.Fx_max_N]','fx_max_passthrough_valid',[domain.valid]');
try
    [shadow,S.instances]=tmrw_sc2dtyc_step(meas,ctx,P.SC2DTYC.wheel_parameters,S.instances);
    audit=struct('status','M1_SC2DTYC_SHADOW_ONLY','host_time_s',t,'source_time_s',s, ...
        'adapter',shadow,'measurement',meas);
    estimate=[shadow.wheels.Fx_max_N];
    valid=double([shadow.wheels.capability_valid]);
catch ME
    audit=struct('status','M1_SC2DTYC_SHADOW_ERROR','host_time_s',t,'source_time_s',s, ...
        'identifier',ME.identifier,'message',ME.message);
    estimate=nan(1,4);valid=zeros(1,4);
end
h=fopen(fullfile(P.TMRW.evidence_dir,'M1_SC2DTYC_SHADOW_1MS.f64'),'a','ieee-le');assert(h>=0);
close=onCleanup(@()fclose(h));
fwrite(h,[t s double(soft) estimate valid],'double');
end
