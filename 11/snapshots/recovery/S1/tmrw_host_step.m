function [domain,S,audit]=tmrw_host_step(t,packet,P,S)
% Actual delayed native contact packet -> frozen capability -> same MCQP-C.
if isempty(S),S=struct('instances',[],'control_cap_N',zeros(4,1),'observed_prev',false(1,4));end
assert(isequal(size(packet),[23 4]));
blank=struct('valid',false,'time_s',max(0,t-P.Ts),'Fz_N',0,'Fy_query_N',0,'Fx_max_N',0, ...
 'witness',[],'support_points',[],'source','ORIGINAL_TMRW_STI','reason','CONTACT_PACKET_NOT_READY', ...
 'native_proof',struct('kind','ORIGINAL_STI_WC_PACKET','passed',false), ...
 'rhoz_range_m',[],'max_conditioned_Fz_residual_N',0,'capability_valid',false, ...
 'force_basis','NET','Rc_N',0,'rc_pred_N',NaN,'rc_native_N',NaN,'qp_force_offset_N',0, ...
 'qp_radius_m',P.radius_m,'qp_inertia_force_N',0,'rise_limit_owner','SC2D_TYC_ADAPTER', ...
 'control_path','INVALID','fault','CONTACT_PACKET_NOT_READY','use_sc2dtyc',false,'lateral_capacity_N',NaN, ...
 'signed_reference_qualified',false,'rc_semantics','LEGACY_NONNEGATIVE_RESISTANCE','native_kappa',NaN,'Fn_terrain_N',NaN,'v_tangent_mps',NaN);
domain=repmat(blank,1,4);audit=struct('status','CONTACT_PACKET_NOT_READY','host_time_s',t, ...
 'source_time_s',packet(1,:),'single_torque_owner','MCQP-C','physical_single_Rc_application_verified',false);
if t<P.Ts||any(packet(22,:)<.5)||any(packet(14,:)<=0)
 tmrw_log_controller_feedback(t,domain,P);return
end
assert(all(isfinite(packet),'all')&&all(packet(1,:)<=t+1e-10)&&all(t-packet(1,:)<=P.Ts+1e-9));
for i=1:4
 r=packet(19,i);omega=packet(2,i);br=P.TMRW.rotational_damping_Nms(i);
 % Signed actual clutch reaction is included once; damping belongs to this
 % wheel ODE. No planned force or commanded motor torque enters observation.
 torque=packet(10,i)+packet(11,i)-br*omega;
 m=struct('Fz_N',packet(14,i),'vx_mps',packet(4,i),'om_radps',omega, ...
  'om_dot_radps2',packet(3,i),'alpha_rad',packet(21,i),'kappa',packet(20,i), ...
  'T_Nm',torque,'T_brake_Nm',0,'Fx_net_N',packet(12,i),'MyRR_Nm',packet(18,i), ...
  'Fy_query_N',packet(13,i),'t_s',packet(1,i),'valid',true,'force_basis','NET');
 if i==1,meas=repmat(m,1,4);else,meas(i)=m;end
 assert(abs(packet(18,i)-packet(16,i)-r*packet(12,i))<1e-8);
end
ctx=struct('t_s',t,'dt',P.Ts,'terrain_class',{{'SOFT_SOIL','SOFT_SOIL','SOFT_SOIL','SOFT_SOIL'}}, ...
 'Fy_req',[meas.Fy_query_N]','applied_prev_N',[meas.T_Nm]'./packet(19,:).','mode','2D','require_channel_timestamp',true);
[h,S.instances]=tmrw_sc2dtyc_step_4x1_candidate(meas,ctx,P.SC2DTYC.wheel_parameters,S.instances);
audit.status='NATIVE_CONTACT_FEEDBACK';audit.adapter=h;audit.measurement=meas;
audit.physical_single_Rc_application_verified=true;
if strcmp(getenv('TMRW_CONTINUITY'),'1'),tmrw_certification_receipt(t,meas,h,P);end
for i=1:4
 z=h.wheels(i);a=h.instances{i};d=domain(i);
 d.time_s=meas(i).t_s;d.Fz_N=meas(i).Fz_N;d.Fy_query_N=meas(i).Fy_query_N;
 d.native_kappa=meas(i).kappa;
 global TMRW_TERRAIN_FN_HISTORY
 if ~isempty(TMRW_TERRAIN_FN_HISTORY)
  % Terrain-normal force of the same native sample (exact time match only, else NaN = fail-closed).
  row=find(abs(TMRW_TERRAIN_FN_HISTORY(:,1)-packet(1,i))<1e-12,1,'last');
  if ~isempty(row),d.Fn_terrain_N=TMRW_TERRAIN_FN_HISTORY(row,1+i);d.v_tangent_mps=TMRW_TERRAIN_FN_HISTORY(row,5+i);end
 end
 d.rc_pred_N=a.rc_pred_N(1);d.rc_native_N=a.rc_native_N(1);d.lateral_capacity_N=a.ay_N(1);
 d.native_proof.passed=true;d.capability_valid=logical(z.capability_valid);
 d.Fx_max_N=max(0,z.Fx_max_N);d.reason=z.note;d.fault='NONE';
 conflict=strcmp(a.pipeline.q_source{1},'CONFLICT')||a.pipeline.q_stale(1);
 if conflict
  d.Fx_max_N=0;d.fault='Q_MEASUREMENT_CONFLICT';d.reason=d.fault;
 elseif z.capability_valid&&strcmp(z.regime,'OBSERVED')
  signed=tmrw_signed_reference_gate(t,packet(:,i),a,z,P);
  if isfinite(d.rc_native_N)&&(d.rc_native_N>=-1e-9||signed.passed)
   d.valid=true;d.use_sc2dtyc=true;d.control_path='OBSERVED';
   d.Rc_N=max(0,d.rc_native_N);
   if signed.passed
    d.Rc_N=d.rc_native_N;d.signed_reference_qualified=true;d.rc_semantics=signed.semantics;
   end
   J=P.SC2DTYC.wheel_parameters{i}.J;
   d.qp_inertia_force_N=J*meas(i).om_dot_radps2/packet(19,i);
   d.qp_force_offset_N=-d.Rc_N-d.qp_inertia_force_N;
  else
   d.Fx_max_N=0;d.fault='NATIVE_RESISTANCE_SIGN_UNQUALIFIED';
  end
 elseif strcmp(z.regime,'LOW_SPEED_PROVISIONAL')
  % Existing frozen low-speed takeover: permissive, explicitly uncertified.
  d.valid=true;d.control_path='LOW_SPEED_PROVISIONAL';d.reason='FROZEN_PERMISSIVE_CAP_NOT_CERTIFIED_SOIL_CAPACITY';
 end
 domain(i)=d;
end
if ~all([domain.valid])
 keep=false(1,4);
 if isfield(P,'S1_AXLE_LOCAL')&&P.S1_AXLE_LOCAL
  gate=mcqp_domain_partition(domain,P,t);
  if gate.local_active,keep=repelem(gate.usable_axes,2);end
 end
 for i=1:4,if ~keep(i)&&~isempty(S.instances{i}),S.instances{i}.chan.fx_cmd(:)=0;end,end
end
tmrw_log_controller_feedback(t,domain,P);
end
