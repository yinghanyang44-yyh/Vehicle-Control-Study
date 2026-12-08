function D=p0_mf_domain(v,extra,time_s,C)
% MF support is conditioned on constitutive contact Fz/Fy from one packet.
% v retains relaxed body-applied Fx/Fy and external FNormal independently.
blank=struct('kind','NOT_CHECKED_INVALID_LOAD_OR_INITIALIZATION','passed',false);
template=struct('valid',false,'time_s',time_s,'Fz_N',0,'Fy_query_N',0,'Fx_max_N',0, ...
 'witness',[],'support_points',[],'source',C.source,'reason','INITIAL_OR_OUTSIDE_SOURCE_DOMAIN','native_proof',blank, ...
 'rhoz_range_m',[],'max_conditioned_Fz_residual_N',0);
D=repmat(template,1,4);assert(numel(extra)==C.feedback.extra_width,'U13:MFActualFeedbackWidth');
for j=1:4
 [state,raw,binding]=p0_mf_packet_read(extra,j,C,time_s);
 fz=raw.raw_Fz;fy=raw.raw_Fy;gamma=state.Gamma;re=raw.raw_Re;p=C.wheel{j}.parameters;
 D(j).Fz_N=fz;D(j).Fy_query_N=fy;
 D(j).native_proof.contact_binding=binding;
 if ~all(isfinite([fz fy gamma re state.Vx raw.raw_Kappa raw.raw_Alpha]))||fz<p.FZMIN||fz>p.FZMAX||re<=0|| ...
   gamma<p.CAMMIN||gamma>p.CAMMAX|| ...
   raw.raw_Kappa<p.KPUMIN||raw.raw_Kappa>p.KPUMAX||raw.raw_Alpha<p.ALPMIN||raw.raw_Alpha>p.ALPMAX
  continue
 end
 assert(strcmp(C.regime,'hard_reference'),'U13:SoftBackendUnavailable');
 [U,proof]=p0_mf_packet_state(extra,j,C,time_s);
 assert(isequal(state,U)&&isequal(binding,proof.contact_binding)&& ...
  isequal(proof.native(1:3),binding.contact_FxFyFz_N)&& ...
  isequal(proof.contact_binding.source_time_s,time_s)&&proof.contact_binding.project_wheel==j, ...
  'U13:MFContactSourceAlignment','Wheel%d capability must use the same original contact channel, packet time and source-proven wheel lane as the native proof.',j);
 assert(all(abs(proof.queried(2:3)-[fy fz])<=1e-6),'U13:MFNativeContactAlignment', ...
  'Wheel%d queried constitutive Fy/Fz must agree with the actual same-packet native contact outputs within the original1e-6N gate.',j);
 wheelTimer=tic;r14_live_progress('phase',struct('name',sprintf('mf_wheel%d_support_enter',j)));
 D(j)=p0_mf_support(U,fy,fz,re,C.wheel{j},C,time_s,proof);
 r14_live_progress('timing',struct('name',sprintf('mf_wheel%d_support',j),'wall_s',toc(wheelTimer)));
 r14_live_progress('phase',struct('name',sprintf('mf_wheel%d_support_leave',j)));
end
end
