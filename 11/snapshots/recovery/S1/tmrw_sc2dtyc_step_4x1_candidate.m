function [host,state]=tmrw_sc2dtyc_step_4x1_candidate(meas,ctx,wheelParameters,state)
%TMRW_SC2DTYC_STEP_4X1_CANDIDATE  Single-lane (4x1) equivalent of tmrw_sc2dtyc_step.
%
%   [host,state] = TMRW_SC2DTYC_STEP_4X1_CANDIDATE(meas,ctx,wheelParameters,state)
%
%   Offline/revertible candidate eliminating the 3 duplicate lanes per wheel
%   instance inside tmrw_sc2dtyc_step -> sc2dtyc_step (4x4 -> 4x1). Preserves:
%     - 4 strictly isolated wheel instances and state structs state{1..4}
%     - lane-1 load_rel(1) in capability_2d and sroc_slice (exact match to
%       results{i}.wheels(1) and results{i}.*(1) of the 4x4 call)
%     - direct calls to untouched frozen sroc_capability, sroc_family,
%       nm_shape, nm_lat_H, contact_v4, capability_2d, sroc_slice,
%       sc2dtyc_rr, and sc2dtyc_closure.
%
%   NOTE: Static equivalence candidate on isolated branch only; upstream
%   tmrw_sc2dtyc_step.m and sc2dtyc/ remain untouched.
assert(numel(meas)==4&&iscell(wheelParameters)&&numel(wheelParameters)==4);
if isempty(state),state=cell(1,4);end
if ~isfield(ctx,'t_s')||~isfinite(ctx.t_s)
 error('sc2dtyc_step:time','ctx.t_s is required.');
end
mode='2D';
if isfield(ctx,'mode')&&~isempty(ctx.mode),mode=ctx.mode;end
require_ts=true;
if isfield(ctx,'require_channel_timestamp')&&~isempty(ctx.require_channel_timestamp)
 require_ts=logical(ctx.require_channel_timestamp);
end
road_dist=NaN;
if isfield(ctx,'road_distance_s'),road_dist=ctx.road_distance_s;
elseif isfield(ctx,'road_distance_s_m'),road_dist=ctx.road_distance_s_m;end

results=cell(1,4);
for i=1:4
 p=wheelParameters{i};assert(isscalar(p.J)&&isscalar(p.r)&&p.J>0&&p.r>0);
 dt=p.dt;
 if isfield(ctx,'dt')&&~isempty(ctx.dt),dt=ctx.dt;end
 if abs(dt-p.dt)>1e-12
  error('sc2dtyc_step:sampleTime', ...
   'ctx.dt (%.6g s) differs from the frozen controller sample time p.dt (%.6g s).',dt,p.dt);
 end
 local=extractLocalCtx(ctx,meas(i),i,dt,road_dist,mode,require_ts);
 [results{i},state{i}]=sc2dtycStepLane1(meas(i),local,p,state{i},i);
 if i==1,wheels=repmat(results{i}.wheels(1),1,4);end
 wheels(i)=results{i}.wheels(1);
end
host=struct('wheels',wheels,'instances',{results},'J_kgm2',cellfun(@(p)p.J,wheelParameters), ...
 'r_m',cellfun(@(p)p.r,wheelParameters),'ownership','MCQP-C','emits_torque',false, ...
 'source','FOUR_INDEPENDENT_FROZEN_SCALAR_PARAMETER_INSTANCES_4X1');
end

function local=extractLocalCtx(ctx,meas_i,i,dt,road_dist,mode,require_ts)
tc='SOFT_SOIL';
if isfield(ctx,'terrain_class')&&~isempty(ctx.terrain_class)
 tc=pickLane(ctx.terrain_class,i);
elseif isfield(ctx,'terrain_state')&&~isempty(ctx.terrain_state)
 tc=pickLane(ctx.terrain_state,i);
end
fy=getf(meas_i,'Fy_query_N',0);
if isfield(ctx,'Fy_req')&&~isempty(ctx.Fy_req)
 fy=pickNumeric(ctx.Fy_req,i,fy);
end
app=NaN;
if isfield(ctx,'applied_prev_N')&&~isempty(ctx.applied_prev_N)
 app=pickNumeric(ctx.applied_prev_N,i,NaN);
end
fx_pt=NaN;
if isfield(ctx,'fx_max_passthrough')&&~isempty(ctx.fx_max_passthrough)
 fx_pt=pickNumeric(ctx.fx_max_passthrough,i,NaN);
end
fx_pt_v=false;has_pt_v=false;
if isfield(ctx,'fx_max_passthrough_valid')&&numel(ctx.fx_max_passthrough_valid)==4
 fx_pt_v=logical(ctx.fx_max_passthrough_valid(i));
 has_pt_v=true;
elseif isfield(ctx,'fx_max_passthrough_valid')&&isscalar(ctx.fx_max_passthrough_valid)
 fx_pt_v=logical(ctx.fx_max_passthrough_valid);
 has_pt_v=true;
end
local=struct('t_s',ctx.t_s,'dt',dt,'terrain_class',tc,'Fy_req',fy, ...
 'applied_prev_N',app,'road_distance_s',road_dist,'mode',mode, ...
 'require_channel_timestamp',require_ts,'refresh',isfield(ctx,'refresh')&&~isempty(ctx.refresh)&&ctx.refresh, ...
 'fx_max_passthrough',fx_pt,'fx_max_passthrough_valid',fx_pt_v,'has_passthrough_valid',has_pt_v);
end

function v=pickLane(val,i)
if iscell(val)
 if numel(val)==4,v=val{i};else,v=val{1};end
else
 v=val;
end
end

function v=pickNumeric(val,i,dflt)
if isempty(val),v=dflt;return;end
if numel(val)==4,v=double(val(i));elseif isscalar(val),v=double(val);else,v=dflt;end
end

function [host,st]=sc2dtycStepLane1(meas,ctx,p,st,wheelIdx)
if isempty(st)
 st=struct('t_s',[],'qf',[],'obs',[],'chan',[],'k',0);
end
if ~isempty(st.t_s)&&ctx.t_s<=st.t_s
 error('sc2dtyc_step:timeOrder','ctx.t_s must strictly increase (prev %.6g, now %.6g).',st.t_s,ctx.t_s);
end
m=normalizeMeas1(meas,wheelIdx);
[q,st.qf]=qmeas1(m,ctx,p,st.qf);
[st.obs,o]=observe1(m,ctx,p,st.obs,q);
[host,st.chan]=channels1(m,ctx,p,st.chan,o);

cl=[];
if all(isfield(meas,{'T_Nm','om_radps','om_dot_radps2','MyRR_Nm'}))
 w=struct('T_Nm',getf(meas,'T_Nm',NaN),'T_brake_Nm',getf(meas,'T_brake_Nm',0), ...
  'om_radps',getf(meas,'om_radps',NaN),'om_dot_radps2',getf(meas,'om_dot_radps2',NaN), ...
  'Fx_net_N',getf(meas,'Fx_net_N',NaN),'MyRR_Nm',getf(meas,'MyRR_Nm',NaN), ...
  'vx_mps',m.vx,'Rc_pred_N',o.rc_pred_N(1),'Q_declared_N',NaN,'force_basis',m.force_basis);
 if isfinite(m.Q_declared_N),w.Q_declared_N=m.Q_declared_N;end
 cl=sc2dtyc_closure(w,p);
end

host.flags=struct('contract',logical(o.ce.contract(1)),'authorize',logical(o.ce.authorize(1)), ...
 'known',logical(o.known(1)),'censored',logical(o.censored(1)));
host.wheels=packWheel1(host);
host.closure=cl;
pl=struct();
pl.order={'qmeas','observe','channels','closure'};
pl.q_source=o.q_source;pl.q_evidence=o.q_evidence;
pl.q_consistent=o.q_consistent;pl.q_residual_N=o.q_residual_N;
pl.q_tol_N=o.q_tol_N;pl.q_valid=o.q_valid;pl.q_stale=o.q_stale;
pl.q_timestamp_status=o.q_timestamp_status;pl.q_reasons=o.q_reasons;
pl.require_channel_timestamp=logical(ctx.require_channel_timestamp);
pl.refresh_tick=st.obs.tick;pl.refresh_steps=p.sroc.refresh_steps;
pl.is_refresh=mod(st.obs.tick-1,p.sroc.refresh_steps)==0;
pl.Ts=ctx.dt;pl.t_s=ctx.t_s;
host.pipeline=pl;
host.emits_torque=false;
host.ownership='MCQP-C';

st.t_s=ctx.t_s;
st.k=st.k+1;
end

function [q,st]=qmeas1(m,ctx,p,st)
c=p.sroc;
if isempty(st)
 st=struct('d1',NaN,'d2',NaN,'c1',NaN,'c2',NaN);
end
stale_after=1e-3;
if isfield(p,'contract')&&isfield(p.contract,'timing')
 stale_after=p.contract.timing.stale_after_s;
end
require_ts=logical(ctx.require_channel_timestamp);
dt=p.dt;
z1=p.obs.tau_om/(p.obs.tau_om+dt);
z2=p.obs.tau_F/(p.obs.tau_F+dt);
r=p.r;J=p.J;
epsQ=c.eps_Q;tol_floor=c.active_tol;

reasons={};
tch=NaN;stamped=false;ts_status='MISSING';age=NaN;
if isfield(m,'t_s')&&~isempty(m.t_s)&&isnumeric(m.t_s)&&isscalar(m.t_s)&&isfinite(m.t_s)
 tch=double(m.t_s);stamped=true;age=ctx.t_s-tch;
 if tch>ctx.t_s+stale_after,ts_status='FUTURE';
 elseif age>stale_after,ts_status='STALE';
 else,ts_status='FRESH';end
end
if ~stamped
 reasons{end+1}='CHANNEL_TIMESTAMP_NOT_REPORTED';
 if ~require_ts,ts_status='UNSTAMPED_ACCEPTED_BY_HOST';end
 time_ok=~require_ts;
else
 time_ok=strcmp(ts_status,'FRESH');
 if strcmp(ts_status,'STALE'),reasons{end+1}='STALE_CHANNEL_TIMESTAMP';end
 if strcmp(ts_status,'FUTURE'),reasons{end+1}='FUTURE_CHANNEL_TIMESTAMP';end
end

chv='NOT_REPORTED';chan_ok=true;
has_valid=isfield(m,'valid')&&~isempty(m.valid)&&isscalar(m.valid)&& ...
 (islogical(m.valid)||(isnumeric(m.valid)&&isfinite(double(m.valid))));
if has_valid
 if logical(m.valid),chv='REPORTED_TRUE';
 else,chv='REPORTED_FALSE';chan_ok=false;reasons{end+1}='CHANNEL_DECLARED_INVALID';end
end
qpred=NaN;
if isfield(m,'Q_pred_N')&&~isempty(m.Q_pred_N)&&isnumeric(m.Q_pred_N)&&isscalar(m.Q_pred_N)&&isfinite(m.Q_pred_N)
 qpred=double(m.Q_pred_N);reasons{end+1}='Q_PREDICTION_REFUSED_NOT_A_MEASUREMENT';
end

W=m.W;Td=m.T;Tb=m.T_brake_Nm;om=m.om;omd=m.om_dot_radps2;fx=m.Fx_net;my=m.MyRR_Nm;
if isfinite(Tb)&&isfinite(om)&&abs(om)>1e-9,tb=Tb*sign(om);else,tb=0;end
Tnet=Td-tb;

dyn_ok=time_ok&&chan_ok&&isfinite(Tnet)&&isfinite(omd)&&isfinite(J)&&isfinite(r);
con_ok=time_ok&&chan_ok&&isfinite(fx)&&isfinite(my)&&isfinite(r);
Q_dyn=NaN;Q_con=NaN;
if dyn_ok,Q_dyn=(Tnet-J*omd)/r;
elseif chan_ok&&time_ok,reasons{end+1}='TORQUE_OR_ACCEL_CHANNEL_UNAVAILABLE';end
if con_ok,Q_con=fx-my/r;
elseif chan_ok&&time_ok,reasons{end+1}='CONTACT_CHANNELS_UNAVAILABLE';end

both=dyn_ok&&con_ok;
consistent=false;tol=NaN;res=NaN;
if both
 res=Q_dyn-Q_con;
 if isfinite(W)&&W>0
  tol=max(epsQ*W,tol_floor);
  consistent=abs(res)<=tol;
 else
  reasons{end+1}='Q_TOLERANCE_UNDEFINED_WITHOUT_LOAD';
 end
 if ~consistent,reasons{end+1}='Q_ROUTES_DISAGREE';end
end

Q_meas=NaN;Q_f=NaN;q_valid=false;source='NONE';evidence='NO_ROUTE';
if both&&consistent
 source='DUAL_ROUTE';evidence='BOTH_ROUTES_AGREE';
 Q_meas=Q_dyn;q_valid=true;
 st.d1=filtInit(st.d1,Q_dyn,z1);st.d2=filtInit(st.d2,st.d1,z2);
 st.c1=filtInit(st.c1,Q_con,z1);st.c2=filtInit(st.c2,st.c1,z2);
 Q_f=st.d2;
elseif both
 source='CONFLICT';evidence='ROUTES_CONFLICT';Q_meas=Q_dyn;
elseif dyn_ok
 source='TORQUE_ACCEL';evidence='SINGLE_ROUTE_TORQUE';
 Q_meas=Q_dyn;q_valid=true;reasons{end+1}='Q_SINGLE_ROUTE_TORQUE_ONLY';
 st.d1=filtInit(st.d1,Q_dyn,z1);st.d2=filtInit(st.d2,st.d1,z2);
 Q_f=st.d2;
elseif con_ok
 source='CONTACT_MOMENT';evidence='SINGLE_ROUTE_CONTACT';
 Q_meas=Q_con;q_valid=true;reasons{end+1}='Q_FROM_CONTACT_ROUTE_ONLY';
 st.c1=filtInit(st.c1,Q_con,z1);st.c2=filtInit(st.c2,st.c1,z2);
 Q_f=st.c2;
end

q=struct();
q.Q_dyn_N=Q_dyn;q.Q_con_N=Q_con;q.Q_meas_N=Q_meas;q.Q_f_N=Q_f;
q.residual_N=res;q.tol_N=tol;q.consistent=consistent;q.source=source;q.evidence=evidence;
q.valid=q_valid;q.route_dyn_ok=dyn_ok;q.route_con_ok=con_ok;
q.stale=any(strcmp(ts_status,{'STALE','FUTURE'}));q.stamped=stamped;
q.timestamp_status=ts_status;q.age_s=age;q.channel_valid=chv;q.T_net_Nm=Tnet;
q.Q_pred_N=qpred;q.ignored_prediction=isfinite(qpred);q.reasons=reasons;
end

function [st,o]=observe1(m,ctx,p,st,q)
c=p.sroc;
vx=double(m.vx);kappa=double(m.kappa);fxnet=double(m.Fx_net);
W=double(m.W);al=double(m.alpha);T=double(m.T);om=double(m.om);
if isempty(st)
 st=struct('vw',[],'vw_prev',[],'aw',0,'cap',[],'lam',[0,1],'a',[NaN,NaN],'b',NaN, ...
  'tick',0,'s_hi',[],'s_wz',[],'s_lat',[],'s_lo',[],'q_tgt',Inf,'q_wz',Inf,'q_perm',Inf, ...
  'feasible',true,'reach_binds',false,'q_geo',Inf,'ax',NaN,'ay',NaN, ...
  'geo_feasible',true,'geo_reach',true,'fx_prev',fxnet,'q_soft_prev',Inf,'last_ce',[],'qf',[]);
end
Q=q.Q_f_N;
refresh=mod(st.tick,c.refresh_steps)==0||ctx.refresh;

s_raw=kappa/max(1+max(kappa,0),0.05);
vw=p.r*om/max(1+kappa,0.05);
if isempty(st.vw),st.vw=vw;st.vw_prev=vw;end
z=p.dt/(0.05+p.dt);
st.vw=st.vw+z*(vw-st.vw);
araw=(st.vw-st.vw_prev)/p.dt;
st.vw_prev=st.vw;
st.aw=st.aw+z*(araw-st.aw);

if isfinite(ctx.applied_prev_N)
 applied=ctx.applied_prev_N;
 active=applied>=st.q_soft_prev-c.active_tol;
 overridden=applied>st.q_soft_prev+c.active_tol;
else
 applied=st.fx_prev;
 active=st.fx_prev>=st.q_soft_prev-c.active_tol;
 overridden=false;
end
if isfield(c,'nm_mode')&&~strcmp(c.nm_mode,'off')&&numel(st.s_hi)==1&&isfinite(st.s_hi)&&~isempty(st.cap)
 overridden=overridden|(st.cap.s1<=st.s_hi+c.nm_margin);
end

[st.cap,ce]=sroc_capability(st.cap,s_raw,Q,W,active,vx,al,st.aw,p,overridden);
nm_on=isfield(c,'nm_mode')&&~strcmp(c.nm_mode,'off');
cl=isfield(c,'nm_closure')&&c.nm_closure;

if refresh
 st.lam=sroc_family(ce.lo,ce.hi,ce.censored,W,al,p);
end

s=ce.s_f;
ok=vx>c.vx_min&&s>=c.nm_s_excite&&s<=c.nm_s_obs_max&&Q>0.02*W;
for j=1:2
 sh=nm_shape(s,st.lam(1,j));
 ao=Q/max(sh,1e-3);
 okj=ok;
 if cl
  okj=vx>c.vx_min&&s>=0&&s<=c.nm_s_obs_max&&Q>0.02*W&&sh>=c.nm_g_excite;
 end
 if okj
  if ~isfinite(st.a(1,j)),st.a(1,j)=ao;else,st.a(1,j)=st.a(1,j)+z*(ao-st.a(1,j));end
 end
end

if refresh&&nm_on
 Fy=ctx.Fy_req;
 w=min(max(W,2000),4250);
 a0=min(abs(rad2deg(al)),12);
 PS=contact_v4('S',w,min(max(s,0),0.7),a0);
 lam_m=mean(st.lam(1,:));
 fym=(1-lam_m)*W*nm_lat_H(s,a0)+lam_m*abs(W/w*PS(2));
 if abs(rad2deg(al))>1&&abs(Fy)>0.05*W
  bo=abs(Fy)/max(fym,1e-6);
  if bo>=1/3&&bo<=3
   if ~isfinite(st.b),st.b=1;end
   st.b=st.b+min(c.refresh_steps*z,1)*(bo-st.b);
  else
   st.b=NaN;
  end
 end
 sw=struct('s',s,'W',W,'alpha',al,'lam',st.lam(1,:),'a',st.a(1,:),'b',st.b,'vx',vx,'T',T,'aw',st.aw);
 dm=struct('Fy_req',Fy);
 if cl,dm.infeasible_policy='zero';end
 % CRITICAL EQUIVALENCE BOUNDARY: always c.load_rel(1), matching lane 1 of 4x4!
 unc=struct('alpha_band',c.alpha_band,'load_rel',c.load_rel(1));
 w2=capability_2d(sw,unc,dm,c.nm_mode,p);
 st.s_hi=w2.s_hi;st.s_wz=w2.s_wz;st.s_lat=w2.s_lat;
 st.q_tgt=w2.Q_tgt;st.q_wz=w2.Q_wz;st.q_perm=w2.Q_wz_perm;
 st.feasible=w2.feasible;st.reach_binds=w2.reach_binds;
 [bg,info]=sroc_slice(W,c.load_rel(1),Fy,st.lam(1,2),al,s,vx,T,ctx.mode,p);
 st.q_geo=bg;st.ax=info.Ax;st.ay=info.Ay;
 st.geo_feasible=info.feasible;st.geo_reach=info.reach;st.s_lo=info.s_lo;
end

Rc=sc2dtyc_rr(p,W,st.lam(1,:));
rc_native=-m.MyRR_Nm/p.r;
s1=st.cap.s1;
s_hi=st.s_hi;
if numel(s_hi)~=1||~isfinite(s_hi),s_hi=Inf;end
nmh=max(st.q_tgt-c.k_p*W*max(s1-s_hi,0)+ce.ff,0);

st.fx_prev=Q;
st.q_soft_prev=max(nmh,st.q_geo);
st.tick=st.tick+1;
st.last_ce=ce;

o=struct();
o.lam_lo=st.lam(1,1);o.lam_hi=st.lam(1,2);o.a_lo=st.a(1,1);o.a_hi=st.a(1,2);
o.b=st.b;o.s_f=s1;o.hold_N=ce.hold;o.q_soft_N=nmh;o.q_geo_N=st.q_geo;o.q_tgt_N=st.q_tgt;
o.q_wz_N=st.q_wz;o.q_perm_N=st.q_perm;o.s_hi=st.s_hi;o.s_wz=st.s_wz;o.s_lat=st.s_lat;o.s_lo=st.s_lo;
o.feasible=logical(st.geo_feasible);o.reach=logical(st.geo_reach);o.ax_N=st.ax;o.ay_N=st.ay;
o.known=logical(ce.known);o.censored=logical(ce.censored);o.rc_N=Rc;
o.valid=logical(isfinite(st.q_geo)&&st.geo_feasible&&st.geo_reach);
o.q_meas_N=q.Q_f_N;o.q_dyn_N=q.Q_dyn_N;o.q_con_N=q.Q_con_N;
o.q_source={q.source};o.q_evidence={q.evidence};
o.q_residual_N=q.residual_N;o.q_tol_N=q.tol_N;
o.q_consistent=logical(q.consistent);o.q_valid=logical(q.valid);o.q_stale=logical(q.stale);
o.q_timestamp_status={q.timestamp_status};o.q_reasons={q.reasons};
o.fx_net_N=fxnet;o.rc_pred_N=Rc;o.rc_native_N=rc_native;o.applied_prev_N=applied;
o.override=logical(overridden);o.ce=ce;
end

function [host,st]=channels1(m,ctx,p,st,o)
c=p.sroc;tc=ctx.terrain_class;vx=m.vx;
hyst=0.2;thr=c.vx_min;
if isempty(st),st=struct();end
if ~isfield(st,'regime'),st.regime={'LOW_SPEED_PROVISIONAL'};end
if ~isfield(st,'fx_cmd'),st.fx_cmd=0;end
if ~isfield(st,'t_prev'),st.t_prev=[];end
if isempty(st.t_prev),dt=p.dt;else,dt=max(ctx.t_s-st.t_prev,p.dt);end
st.t_prev=ctx.t_s;
rise_cap=4000*dt;fall_cap=Inf;

fx_max=NaN;valid=false;note='';takeover=false;limited=true;bypassed=false;
if any(strcmp(tc,{'PAVEMENT','PAVEMENT_MF_PLANT'}))
 if ~isfinite(ctx.fx_max_passthrough)
  error('sc2dtyc_channels:passthrough','ctx.fx_max_passthrough is required on pavement');
 end
 fx_max=ctx.fx_max_passthrough;
 st.regime={'PAVEMENT_MF_PLANT'};note='PAVEMENT_MF_PLANT';
 limited=false;bypassed=true;
 if ctx.has_passthrough_valid,valid=ctx.fx_max_passthrough_valid;
 else,valid=false;note='PAVEMENT_MF_PLANT_VALIDITY_NOT_REPORTED';end
elseif vx<thr
 st.regime={'LOW_SPEED_PROVISIONAL'};
 q=o.q_perm_N;if ~isfinite(q),q=c.C_ceiling;end
 fx_max=max(q-o.rc_N,0);note='UNOBSERVABLE_BELOW_VX_MIN_PERMISSIVE_CAP';takeover=true;
elseif strcmp(st.regime{1},'LOW_SPEED_PROVISIONAL')&&vx<thr+hyst&&~(o.valid&&o.q_valid)
 st.regime={'LOW_SPEED_PROVISIONAL'};
 q=o.q_perm_N;if ~isfinite(q),q=c.C_ceiling;end
 fx_max=max(q-o.rc_N,0);note=pendingNote1(o);takeover=true;
else
 st.regime={'OBSERVED'};fx_max=o.q_geo_N;valid=o.valid&&o.q_valid;
 if ~valid,note=observedNote1(o);end
end
if ~bypassed&&~isfinite(fx_max),fx_max=0;valid=false;note='NONFINITE_CAPABILITY';end

prev=st.fx_cmd;
d=min(max(fx_max-prev,-fall_cap),rise_cap);
st.fx_cmd=prev+d;
if bypassed
 st.fx_cmd=fx_max;d=fx_max-prev;
end

switch st.regime{1}
 case 'PAVEMENT_MF_PLANT',ts='HARD_ROAD_MF';
 case 'LOW_SPEED_PROVISIONAL',ts='SOFT_SOIL_LOW_SPEED_PROVISIONAL';
 otherwise,ts='SOFT_SOIL_SC2D_TYC';
end
host=struct();
host.Fx_max_N=st.fx_cmd;host.Rc_N=o.rc_N;host.Fz_N=m.W;host.Fy_query_N=ctx.Fy_req;
host.capability_valid=valid;host.terrain_state={ts};host.source_time_s=ctx.t_s;
host.force_basis='NET';host.road_distance_s_m=ctx.road_distance_s;
host.regime=st.regime;host.note={note};
host.lam_lo=o.lam_lo;host.lam_hi=o.lam_hi;host.a_lo=o.a_lo;host.a_hi=o.a_hi;host.b=o.b;
host.s_hi=o.s_hi;host.s_wz=o.s_wz;host.s_lat=o.s_lat;host.s_f=o.s_f;
host.q_tgt_N=o.q_tgt_N;host.q_wz_N=o.q_wz_N;host.q_perm_N=o.q_perm_N;host.q_geo_N=o.q_geo_N;
host.ax_N=o.ax_N;host.ay_N=o.ay_N;host.q_meas_N=o.q_meas_N;host.q_source=o.q_source;
host.q_residual_N=o.q_residual_N;host.q_consistent=o.q_consistent;host.fx_net_N=o.fx_net_N;
host.rc_pred_N=o.rc_pred_N;host.rc_native_N=o.rc_native_N;
host.capability_domain='D1_WHEEL_GROUND';host.combined_limit_owner='MCQP-C';
host.emits_torque=false;host.ownership='MCQP-C';
host.handover=struct('threshold_mps',thr,'hysteresis_mps',hyst,'rise_limit_N_per_s',4000,'rise_applied_N',d);
host.limiter=struct('applied_N',st.fx_cmd,'delta_N',d,'rise_cap_N',rise_cap,'fall_cap_N',fall_cap, ...
 'rise_limit_N_per_s',4000,'limited',limited,'bypassed',bypassed, ...
 'note','PAVEMENT_MF_PLANT wheels bypass the 4000 N/s slew; the MF plant envelope is passed through unchanged');
host.takeover=struct('low_speed_control',takeover,'owner','EXISTING_LOW_SPEED_ESCAPE_CONTROL', ...
 'capability_valid_is_not_zero_traction',true, ...
 'rule','where takeover is true the adapter reports an upper assumption and the host must not read capability_valid=false as Fx_max=0', ...
 'observed_requires_valid_q',true, ...
 'observed_rule','OBSERVED is entered only when the geometry verdict AND a current, non-conflicting Q are available; speed alone never hands the wheel over');
end

function W=packWheel1(h)
W=struct('Fx_max_N',h.Fx_max_N,'Rc_N',h.Rc_N,'Fz_N',h.Fz_N,'Fy_query_N',h.Fy_query_N, ...
 'capability_valid',h.capability_valid,'terrain_state',h.terrain_state{1}, ...
 'source_time_s',h.source_time_s,'force_basis',h.force_basis, ...
 'road_distance_s_m',h.road_distance_s_m,'regime',h.regime{1},'note',h.note{1}, ...
 'q_meas_N',h.q_meas_N,'q_source',h.q_source{1},'takeover',h.takeover.low_speed_control);
end

function m=normalizeMeas1(e,i)
m=struct('W',pick(e,{'W','W_N','Fz_N'},NaN),'vx',pick(e,{'vx','vx_mps'},0), ...
 'om',pick(e,{'om','om_radps'},NaN),'alpha',pick(e,{'alpha','alpha_rad'},0), ...
 'kappa',pick(e,{'kappa'},NaN),'om_dot_radps2',pick(e,{'om_dot_radps2'},NaN), ...
 'Fx_net',pick(e,{'Fx_net','Fx_net_N'},NaN),'MyRR_Nm',pick(e,{'MyRR_Nm'},NaN), ...
 'T',pick(e,{'T','T_Nm'},NaN),'T_brake_Nm',pick(e,{'T_brake_Nm'},0), ...
 't_s',pick(e,{'t_s','timestamp_s'},NaN),'valid',pick(e,{'valid'},NaN), ...
 'Fy_query_N',pick(e,{'Fy_query_N'},0),'vx_mps',0,'aw_mps2',pick(e,{'aw_mps2'},NaN), ...
 'force_basis',pick(e,{'force_basis'},'NET'),'Q_declared_N',pick(e,{'Q_declared_N'},NaN), ...
 'Q_pred_N',pick(e,{'Q_pred_N'},NaN));
m.vx_mps=m.vx;
if ~isfinite(m.W)||m.W<=0
 error('sc2dtyc_step:load','meas(%d).W/Fz_N is required.',i);
end
end

function v=filtInit(prev,x,z)
if ~isfinite(prev),v=x;else,v=z*prev+(1-z)*x;end
end

function v=pick(s,names,dflt)
v=dflt;
for j=1:numel(names)
 if isfield(s,names{j})&&~isempty(s.(names{j})),v=s.(names{j});return;end
end
end

function v=getf(s,name,dflt)
if isfield(s,name)&&~isempty(s.(name))&&isnumeric(s.(name))&&isscalar(s.(name)),v=double(s.(name));else,v=dflt;end
end

function n=observedNote1(o)
if ~o.q_valid
 r=o.q_reasons{1};
 if any(strcmp(r,'Q_ROUTES_DISAGREE')),n='Q_ROUTES_DISAGREE';
 elseif o.q_stale||any(strcmp(r,'STALE_CHANNEL_TIMESTAMP'))||any(strcmp(r,'FUTURE_CHANNEL_TIMESTAMP')),n='Q_CHANNEL_STALE_OR_FUTURE';
 elseif any(strcmp(r,'CHANNEL_TIMESTAMP_NOT_REPORTED')),n='Q_TIMESTAMP_NOT_REPORTED';
 elseif any(strcmp(r,'CHANNEL_DECLARED_INVALID')),n='Q_CHANNEL_DECLARED_INVALID';
 elseif any(strcmp(r,'Q_SINGLE_ROUTE_TORQUE_ONLY')),n='Q_SINGLE_ROUTE_ONLY';
 else,n='Q_CHANNEL_UNAVAILABLE';end
elseif ~o.feasible,n='LATERAL_DEMAND_EXCEEDS_AXLE_LATERAL_LIMIT';
elseif ~o.reach,n='SLIP_NOT_REACHABLE_WITHIN_HORIZON';
else,n='NONFINITE_CAPABILITY';end
end

function n=pendingNote1(o)
r=o.q_reasons{1};
if any(strcmp(r,'Q_ROUTES_DISAGREE')),n='HANDOVER_PENDING_Q_ROUTES_DISAGREE';
elseif o.q_stale||any(strcmp(r,'STALE_CHANNEL_TIMESTAMP'))||any(strcmp(r,'FUTURE_CHANNEL_TIMESTAMP')),n='HANDOVER_PENDING_Q_CHANNEL_STALE_OR_FUTURE';
elseif any(strcmp(r,'CHANNEL_TIMESTAMP_NOT_REPORTED')),n='HANDOVER_PENDING_Q_TIMESTAMP_NOT_REPORTED';
elseif any(strcmp(r,'CHANNEL_DECLARED_INVALID')),n='HANDOVER_PENDING_Q_CHANNEL_DECLARED_INVALID';
elseif ~o.q_valid,n='HANDOVER_PENDING_Q_CHANNEL_UNAVAILABLE';
elseif ~o.feasible,n='HANDOVER_PENDING_LATERAL_DEMAND_EXCEEDS_AXLE_LIMIT';
elseif ~o.reach,n='HANDOVER_PENDING_SLIP_NOT_REACHABLE';
else,n='HANDOVER_PENDING_NONFINITE_CAPABILITY';end
end
