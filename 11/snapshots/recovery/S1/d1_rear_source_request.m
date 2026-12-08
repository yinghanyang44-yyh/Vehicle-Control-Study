function R=d1_rear_source_request(V,wheelRequest,modePHYS,C,grade)
% Shared component capability/motor mapping stage for MCQP-C and MSS input.
% wheelRequest=[TR;deltaTR], deltaTR=TRR-TRL. Output is a REQUEST, not actual.
% C must carry same-source omega, physicalCaps, vdc, budgets, sourceValid and
% auxRelativeNativeSpeed (native Aux sun minus its carrier). No tire/Fz or
% whole-vehicle force state is synthesized here. Rate/continuation prediction
% remains a separate, required existing MCQP-C/MSS layer.
R=struct('valid',false,'raw_motor_request',zeros(2,1),'motor_request',zeros(2,1), ...
 'nominal_wheel_prediction',zeros(2,1),'prediction_is_actual',false, ...
 'mapping_status','UNRESOLVED','source_polytope',struct,'guard',struct);
try
 assert(numel(wheelRequest)==2&&all(isfinite(wheelRequest(:)))&&ismember(modePHYS,1:4));
 assert(islogical(C.sourceValid)&&isscalar(C.sourceValid), 'D1:SourceFlagDomain', 'D1:SourceFlagDomain check failed.');
 request=double(wheelRequest(:));caps=zeros(4,1);
 for k=1:2
  cc=d1_rating_caps(V,double(C.omega(:))',double(C.vdc(k)),string(grade));
  ii=2*k-1:2*k;caps(ii)=cc(ii)';
 end
 caps=min(caps*V.request_policy.rating_fraction,double(C.physicalCaps(:)));
 drive=C.driveBudget_W;if string(grade)=="continuous",drive=min(drive,45000);end
 budgetValid=true;
 if isfield(C,'budgetValid'),assert(islogical(C.budgetValid)&&isscalar(C.budgetValid));budgetValid=C.budgetValid;end
 valid=C.sourceValid&&budgetValid&&all(C.vdc(:)>=330&C.vdc(:)<=450)&&drive>0;
 R.source_polytope=d1_source_polytope(double(modePHYS),double(C.omega(:)),caps,logical(valid), ...
  V.request_protection,double(drive),double(C.regenBudget_W),false);
 g=V.g;l=V.l;km=V.k_main;ka=V.k_aux;eta=V.protection.etaSP*V.protection.etaRP;
 TR=request(1);delta=request(2);tm=0;ta=0;q=ka;gain=g;
 if modePHYS==1
  assert(delta==0, 'D1:HGNoDifferential', 'D1:HGNoDifferential check failed.');tm=TR/g;R.mapping_status='HG_GEOMETRIC';
 elseif modePHYS==2
  assert(delta==0, 'D1:LGNoDifferential', 'D1:LGNoDifferential check failed.');
  if TR*C.omega(1)>1e-3,q=km*eta;R.mapping_status='LG_NOMINAL_LOSSY_MOTORING';
  elseif TR*C.omega(1)<-1e-3,q=km/eta;R.mapping_status='LG_NOMINAL_LOSSY_REGEN';
  else,q=km;R.mapping_status='LG_NEAR_ZERO_NOMINAL_LOSSLESS_WITH_ROBUST_GUARD';end
  gain=g*(1+q);tm=TR/gain;
 elseif modePHYS==3
  assert(delta==0, 'D1:TCNoDifferential', 'D1:TCNoDifferential check failed.');total=TR/g;
  assert(abs(C.omega(1)-C.omega(2))<=1e-6*(1+max(abs(C.omega(:)))), 'D1:TCLockedSpeedDomain', 'D1:TCLockedSpeedDomain check failed.');
  cap=caps(1);power=total*C.omega(1);
  if power<0||(power==0&&total<0),cap=caps(2);end
  tm=sign(total)*min(abs(total),cap);ta=total-tm;
  R.mapping_status='TC_CURRENT_CAPACITY_MAIN_FIRST';
 else
  assert(isscalar(C.auxRelativeNativeSpeed)&&isfinite(C.auxRelativeNativeSpeed));
  direction=-sign(delta)*C.auxRelativeNativeSpeed;
  if direction>1e-9,q=ka/eta;R.mapping_status='TV_NEGATIVE_RELATIVE_AUX_POWER';
  elseif direction< -1e-9,q=ka*eta;R.mapping_status='TV_POSITIVE_RELATIVE_AUX_POWER';
  else,q=ka;R.mapping_status='TV_NEAR_ZERO_NOMINAL_WITH_TWO_DIRECTION_GUARD';end
  ta=-delta/(l*(1+q));tm=(TR-(l+(l-g)*q)*ta)/g;
 end
 raw=[tm;ta];
 G=d1_guard_requests(raw,double(modePHYS),double(C.omega(:)),caps,logical(valid), ...
  V.request_protection,double(drive),double(C.regenBudget_W),false);
 R.raw_motor_request=raw;R.motor_request=G.protected;R.guard=G;R.valid=G.valid;
 if modePHYS==4
  t=G.protected;predDelta=-l*(1+q)*t(2);predTR=g*t(1)+(l+(l-g)*q)*t(2);
 elseif modePHYS==3,predTR=g*sum(G.protected);predDelta=0;
 else,predTR=gain*G.protected(1);predDelta=0;end
 R.nominal_wheel_prediction=[predTR;predDelta];
catch ME
 R.valid=false;R.motor_request=zeros(2,1);R.error_identifier=ME.identifier;R.error_message=ME.message;
end
end
