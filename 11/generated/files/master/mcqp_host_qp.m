function Q=mcqp_host_qp(M,C,D,w,P,opt,F)
%MCQP_HOST_QP Same MCQP objective in an explicit NET contact-force coordinate.
% Q_i = (T_i-J_i*alpha_i)/r_i; Fx_net_i = Q_i-Rc_native_i.
% Measured current alpha is held over this local control prediction, as in
% the original force response path. This is not a future acceleration sample.
% Do not subtract Rc from D1, and do not also add it to the force target.
if nargin<7,F=struct('active',false);end
hasNet=isfield(C,'net_coordinate')&&any([C.net_coordinate]);
base=C;
if hasNet
 for i=1:4
  if C(i).net_coordinate
   base(i).Rc_N=0;
   base(i).Fx_slice_N=C(i).Fx_slice_N-C(i).force_offset_N;
  end
 end
end
Q=mcqp_build(M,base,D,w,P,opt);powerRow=Q.dF;
Q=mcqp_force_qp(Q,base,D,w,P,F);
if ~hasNet
 if isfield(M,'D1_rows'),Q=d1_vehicle_qp_rows(Q,M);end
 return
end
Q.cap=[C.Fx_slice_N]';Q.capU=Q.cap; % original utilisation objective stays NET
G=Q.G;c=Q.wheel_force_bias_N;
torqueMap=[1 0 0;1 0 0;0 1 -1;0 1 1]/2;
for i=1:4
 if C(i).net_coordinate
  signed=isfield(C,'signed_reference_qualified')&&C(i).signed_reference_qualified;
  assert(strcmp(C(i).force_basis,'NET')&&isfinite(C(i).Rc_N)&& ...
   (C(i).Rc_N>=0||signed),'MCQP:ForceBasis');
  G(i,:)=torqueMap(i,:)/C(i).radius_m;
  c(i)=C(i).force_offset_N;
 end
end
dF=sum(G,1);dM=P.veh.track/2*(G(4,:)-G(3,:));bF=sum(c);bM=P.veh.track/2*(c(4)-c(3));
wD=w.wD;if D.steady,wD=0;end
H=w.wF*(dF'*dF)/P.qp.Fn^2+w.wM*(dM'*dM)/P.qp.Mn^2+(wD+P.qp.reg)*eye(3)/P.qp.Tn^2;
f=w.wF*(bF-Q.tF)*dF'/P.qp.Fn^2+w.wM*(bM-D.Mz_req_Nm)*dM'/P.qp.Mn^2-wD*D.u_prev(:)/P.qp.Tn^2;
% Candidate M1-M3 (default off): wheels carrying a valid native TMRW torque band use the same
% torque coordinate for utilisation and both capability rows; all other wheels keep the original NET law.
envMask=false(4,1);
if isfield(P,'native_envelope')&&P.native_envelope&&isfield(C,'T_env')&&isfield(P,'native_net_absolute')&&P.native_net_absolute
 for i=1:4,envMask(i)=C(i).net_coordinate&&numel(C(i).T_env)==2&&all(isfinite(C(i).T_env));end
end
% Keep the allocator and its discrete mode score in the same utilisation coordinates.
Q.util_map=G./max(Q.capU(:),50);
Q.util_offset=c./max(Q.capU(:),50);
for i=find(envMask(:)).'
 Q.util_map(i,:)=torqueMap(i,:)/max(C(i).T_env(2),1);
 Q.util_offset(i)=0;
end
for i=1:4
 if envMask(i)
  ci=max(C(i).T_env(2),1);H=H+w.wU(i)*(torqueMap(i,:)'*torqueMap(i,:))/ci^2;
 else
  ci=max(Q.capU(i),50);H=H+w.wU(i)*(G(i,:)'*G(i,:))/ci^2;
  f=f+w.wU(i)*c(i)*G(i,:)'/ci^2;
 end
end
A=[0 -1 1;0 -1 -1];b=[0;0];
if D.v_mps>0,A=[A;powerRow*D.v_mps];b=[b;P.power.hv_drive_W+P.power.engine_W];end
cap=[C.Fx_slice_N]';A=[A;G(~envMask,:)];b=[b;cap(~envMask)-c(~envMask)];
if isfield(P,'native_net_absolute')&&P.native_net_absolute
 native=[C.net_coordinate]';
 envelope=isfield(P,'native_envelope')&&P.native_envelope&&isfield(C,'T_env');
 if envelope
  % Candidate M1-M3 (default off): each wheel with a valid native TMRW band gets the steady
  % terrain-tangent shaft-torque band instead of the symmetric NET row; others keep the original row.
  for i=find(native(:)).'
   band=C(i).T_env;
   if numel(band)==2&&all(isfinite(band))
    A=[A;torqueMap(i,:);-torqueMap(i,:)];b=[b;band(2);-band(1)];
   else
    A=[A;-G(i,:)];b=[b;cap(i)+c(i)];
   end
  end
 else
  A=[A;-G(native,:)];b=[b;cap(native)+c(native)];
 end
end
% Retain the original affine rear lower rows when that original path is active.
if F.active,A=[A;-G(3:4,:)];b=[b;c(3:4)];end
Q.H=H+H';Q.f=2*f;Q.A=A;Q.b=b;Q.G=G;Q.dF=dF;Q.dM=dM;
Q.force_bias_N=bF;Q.mz_bias_Nm=bM;Q.wheel_force_bias_N=c;
Q.Rc=sum([C.Rc_N]);Q.force_basis='NET';
if isfield(M,'D1_rows'),Q=d1_vehicle_qp_rows(Q,M);end
end
