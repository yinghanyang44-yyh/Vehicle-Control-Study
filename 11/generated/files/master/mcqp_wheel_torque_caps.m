function torque=mcqp_wheel_torque_caps(wheels,P,netCaps)
%MCQP_WHEEL_TORQUE_CAPS Express D1 in wheel torque; D2 is kept separately.
if nargin<3,netCaps=[wheels.Fx_max_N]';end
torque=max(0,netCaps(:))*P.radius_m;
for i=1:4
 if isfield(wheels,'force_basis')
  assert(strcmp(wheels(i).force_basis,'NET'),'MCQP:ForceBasis','Mixed/GROSS/Q_SPACE capability is not accepted as NET.');
 end
 if isfield(wheels,'use_sc2dtyc')&&wheels(i).use_sc2dtyc
  torque(i)=max(0,netCaps(i)-wheels(i).qp_force_offset_N)*wheels(i).qp_radius_m;
 end
end
end
