function [kap,alp,vlong] = alignment_slip(omega,vx,vy,r,steer_sw_deg,prm)
% Body -> wheel axes from sensors + known steering command/static kinematics.
% Central small-angle steering gain derives from native rack K&C, not soil.
delta=prm.align.steer_gain_rad_per_sw_deg*steer_sw_deg;
d=[delta;delta;0;0];
ux=vx-r*prm.yw;uy=vy+r*prm.xw;
vlong=ux.*cos(d)+uy.*sin(d);
vlat=-ux.*sin(d)+uy.*cos(d);
kap=(prm.r*omega(:)-vlong)./max(abs(vlong),1);
alp=atan2(vlat,max(vlong,1));
end
