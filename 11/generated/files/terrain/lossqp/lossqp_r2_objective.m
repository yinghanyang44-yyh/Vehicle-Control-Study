function o=lossqp_r2_objective(a,l,Fd,p)
% Affine body force projection at the same causal operating point.
% No supported local response => no predicted contact-force increment.
c=cos(a.steer(:)); s=sin(a.steer(:)); gf=l.gain_Fx_per_Fcmd;
gy=zeros(4,1); use=l.source==2 & isfinite(a.Fy_slope(:));
gy(use)=a.Fy_slope(use).*l.gain_slip_per_Fcmd(use);
G=c.*gf-s.*gy;
fx0=l.Fx_observed_proxy_N;
fy0=(a.Fy_anchor(:)-s.*fx0)./c; % causal axle lateral estimate is body-frame
F0=sum(c.*fx0-s.*fy0);
fref=p.lossqp.r2.force_scale_N;
w=min(max((Fd-F0)/fref,0),1)*double(Fd>0);
o=struct('gain_X_per_Fcmd',G,'body_anchor_N',F0,'traction_weight',w,...
 'predicted_Fy_gain_per_Fcmd',gy,'yaw_error_rad_s',a.yaw_error);
end
