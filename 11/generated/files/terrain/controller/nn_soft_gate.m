function [selected,diag]=nn_soft_gate(Fd,b,negative,base,diag,p,rc,omega,hard,eng)
% Frozen allocator's availability input to propulsion floor, yaw constraints and objective.
assert(strcmp(p.sroc.nm_mode,'2D') && ismember(p.neural.mode,{'nn','ls'}));
selected=base;
proposed=diag.proposed-rc;
diag.soft_base_net_N=base;
diag.soft_proposed_net_N=proposed;
diag.soft_selected_net_N=base;
diag.eligible=any(diag.curve_ok & isfinite(proposed) & abs(base-proposed)>1e-9);
diag.equivalent=false;
diag.available_base_N=NaN;
diag.available_proposed_N=NaN;
if ~diag.eligible || any(~isfinite(proposed)),return,end
rpm=[0 128.04 256.08 384.12 512.16 640.2 768.25 896.29 1024.3 1152.4 1536.5];
curve=[297.76 297.76 282.55 187.63 140.45 112.18 93.376 79.972 70.011 63.197 46.567];
guard=abs(omega(:))+p.align.guard_horizon_s*p.align.motor_peak_Nm/p.J;
Tlim=min(p.Tmax,max(0,interp1(rpm,curve,guard*60/(2*pi),'linear','extrap')));
cap=max(min(b,Tlim/p.r-rc),0);
lo=-max(min(negative,Tlim/p.r+rc),0);
held=eng | hard(:)<cap-1;
lo(held)=-rc(held);
cap=max(min(cap,hard(:)),lo);
diag.available_base_N=available(base);
diag.available_proposed_N=available(proposed);
diag.equivalent=diag.available_base_N==diag.available_proposed_N;
if diag.equivalent
    selected=proposed;
    diag.soft_selected_net_N=selected;
end

function y=available(soft)
safe=min(cap,max(soft,lo));
if any(held),safe=[1;1;1;1].*[min(safe(1:2));min(safe(1:2));min(safe(3:4));min(safe(3:4))];end
y=min(max(Fd,0),sum(safe));
end
end
