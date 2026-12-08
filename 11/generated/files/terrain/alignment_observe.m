function [obs,ofs] = alignment_observe(s,ofs,prm)
% Common physical adapter. Q is TORQUE-EQUIVALENT force, not measured net Fx.
% LP(T)-J*dLP(omega)/dt has matched timing. Native MyRR is unavailable online.
dt=prm.dt;
if ~ofs.init
    ofs.om_f=s.om;ofs.T_f=s.T;ofs.Q_f=zeros(4,1);ofs.init=true;
end
a=prm.obs.tau_om/(prm.obs.tau_om+dt);
om=a*ofs.om_f+(1-a)*s.om;
Tf=a*ofs.T_f+(1-a)*s.T;
od=(om-ofs.om_f)/dt;
Q=(Tf-prm.J*od)/prm.r;
b=prm.obs.tau_F/(prm.obs.tau_F+dt);
Qf=b*ofs.Q_f+(1-b)*Q;
ofs.om_f=om;ofs.T_f=Tf;ofs.Q_f=Qf;
obs=struct('om',om,'om_f',om,'om_raw',s.om,'alph',od,'Fx_f',Qf,...
    'Fz',prm.align.Fz_static,'ay',s.ay,'r',s.r,'vx',s.vx);
% These four channels contain no soil information. They document that the
% single spin equation cannot independently measure Fx and MyRR.
obs.net_force_observable=false;
end
