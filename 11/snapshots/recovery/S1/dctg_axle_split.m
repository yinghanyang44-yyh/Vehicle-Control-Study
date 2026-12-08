function [tf,tr,keep,path]=dctg_axle_split(total,cap,actual,cls,order)
% Torque in wheel-equivalent Nm. Caller supplies the current executable cuts.
% Only a finite positive readback supplies a share or verifies a kept load.
a=zeros(1,2);known=isfinite(actual) & actual>0;a(known)=actual(known);
keep=min(a,cap).*[all(cls(1:2)==1) all(cls(3:4)==1)];
K=sum(keep);
if K>0 && total<=K
    tf=total*keep(1)/K;tr=total*keep(2)/K;path='SHRINK_KEPT';return
end
d=max(0,total-K);room=cap-keep;
if order=='R'
    ar=min(d,room(2));af=min(d-ar,room(1));path='INCREMENT_BY_MARGINAL_ORDER';
elseif order=='F' || sum(a)==0
    af=min(d,room(1));ar=min(d-af,room(2));path='INCREMENT_BY_MARGINAL_ORDER';
    if order=='U',path='DEGENERATE_FRONT_FIRST';end
else
    af=min(d*a(1)/sum(a),room(1));ar=min(d-af,room(2));af=min(d-ar,room(1));
    path='INCREMENT_DELIVERED_PROPORTION';
end
tf=keep(1)+af;tr=keep(2)+ar;
end
