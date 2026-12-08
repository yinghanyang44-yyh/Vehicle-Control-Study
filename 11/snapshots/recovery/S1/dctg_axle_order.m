function [order,s]=dctg_axle_order(Y,W,ordinary,a,s)
% Compare delivered axle loads on the receiver's own 31-speed OLS support.
k=Y.tick; v=Y.motion; t=v.sample_tick;
if isempty(s)
    s=struct('T',nan(340,2),'scope',[],'first',Inf,'last',-Inf,'endTick',-Inf, ...
        'avg',[],'accel',NaN,'order','U','issued',false);
end
key=[Y.rear.phys_actual Y.front.gear_actual sign(a) sign(v.speed_mps) ...
    Y.ground.supported Y.ground.domain_code Y.intent_N];
valid=ordinary && s.issued && all(W(1:2)) && v.speed_valid && ...
    all(isfinite([key a])) && isfield(Y.ground,'sample_500us') && ...
    all(Y.ground.sample_500us==2*k-1) && isfield(Y,'hardware_sample_1ms') && ...
    Y.hardware_sample_1ms==k-1;
s.issued=ordinary && all(W(1:2));
if ~valid || s.last~=k-1 || ~isequal(key,s.scope)
    s.first=k-1+double(~valid);s.avg=[];s.endTick=-Inf;s.order='U';
end
s.last=k;s.scope=key;
s.T(mod(k-1,340)+1,:)=a;
if ~valid || ~v.response_valid || ~isfinite(v.response_mps2) || ~isfinite(t) || ...
        t-300<s.first || t>k-1 || k-1-(t-299)>=340
    order='U';s.avg=[];s.order='U';s.endTick=-Inf;return
end
if t~=s.endTick
    ix=mod(t-299:t,340)+1;
    j=(1:30)';weight=repelem(j.*(31-j),10);
    avg=weight'*s.T(ix,:)/sum(weight);
    s.order='U';
    if ~isempty(s.avg) && t>s.endTick
        delta=avg-s.avg;
        if delta(1)~=0 && sum(delta)==0
            difference=Y.mass_kg*Y.radius_m*(v.response_mps2-s.accel)/delta(1);
            if difference>0,s.order='F';elseif difference<0,s.order='R';end
        end
    end
    s.avg=avg;s.accel=v.response_mps2;s.endTick=t;
end
order=s.order;
end
