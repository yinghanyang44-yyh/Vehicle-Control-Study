function credit=lossqp_r2_budget(a,l,b,Fd)
% Credit only overlap between the old side reserve and supported paired
% response. This is a model budget, not certified actual force authority.
credit=zeros(4,1); if Fd<=0,return,end
for i=1:4
    s=l.raw_slip(i); g=l.gain_Fx_per_Fcmd(i); gs=l.gain_slip_per_Fcmd(i);
    if l.source(i)~=2 || ~a.qualified(i) || ~all(isfinite([s,a.cap_dev(i),a.slip_dev(i),a.fy_floor(i)])) || g<=0 || gs<=0
        continue
    end
    % Body Fy = sin(delta)*wheel Fx + cos(delta)*wheel Fy.
    % Compare the signed wheel-frame requirement at the causal Fx anchor.
    steer=a.steer(i); c=cos(steer);
    need=(a.fy_need(i)-sin(steer)*l.Fx_observed_proxy_N(i))/c;
    if c<=0 || ~isfinite(need) || sign(need)*a.fy_floor(i)<abs(need)
        continue
    end
    ds=min(a.slip_dev(i),l.cached_support(i,2))-s;
    df=a.cap_dev(i)-l.Fx_observed_proxy_N(i);
    if ds<=0 || df<=0,continue,end
    xReach=l.reference_x_N(i)+min(ds/gs,df/g);
    total=min([a.axis_cap(i),a.cap_dev(i),xReach]);
    credit(i)=a.blend(i)*max(total-b(i),0);
end
end
