function [main,aux]=mcqp_tv_motor_map(total,delta)
% Source-audited native TV topology: TR=(80/35)*Tm, dT=TRR-TRL=-3.2*Ta.
assert(all(isfinite([total delta]))&&total>=0&&abs(delta)<=total+1e-9,'MCQP:TVWheelFeasibility');
main=total/(80/35);aux=delta/(-3.2);
end
