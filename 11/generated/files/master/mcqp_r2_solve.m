function [u,info]=mcqp_r2_solve(Q,x0,P)
% Implementation adaptation of the identical SPD QP, not an MPC controller.
% Installed R2025a mpcActiveSetSolver; explicit feasibility + original retry.
persistent opts
if isempty(opts)
 opts=mpcActiveSetOptions;opts.MaxIterations=P.solver.max_iter;
 opts.ConstraintTolerance=1e-7;opts.IntegrityChecks=true;
end
t=tic;fixed=Q.lb==Q.ub;E=eye(3);free=~fixed;
A=[Q.A;E(free,:);-E(free,:)];b=[Q.b;Q.ub(free);-Q.lb(free)];
ae=E(fixed,:);be=Q.lb(fixed);flag=-99;u=[];
try
 [u,flag]=mpcActiveSetSolver(Q.H,Q.f,A,b,ae,be,false(numel(b),1),opts);
catch
end
viol=Inf;if ~isempty(u)&&all(isfinite(u)),viol=max([0;Q.A*u-Q.b;Q.lb-u;u-Q.ub]);end
ok=flag>0&&viol<=1e-7*max(1,max(abs(Q.b)));
dt=toc(t);
if ~ok
 [u,info]=mcqp_solve(Q,x0,P);info.time_s=info.time_s+dt;
 info.implementation_retry=true;
else
 info=struct('exitflag',double(flag),'ok',true,'iterations',double(flag),...
  'time_s',dt,'viol',viol,'fallback',false,'retry',false,'implementation_retry',false);
end
global R2_VALIDATE_SOLVER R2_SOLVER_VALIDATION
if ~isempty(R2_VALIDATE_SOLVER)&&R2_VALIDATE_SOLVER
 [ref,ri]=mcqp_solve(Q,x0,P);
 du=max(abs(u-ref));dj=abs((.5*u'*Q.H*u+Q.f'*u)-(.5*ref'*Q.H*ref+Q.f'*ref));
 R2_SOLVER_VALIDATION(end+1,:)=[du,dj,viol,double(info.implementation_retry),double(ri.ok),dt];
 assert(ri.ok&&du<1e-3&&dj<1e-7,'R2:QPImplementationEquivalence');
end
end
