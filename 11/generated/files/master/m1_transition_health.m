function result=m1_transition_health(action,values)
% Executor failure feedback only; no mode scores, capability or mechanical ACK.
% PHYS encoding. A failed hub edge is excluded in both directions for 5 s;
% a second failed attempt locks it for this run. Each new run initializes it.
persistent H
if nargin<2,values=[];end
if isempty(H)||strcmp(action,'init')
 H=struct('time_s',0,'blocked_until_s',zeros(4),'failures',zeros(4),'locked',false(4));
end
switch action
 case 'init'
 case 'clock'
  assert(values>=H.time_s-1e-9,'M1:HealthClock');H.time_s=values;
 case 'failed'
  t=values(1);source=values(2);target=values(3);
  assert(ismember(source,1:4)&&ismember(target,1:4)&&source~=target,'M1:FailureEdge');
  H.time_s=t;mode=target;if target==1,mode=source;end
  for edge=[1 mode;mode 1]'
   a=edge(1);b=edge(2);H.failures(a,b)=H.failures(a,b)+1;
   H.blocked_until_s(a,b)=t+5;H.locked(a,b)=H.failures(a,b)>=2;
  end
 case 'recovered'
  t=values(1);source=values(2);target=values(3);mode=target;if target==1,mode=source;end
  H.time_s=t;H.blocked_until_s(1,mode)=t+5;H.blocked_until_s(mode,1)=t+5;
 case 'allowed_phys'
  a=values(1);b=values(2);
  result=ismember(a,1:4)&&ismember(b,1:4);
  if result,result=a==b||(~H.locked(a,b)&&H.time_s>=H.blocked_until_s(a,b));end
  return
 case 'snapshot'
 otherwise,error('M1:HealthAction','Unknown transaction-health action %s.',action);
end
result=H;
end
