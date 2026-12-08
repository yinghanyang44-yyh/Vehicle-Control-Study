function [route,ok]=m1_mode_route(source,target,available)
% Mechanical reachability graph only. MCQP owns all target/cost decisions.
% CTRL: LG0 HG1 TV2 TC3. Every composite route waits for real HG feedback.
route=source;ok=ismember(source,0:3)&&ismember(target,0:3)&&available(target+1);
if ~ok||source==target,return,end
if source==1||target==1,route=[source target];
else,route=[source 1 target];ok=available(2);end
for k=1:numel(route)-1
 a=rear_mode_code_map_v1(route(k),'ctrl2phys');b=rear_mode_code_map_v1(route(k+1),'ctrl2phys');
 ok=ok&&m1_transition_health('allowed_phys',[a b]);
end
end
