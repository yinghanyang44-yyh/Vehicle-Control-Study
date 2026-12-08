function out=capability_2d(state,unc,demand,mode,p)
% SROC-2D-NET-MOBILITY-001. State-conditioned 2-D wheel-soil capability of ONE wheel and
% the net-traction working point it implies. No CarSim truth, soil label or oracle enters.
%
% Physical contract (reports 026/027): J*omega_dot = T + MyRR - r*Fx, so
%   Q  = Fx - MyRR/r : torque-equivalent ground reaction (what the motor must hold),
%   Fx = Q - RR      : NET contact traction that propels the body (RR = -MyRR/r >= 0);
% Fx is never reduced by RR a second time.
%
% Model (frozen offline, net_mobility/evidence/nm_model.json, calibration runs only):
%   Q(s)       = a * g_lambda(s),     g normalised at s_ref, g_lambda=(1-l)g_H+l g_S
%   Fy(s,alpha)= b * W * phi_lambda(s,alpha)   S: native TMRW tester bank (validated on held-out
%                S3, n03c); H: native-calibrated cornering coefficient C_H(s)*min(|alpha|,4 deg)
%                (bank H lateral under-predicts 2.5-6x and has the wrong slip retention)
% Online state: slip s, slip angle alpha (prediction band), load W, family interval
% lambda=[lo hi] (sroc_family, from Q-s evidence), amplitudes a (traction) and b (lateral)
% identified from the OBSERVED Q and axle-lateral force (low-dimensional update).
% state.b=NaN: the lateral model was falsified for this wheel (the anchor needed to explain
% the observed lateral force left [1/3,3]); then no lateral restriction is imposed.
%
% Three sets (all per wheel):
%   potential   : {F(s,alpha)} over s in [0,s_valid], |alpha|<=12 deg   (diagnostic only,
%                 never used as a reachable set: different s/alpha cannot be combined freely)
%   state-cond. : curve band {F(s,alpha): s in [0,s_valid], alpha in current band} - the
%                 torque selects s only, so the jointly feasible pairs lie on a slip curve
%   dynamic     : the part of that curve reachable within p.sroc.horizon with the motor
%                 (peak torque, slew, 50 ms lag) -> reach=[s_lo s_hi]
% Working point (net-traction first, slip loss second):
%   s_wz  = largest s with marginal propulsive efficiency eta_m(s)>=eta_min (frozen per
%           material; conservative = min over lambda in the interval)
%   s_lat = largest s<=s_wz whose lateral capacity in the alpha band still covers |Fy_req|
%           mode '2D' : on the slip curve (true combined-slip coupling)
%           mode 'ELL': matched-intercept ellipse Q<=Ax*sqrt(1-(Fy/Ay)^2), Ax=Q(s_wz),
%                       Ay=lateral capacity at s=0, then mapped back to slip on the SAME curve
%   s_hi  = min(s_wz,s_lat)  (working-zone upper bound; R3 regulates here when engaged)
%   Q_tgt = conservative Q at s_hi (soft authorisation at the working point)
% Inputs: state.s, state.W, state.alpha [rad], state.lam [lo hi], state.a [lo hi] (NaN =
% unidentified), state.b (lateral anchor, 1 = prior), state.vx, state.T [N m];
% unc.alpha_band [rad], unc.load_rel; demand.Fy_req [N].
persistent M
if isempty(M),M=load_model();end
q=p.sroc;sg=M.s;W=state.W;lam=min(max(state.lam(:)',0),1);
L=unique([lam(1),mean(lam),lam(2)]);
% --- traction working zone, conservative over the family interval -----------------------
swz=inf;gL=zeros(numel(L),numel(sg));
for k=1:numel(L)
    g=(1-L(k))*M.gH+L(k)*M.gS;gL(k,:)=g;swz=min(swz,workzone(sg,g,M.eta_min,M.s_ref,(1-L(k))*M.svH+L(k)*M.svS));
end
gc=min(gL,[],1);                                   % conservative shape (lower envelope)
a=state.a;if any(~isfinite(a)),Qc=inf(size(sg));Qn=Qc;else,Qc=min(a)*gc;Qn=mean(a)*mean(gL,1);end
% --- lateral capacity on the slip curve, within the alpha prediction band ----------------
a0=abs(rad2deg(state.alpha));ab=rad2deg(unc.alpha_band);al=[max(0,a0-ab),min(12,a0+ab)];
aa=linspace(al(1),al(2),5);We=W*(1-unc.load_rel);w=min(max(We,2000),4250);
Fy=zeros(numel(aa),numel(sg));
for j=1:numel(aa)
    PS=contact_v4('S',w,sg(:),aa(j));
    FyH=We*M.cH*min(aa(j),M.aH);                    % native-calibrated H lateral (bank H invalid)
    Fy(j,:)=(1-mean(lam))*FyH+mean(lam)*abs(We/w*PS(:,2))';
end
latvalid=isfinite(state.b);
if latvalid,Fycap=state.b*max(Fy,[],1);else,Fycap=max(Fy,[],1);end
Fyr=abs(demand.Fy_req);Ay=Fycap(1);Ax=interp1(sg,Qc,min(swz,sg(end)));
feasible=latvalid && Fyr<=Ay;
zeroinf=isfield(demand,'infeasible_policy') && strcmp(demand.infeasible_policy,'zero');
if latvalid && Fyr>Ay && zeroinf
    slat=0;                                        % A3: explicit infeasible output - no ADDED drive slip
elseif ~feasible || Fyr<=0
    slat=swz;                                      % no lateral information / no lateral need
elseif strcmp(mode,'2D')
    ok=sg<=swz & Fycap>=Fyr;slat=max([sg(ok),0]);
elseif strcmp(mode,'ELL')
    Qe=Ax*sqrt(max(0,1-(Fyr/max(Ay,1))^2));
    if ~isfinite(Qe),slat=swz;else,k=find(sg<=swz & Qc>=Qe,1);if isempty(k),slat=swz;else,slat=sg(k);end,end
else
    error('capability_2d:mode','unknown mode %s',mode);
end
shi=max(min(swz,slat),0);
Qt=interp1(sg,Qc,shi);
% --- dynamic reachability within the control horizon -------------------------------------
tau=0.05;dte=max(q.horizon-tau,0);s=min(max(state.s,0),0.9);
beta=(1-s)^2*p.r/(p.J*max(state.vx,q.vx_min));Tm=p.align.motor_peak_Nm;
% s=1-V/(r w): s_dot=(1-s)(w_dot/w - V_dot/V). A3 adds the wheel-centre acceleration term (c01 D:
% without it the slip-rate model errs by 0.15/s median, 0.03/s with it). Diagnostic only.
aw=0;if isfield(state,'aw'),aw=state.aw;end
dv=-(1-s)*aw/max(state.vx,q.vx_min)*dte;
reach=[max(0,s-beta*max(state.T+Tm,0)*dte+dv),s+beta*max(Tm-state.T,0)*dte+dv];
Qwz=interp1(sg,Qc,min(swz,sg(end)));
% permissive hypothesis-consistent cap (A3, used only while the family is unresolved): each hypothesis
% keeps its OWN amplitude and shape (no cross-combination of a and g across lambda)
gl=(1-lam(1))*M.gH+lam(1)*M.gS;gh=(1-lam(2))*M.gH+lam(2)*M.gS;sw=min(swz,sg(end));
if any(~isfinite(a)),Qperm=inf;else,Qperm=max(a(1)*interp1(sg,gl,sw),a(2)*interp1(sg,gh,sw));end
out=struct('Q_wz_perm',Qperm,'reach_binds',reach(2)<shi,'Q_wz',Qwz,'s_wz',swz,'s_lat',slat,'s_hi',shi,'Q_tgt',Qt,'Ax',Ax,'Ay',Ay,'feasible',feasible,...
    'reach',reach,'s',sg,'Q_cons',Qc,'Q_nom',Qn,'Fy_cap',Fycap,'alpha_band_deg',al,'lam',lam);
end

function s=workzone(sg,g,eta_min,s_ref,s_valid)
gp=gradient(g,sg);eta=gp.*(1-sg).^2./max(gp.*(1-sg)+g,1e-9);
s=s_valid;
for j=find(sg>s_ref)
    if sg(j)>s_valid || gp(j)<=0 || eta(j)<eta_min,s=sg(j-1);return;end
end
end

function M=load_model()
f=fullfile(fileparts(mfilename('fullpath')),'net_mobility','evidence','nm_model.json');
z=jsondecode(fileread(f));
M=struct('s',z.s_grid(:)','gH',z.g_H(:)','gS',z.g_S(:)','eta_min',z.eta_min,'s_ref',z.s_ref,...
    'svH',z.s_valid_H,'svS',z.s_valid_S,'cH',z.cH_lat_per_deg(:)','aH',z.alpha_valid_H_deg);
end
