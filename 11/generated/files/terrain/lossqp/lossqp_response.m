function [g,src,support,paired]=lossqp_response(o,dev,blend,W,a,s,smax)
% Reuse existing conditioned curves; no new estimate, fit or material label.
% [dFx/ds,dQ/ds]. Source: 2 existing blended response, 1 legacy Q,
% 0 missing support (LossQP holds contact force locally, only predicts spin).
g=[nan nan]; src=0; support=[nan nan]; paired=[nan nan]; % Fy slope and signed sampled lateral capacity
if ~isfinite(s)||s<0||s>smax,return,end
% Use the immediate surrounding old-grid interval. At a knot, try each
% adjacent interval before giving up; never interpolate across a gap.
j=find(o.s<=s,1,'last'); if isempty(j),return,end
inds=unique([min(j,numel(o.s)-1),max(j-1,1)],'stable');
for k=inds
    ss=o.s([k,k+1]); ss(2)=min(ss(2),smax);
    if ss(2)<=ss(1)||s<ss(1)||s>ss(2),continue,end
    qq=interp1(o.s,o.Q_nom,ss,'linear'); lg=diff(qq)/diff(ss); lg=lg(1);
    w=dev.w(:); use=w>0;
    if blend>0&&any(use)
        % The development bank is piecewise cubic; take a local secant,
        % staying on the same side of its nearest segment boundary.
        bank=dev_bank(); grid=sort(unique([o.s(:);bank.S(:);.5;smax]));
        jl=find(grid<=s,1,'last'); span=unique([min(jl,numel(grid)-1),max(jl-1,1)],'stable');
        for ii=span
            sp=grid([ii,ii+1]); if s<sp(1)||s>sp(2)||sp(2)>min(.5,smax),continue,end
            support_samples=[sp(1);mean(sp);sp(2)];
            y=dev_query(bank,W,a,support_samples); y=y(:,:,use);
            if ~all(isfinite(y),'all'),continue,end
            f1=sum(y.*reshape(w(use),1,1,[]),3); f=f1([1,3],:);
            de=diff(f,1,1)/diff(sp);
            gd=[de(1),de(1)+de(3)];
            if isfinite(lg),g=(1-blend)*[lg lg]+blend*gd;else,g=gd;end
            fy=f1(:,2); fym=0;
            if all(fy>=0),fym=min(fy);elseif all(fy<=0),fym=max(fy);end
            paired=[blend*de(2),fym];
            src=2;support=sp(:)';return
        end
    end
    if isfinite(lg),g=[lg lg]; src=1;support=ss(:)';return,end
end
end
