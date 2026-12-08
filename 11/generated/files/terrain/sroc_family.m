function [lam,qH,qS]=sroc_family(lo,hi,censored,W,alpha,p)
% R1 family coordinate. Q-space family at the reference slip:
%   Q_lambda(s_ref) = W*[(1-l) fH + l fS](s_ref,|alpha|) + R_lambda(W),
%   R_m(W) = a_m W + b_m  from native -MyRR/r of PR25 DEVELOPMENT runs (d12),
% replacing the 032 compaction-model endpoints (S under-estimated by ~80 N).
% Right-censored intervals (hi at the motor ceiling) carry no upper information:
% lambda_hi = 1. lambda is a family coordinate, never a soil label.
c=p.sroc;n=numel(lo);lam=[zeros(n,1),ones(n,1)];qH=zeros(n,1);qS=qH;
for i=1:n
    w=min(max(W(i),2000),4250);a=min(abs(rad2deg(alpha(i))),12);
    PH=contact_v4('H',w,c.s_ref,a);PS=contact_v4('S',w,c.s_ref,a);
    qH(i)=W(i)/w*PH(1)+rprior('H',W(i),c);qS(i)=W(i)/w*PS(1)+rprior('S',W(i),c);
    den=qS(i)-qH(i);
    if den>1
        lam(i,:)=min(max(([lo(i),hi(i)]-qH(i))/den,0),1);
        if censored(i),lam(i,2)=1;end
    end
end
end
function R=rprior(m,W,c)
q=c.R_prior.(m);R=max(q(1)*W+q(2),0);
end
