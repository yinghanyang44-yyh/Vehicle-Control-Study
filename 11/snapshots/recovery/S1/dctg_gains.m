function [gm,ga,gd]=dctg_gains(Y,mode,main,aux)
% Same signed lossy mappings as #29 rear_gains/D1. In neutral no rear delivery.
g=4;l=99/31;eta=.96*.98;gm=0;ga=0;gd=0;
if mode==1,gm=g;
elseif mode==3,gm=g;ga=g;
elseif mode==2
    p=main*mean(Y.omega_radps(3:4));q=3.6;
    if p>0,q=q*eta;elseif p<0,q=q/eta;end
    gm=g*(1+q);
elseif mode==4
    v=NaN;
    if isfield(Y.rear,'aux_relative_radps'),v=sign(aux)*Y.rear.aux_relative_radps;end
    q=3.96;
    if v>1e-9,q=q/eta;elseif v< -1e-9,q=q*eta;end
    gm=g;ga=l+(l-g)*q;gd=-l*(1+q);
end
end
