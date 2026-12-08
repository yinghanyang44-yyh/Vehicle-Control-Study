function [w,force,x]=nn_predict(B,s,a,W,Q,basis,nominal)
% Input packing is sample-major for states, then candidate-major for residuals.
s=s(:);a=a(:);W=W(:);Q=Q(:);
assert(numel(s)==10 && all(W>0) && isequal(size(basis),[10 2 3]));
x1=[s,a,W/nominal,Q./W];
qhat=sum(basis(:,:,[1 3]),3)./W;
r=zeros(10,10);r(:,1:2)=Q./W-qhat;
x=[reshape(x1.',1,[]),reshape(r,1,[])];
h1=tanh(x*B.A1+B.b1);h2=tanh(h1*B.A2+B.b2);
z=h2*B.A3+B.b3;
w=exp(z-max(z));w=w/sum(w);
force=w*reshape(basis(end,:,:),2,3);
end
