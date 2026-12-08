function st=nn_state(st,tick,W,alpha,s,Q,v,brake,settings)
% 10 causal samples at 50 Hz, with no interpolation over missing samples.
empty=struct('ok',false,'F',NaN,'s',NaN);
if isempty(st)
    st=struct('x',nan(10,4,4),'basis',nan(10,2,3,4),...
        'w',nan(4,2),'joint',nan(4,3),'tick',nan(4,1),...
        'brake_ok',true(4,1),'slice',repmat(empty,1,4));
end
passive=abs(brake(:)+.5)<=1e-9;
st.brake_ok=st.brake_ok & passive;
st.w(~passive,:)=NaN;
st.joint(~passive,:)=NaN;
st.slice(~passive)=empty;
if mod(tick,40)==0
    st.x(1:9,:,:)=st.x(2:10,:,:);st.x(10,:,:)=nan;
    st.basis(1:9,:,:,:)=st.basis(2:10,:,:,:);st.basis(10,:,:,:)=nan;
    st.w(:)=nan;st.tick(:)=nan;st.joint(:)=nan;
    for i=1:4
        speed_ok=isfinite(v(i)) && v(i)>2 && (settings.layer==0 || (v(i)>=3 && v(i)<=22));
        if st.brake_ok(i) && isfinite(W(i)) && W(i)>=300 && speed_ok
            st.x(10,:,i)=[s(i),alpha(i),W(i),Q(i)];
            st.basis(10,:,:,i)=nn_query(settings.bank,W(i),s(i),alpha(i),v(i),settings.layer);
        end
        x=st.x(:,:,i);b=st.basis(:,:,:,i);
        if any(~isfinite(x),'all') || any(~isfinite(b),'all'),continue,end
        [w,f]=nn_predict(settings.bank,x(:,1),x(:,2),x(:,3),x(:,4),b,settings.nominal);
        if strcmp(settings.mode,'ls')
            rhs=x(:,4)./x(:,3);A=sum(b(:,:,[1 3]),3)./x(:,3);
            vq=A(:,2)-A(:,1);den=vq'*vq;
            if den==0,h=.5;else,h=min(1,max(0,(vq'*(rhs-A(:,1)))/den));end
            w=[1-h h];f=w*reshape(b(10,:,:),2,3);
        end
        st.w(i,:)=w;st.tick(i)=tick;st.joint(i,:)=f;
    end
    st.brake_ok(:)=true;
end
st.live=passive & all(isfinite(st.w),2) & tick-st.tick<40;
if mod(tick,20)==0,st.slice(:)=empty;end
end
