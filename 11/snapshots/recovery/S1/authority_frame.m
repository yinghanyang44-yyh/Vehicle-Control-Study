function out=authority_frame(action,k,value)
% A controller Output publishes before its direct-feedthrough F1 and MSS loads.
persistent frame
switch action
    case 'reset'
        frame=[]; out=[];
    case 'publish'
        assert(value.tick==k && (isempty(frame) || k==frame.tick+1),'Direct:PublishClock');
        frame=value; out=[];
    case 'ordinary_recovery'
        out=~isempty(frame) && frame.tick==k && frame.owner==1 && strcmp(frame.phase,'ACTIVE') && ...
            frame.W_rear && ~frame.admit && frame.mode==value;
    case 'read'
        assert(~isempty(frame) && frame.tick==k,'Direct:ConsumerClock');
        out=frame;
    otherwise
        error('Direct:Action','Unknown authority operation.');
end
end
