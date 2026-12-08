function V=dctg_drive_envelope(V)
% Local ordinary RECOVERY request envelope. Preserve the component grade and
% speed/voltage maps, actual caps, shared DC allocation and physical guard.
V.request_policy.rating_fraction=1;
V.request_protection.Ause=V.protection.Ause;
V.request_protection.Buse=V.protection.Buse;
V.request_protection.ShaftStatic=V.protection.ShaftStatic;
V.request_protection.LGPositiveTmMax=V.protection.LGPositiveTmMax;
V.rating.stall_derate=1;
V.ordinary_recovery=true;
end
