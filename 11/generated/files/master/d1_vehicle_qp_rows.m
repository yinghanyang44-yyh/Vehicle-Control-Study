function Q=d1_vehicle_qp_rows(Q,M)
% Add source/synchronizer/shaft/shared-HV rows to the existing MCQP QP.
if ~isfield(M,'D1_rows'),return,end
E=M.D1_rows;
assert(size(E.A,2)==3&&size(E.A,1)==numel(E.b)&&all(isfinite([E.A(:);E.b])));
Q.A=[Q.A;E.A];Q.b=[Q.b;E.b];Q.D1_source_rows=E;
end
