function [ok, reason, D] = check_feasibility(Y, tau, mPayload, P, robot, tableBox)
% Physical feasibility of one candidate. Returns the failure codes.
%   F01 joint position   F02 joint velocity   F03 joint acceleration
%   F04 torque > tauUse*tauMax                F05 near singularity (w < wMin)
%   F06 payload > capacity                    F07 table collision
% Singularity and collision are checked along the path (every 5th sample).
tol = 1e-6;
codes = strings(0);
D.qdRatio  = max(abs(Y.qd),[],1)  ./ P.qdMax;
D.qddRatio = max(abs(Y.qdd),[],1) ./ P.qddMax;
D.tauRatio = max(abs(tau),[],1)   ./ (P.tauUse*P.tauMax);

if any(Y.q < P.qLim(:,1)' - tol | Y.q > P.qLim(:,2)' + tol, "all"), codes(end+1) = "F01"; end
if any(D.qdRatio  > 1 + tol), codes(end+1) = "F02"; end
if any(D.qddRatio > 1 + tol), codes(end+1) = "F03"; end
if any(D.tauRatio > 1 + tol), codes(end+1) = "F04"; end

idx = unique([1:5:size(Y.q,1), size(Y.q,1)]);
wmin = inf; hit = false;
for k = idx
    J = geometricJacobian(robot, Y.q(k,:), P.ee);
    wmin = min(wmin, sqrt(abs(det(J*J'))));
    c = checkCollision(robot, Y.q(k,:), {tableBox}, "IgnoreSelfCollision","on");
    hit = hit || c(end);
end
D.wmin = wmin;
if wmin < P.wMin, codes(end+1) = "F05"; end
if mPayload > P.payloadMax + tol, codes(end+1) = "F06"; end
if hit, codes(end+1) = "F07"; end

ok = isempty(codes);
reason = strjoin(codes, ";");
end
