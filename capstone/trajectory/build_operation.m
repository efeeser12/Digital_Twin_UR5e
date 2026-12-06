function Y = build_operation(qList, type, vLvl, aLvl, P)
% Builds one operation from rest-to-rest segments through the via points.
%   qList : Kx6 via points (e.g. pick -> pick_approach -> place_approach -> place)
%   type  : "quintic" | "trapezoid",  vLvl/aLvl : fraction of the limits
% Segment time comes from compute_duration, the profiles from
% quinticpolytraj / trapveltraj.
% Y: t, q, qd, qdd (Nx6), T (total), Tseg (segment times)
vmax = vLvl * P.qdMax;
amax = aLvl * P.qddMax;
dt   = 1/P.fs;
Y.t = []; Y.q = []; Y.qd = []; Y.qdd = []; Y.Tseg = [];
t0 = 0;
for s = 1:size(qList,1)-1
    qa = qList(s,:); qb = qList(s+1,:);
    [T, ta] = compute_duration(qa, qb, vmax, amax, type);
    T  = ceil(T/dt)*dt;                          % round up to the sample grid
    ts = (0:dt:T)';
    if type == "quintic"
        [q, qd, qdd] = quinticpolytraj([qa' qb'], [0 T], ts');
    else
        ta = min(ta, 0.5*T - 1e-9);              % trapveltraj needs ta < T/2
        [q, qd, qdd] = trapveltraj([qa' qb'], numel(ts), "EndTime", T, "AccelTime", ta);
        qdd(:,end) = qdd(:,end-1);               % trapveltraj gives 0 at t = T, decel is still -a there
    end
    q = q'; qd = qd'; qdd = qdd';
    if s > 1                                     % skip the shared via point
        ts = ts(2:end); q = q(2:end,:); qd = qd(2:end,:); qdd = qdd(2:end,:);
    end
    Y.t   = [Y.t;   t0 + ts];
    Y.q   = [Y.q;   q];
    Y.qd  = [Y.qd;  qd];
    Y.qdd = [Y.qdd; qdd];
    Y.Tseg(end+1) = T;
    t0 = t0 + T;
end
Y.T = t0;
Y.type = type; Y.vLvl = vLvl; Y.aLvl = aLvl;
end