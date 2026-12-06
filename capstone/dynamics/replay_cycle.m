function C = replay_cycle(robot, P, ops, cand, mLoad)
% Full-cycle replay with a different candidate per operation:
%   O1 -> grasp wait -> O2 -> release wait -> O3, as one continuous run.
% cand : 1x3 struct array (type, v, a) for O1, O2, O3
% O1, O3 and the grasp wait carry the gripper only; O2 and the release
% wait also carry the part.
rb0 = add_payload(robot, P, 0);
rbL = add_payload(robot, P, mLoad);
dt  = 1/P.fs;

Y1 = build_operation(ops.O1, cand(1).type, cand(1).v, cand(1).a, P);
Y2 = build_operation(ops.O2, cand(2).type, cand(2).v, cand(2).a, P);
Y3 = build_operation(ops.O3, cand(3).type, cand(3).v, cand(3).a, P);
seg = { {Y1, rb0}, {hold_pose(ops.O1(end,:), P.tWait, dt), rb0}, ...
        {Y2, rbL}, {hold_pose(ops.O2(end,:), P.tWait, dt), rbL}, {Y3, rb0} };

C.t = []; C.qd = []; C.tau = [];
t0 = 0;
for k = 1:numel(seg)
    Y = seg{k}{1};
    tau = inv_dynamics(seg{k}{2}, Y.q, Y.qd, Y.qdd, P);
    i0 = 1; if k > 1, i0 = 2; end                % skip the shared point
    C.t   = [C.t;   t0 + Y.t(i0:end)];
    C.qd  = [C.qd;  Y.qd(i0:end,:)];
    C.tau = [C.tau; tau(i0:end,:)];
    t0 = t0 + Y.t(end);
end
C.T = t0;
C.E = compute_energy(C.t, C.qd, C.tau, P);
end

function Y = hold_pose(q, Tw, dt)
Y.t   = (0:dt:Tw)';
Y.q   = repmat(q, numel(Y.t), 1);
Y.qd  = zeros(numel(Y.t), 6);
Y.qdd = zeros(numel(Y.t), 6);
end
