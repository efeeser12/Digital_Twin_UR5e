function C = simulate_cycle(robot, P, ops, type, vLvl, aLvl, mLoad)
% Full cycle: O1 -> grasp wait -> O2 -> release wait -> O3
% O1, O3 and the grasp wait carry the gripper only; O2 and the release
% wait also carry the part.
rb0 = add_payload(robot, P, 0);
rbL = add_payload(robot, P, mLoad);
dt  = 1/P.fs;

seg = {};
Y1 = build_operation(ops.O1, type, vLvl, aLvl, P);  seg{end+1} = {Y1, rb0, "O1"};
seg{end+1} = {hold_pose(ops.O1(end,:), P.tWait, dt), rb0, "grasp"};
Y2 = build_operation(ops.O2, type, vLvl, aLvl, P);  seg{end+1} = {Y2, rbL, "O2"};
seg{end+1} = {hold_pose(ops.O2(end,:), P.tWait, dt), rbL, "release"};
Y3 = build_operation(ops.O3, type, vLvl, aLvl, P);  seg{end+1} = {Y3, rb0, "O3"};

C.t = []; C.q = []; C.qd = []; C.qdd = []; C.tau = []; C.label = strings(0,1);
t0 = 0;
for k = 1:numel(seg)
    Y = seg{k}{1}; rb = seg{k}{2};
    tau = inv_dynamics(rb, Y.q, Y.qd, Y.qdd, P);
    i0 = 1; if k > 1, i0 = 2; end                % skip the shared point
    C.t   = [C.t;   t0 + Y.t(i0:end)];
    C.q   = [C.q;   Y.q(i0:end,:)];
    C.qd  = [C.qd;  Y.qd(i0:end,:)];
    C.qdd = [C.qdd; Y.qdd(i0:end,:)];
    C.tau = [C.tau; tau(i0:end,:)];
    C.label = [C.label; repmat(seg{k}{3}, numel(Y.t)-i0+1, 1)];
    t0 = t0 + Y.t(end);
end
C.T = t0;
C.E = compute_energy(C.t, C.qd, C.tau, P);
end

function Y = hold_pose(q, Tw, dt)
% robot stands still, motors only hold against gravity
Y.t   = (0:dt:Tw)';
Y.q   = repmat(q, numel(Y.t), 1);
Y.qd  = zeros(numel(Y.t), 6);
Y.qdd = zeros(numel(Y.t), 6);
end
