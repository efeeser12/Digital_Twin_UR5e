%% Scenario B - choosing the far place point
% Sweeps place points around the robot and checks, for the loaded move O2:
%   reachability (IK), manipulability, static load with 4 kg and peak
%   torque ratio of the mildest and the most aggressive candidate.
% A good point: aggressive candidate > 1 (fails F04), mild candidate < 1.
clearvars; clc;
P     = params("B");
robot = loadrobot(P.robotName, "DataFormat", "row");
rb4   = add_payload(robot, P, 4);
lim   = P.tauUse * P.tauMax;
up    = [0 0 P.hApproach];
pose  = @(p) trvec2tform(p) * rotm2tform(P.Rtool);
ik    = inverseKinematics("RigidBodyTree", robot);
ik.SolverParameters.MaxIterations = 1500;
W     = ones(1,6);

% pick side is the same as scenario A
qPA = ik(P.ee, pose(P.pPick + up), W, P.qHome);
qPi = ik(P.ee, pose(P.pPick),      W, qPA);

radii  = [0.65 0.70 0.75 0.80];
angles = [60 90 120];                          % deg, measured from +x
fprintf("%-6s %-6s %-22s %-4s %-7s %-10s %-10s %-10s\n", ...
    "r[m]","ang","place [m]","IK","w_min","static","mild","aggr.");
for r = radii
    for ang = angles
        p = [r*cosd(ang) r*sind(ang) P.pPlace(3)];
        [qAA, i1] = ik(P.ee, pose(p + up), W, qPA);
        [qAp, i2] = ik(P.ee, pose(p),      W, qAA);
        if i1.Status ~= "success" || i2.Status ~= "success"
            fprintf("%-6.2f %-6d %-22s %-4s\n", r, ang, mat2str(round(p,3)), "no"); continue
        end
        J1 = geometricJacobian(robot, qAA, P.ee); J2 = geometricJacobian(robot, qAp, P.ee);
        wmin = min(sqrt(abs(det(J1*J1'))), sqrt(abs(det(J2*J2'))));

        rStatic = max(abs(gravityTorque(rb4, qAp)) ./ lim);

        ops2 = [qPi; qPA; qAA; qAp];
        Ym = build_operation(ops2, "quintic",   0.4, 0.5, P);
        Ya = build_operation(ops2, "trapezoid", 1.0, 1.0, P);
        rMild = max(max(abs(inv_dynamics(rb4, Ym.q, Ym.qd, Ym.qdd, P))) ./ lim);
        rAggr = max(max(abs(inv_dynamics(rb4, Ya.q, Ya.qd, Ya.qdd, P))) ./ lim);

        flag = "";
        if rAggr > 1 && rMild < 1, flag = "  <-- good"; end
        fprintf("%-6.2f %-6d %-22s %-4s %-7.4f %-10.2f %-10.2f %-10.2f%s\n", ...
            r, ang, mat2str(round(p,3)), "ok", wmin, rStatic, rMild, rAggr, flag);
    end
end
fprintf("\nRatios are peak |tau| / (tauUse*tauMax), 4 kg part, O2 only.\n");
fprintf("Put the chosen point into params.m (scenario B, P.pPlace).\n");
