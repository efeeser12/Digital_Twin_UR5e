%% Week 7 - Work-energy consistency
% Frictionless motion that starts and ends at rest:
%   integral(sum(tau_i*qd_i)) = dK + dV = 0 + dV
% With friction the difference is the energy lost in friction (> 0).
clearvars -except scenario; clc; close all;
if ~exist("scenario","var"), scenario = "A"; end
P     = params(scenario);
robot = loadrobot(P.robotName, "DataFormat", "row");
load(fullfile("data","task_points_"+P.scenario+".mat"), "qTask");

moves = { [2 1], "pick -> pick_approach (lift)";
          [1 2], "pick_approach -> pick (lower)";
          [2 4], "pick -> place (transfer)" };
T = 1.5;

fprintf("%-32s %-5s %10s %10s %9s %10s\n","Move","fs","W[J]","dV[J]","Err[%]","Fric[J]");
for mL = [0 4]
    rb   = add_payload(robot, P, mL);
    mTot = sum(cellfun(@(b) b.Mass, rb.Bodies));
    fprintf("--- part %d kg ---\n", mL);
    for h = 1:size(moves,1)
        ij = moves{h,1};
        for fs = [100 1000]
            t = (0:1/fs:T)';
            [q,qd,qdd] = quinticpolytraj([qTask(ij(1),:)' qTask(ij(2),:)'], [0 T], t');
            q = q'; qd = qd'; qdd = qdd';
            [~, tauRB, tauF] = inv_dynamics(rb, q, qd, qdd, P);
            W   = trapz(t, sum(tauRB.*qd, 2));          % frictionless work
            Wf  = trapz(t, sum(tauF .*qd, 2));          % friction loss
            c0  = centerOfMass(rb, q(1,:));  c1 = centerOfMass(rb, q(end,:));
            dV  = mTot * 9.81 * (c1(3) - c0(3));
            err = 100 * abs(W - dV) / max(abs(dV), 1e-3);
            fprintf("%-32s %-5d %10.4f %10.4f %9.3f %10.3f\n", moves{h,2}, fs, W, dV, err, Wf);
        end
    end
end
fprintf("\nLift: W > 0, lower: W < 0. Transfer keeps the height, so W ~ 0;\n");
fprintf("look at the absolute difference there, not the percentage.\n");

%% Power and cumulative energy (lift, 4 kg, 100 Hz)
rb = add_payload(robot, P, 4);
t  = (0:1/P.fs:T)';
[q,qd,qdd] = quinticpolytraj([qTask(2,:)' qTask(1,:)'], [0 T], t');
q = q'; qd = qd'; qdd = qdd';
tau = inv_dynamics(rb, q, qd, qdd, P);
E   = compute_energy(t, qd, tau, P);

figure("Position",[100 100 900 600]);
subplot(2,1,1); plot(t, tau.*qd, "LineWidth",1.2); hold on
plot(t, E.Pm, "k", "LineWidth",2); grid on
ylabel("P [W]"); title("Mechanical power (joints + total), lift, 4 kg");
legend(["j"+(1:6) "total"], "Location","eastoutside");
subplot(2,1,2); plot(t, E.EmCum_Wh*3600, "k", "LineWidth",2); grid on
xlabel("t [s]"); ylabel("E [J]"); title("Cumulative mechanical energy");
exportgraphics(gcf, fullfile("figures","week7_power_energy_"+P.scenario+".png"), "Resolution",200);
