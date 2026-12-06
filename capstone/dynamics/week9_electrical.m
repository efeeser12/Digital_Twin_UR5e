%% Week 9 - Electrical energy model and calibration
%   Pel = sum(max(tau_i*qd_i,0)) + sum(R_i*I_i^2) + Pctrl,  I_i = tau_i/(kt_i*N_i)
% Reference: UR5e datasheet, typical average power ~200 W
clearvars -except scenario; clc; close all;
if ~exist("scenario","var"), scenario = "A"; end
P     = params(scenario);
robot = loadrobot(P.robotName, "DataFormat", "row");
load(fullfile("data","operations_"+P.scenario+".mat"), "ops");

%% Reference cycle: quintic, v = 0.7, a = 1.0, 2 kg
C = simulate_cycle(robot, P, ops, "quintic", 0.7, 1.0, 2);
E = C.E;
fprintf("Reference cycle: quintic, v=0.7, a=1.0, 2 kg,  T = %.2f s\n\n", C.T);
fprintf("%-30s %10s %10s %8s\n","Component","E [J]","E [Wh]","Share[%]");
labels = ["Net mechanical work (info)", "Positive mechanical work", "Copper + holding loss", "Controller base load"];
vals   = [E.Em_J, E.EmPos_J, E.Ecu_J, E.Ectrl_J];
for k = 1:4
    share = 100*vals(k)/E.Eel_J; if k == 1, share = NaN; end
    fprintf("%-30s %10.2f %10.5f %8.1f\n", labels(k), vals(k), vals(k)/3600, share);
end
fprintf("%-30s %10.2f %10.5f %8.1f\n", "TOTAL ELECTRICAL", E.Eel_J, E.Eel_Wh, 100);
Pavg = E.Eel_J / C.T;
fprintf("\nAverage electrical power: %.1f W   (datasheet typical: ~200 W)\n", Pavg);
eta = E.EmPos_J / (E.EmPos_J + E.Ecu_J);
fprintf("Motor efficiency eta = Em+/(Em+ + Ecu) = %.1f %%  (literature: ~84 %%)\n", 100*eta);

%% Pctrl needed to reach 200 W
Ptarget = 200;
PctrlReq = P.Pctrl + (Ptarget - Pavg);
fprintf("Pctrl needed for 200 W ~ %.0f W (now %.0f W)\n", PctrlReq, P.Pctrl);

%% Sensitivity to Pctrl
fprintf("\nSensitivity (same cycle):\n%-10s %12s %12s\n","Pctrl[W]","E_el[Wh]","P_avg[W]");
for pc = [50 90 150 PctrlReq]
    P2 = P; P2.Pctrl = pc;
    E2 = compute_energy(C.t, C.qd, C.tau, P2);
    fprintf("%-10.0f %12.5f %12.1f\n", pc, E2.Eel_Wh, E2.Eel_J/C.T);
end

%% Power and cumulative energy
figure("Position",[100 100 1000 650]);
subplot(2,1,1);
plot(C.t, E.Pm, "LineWidth",1.2); hold on; plot(C.t, E.Pel, "LineWidth",1.2); grid on
ylabel("P [W]"); legend("Mechanical","Electrical","Location","best");
title("Power - full cycle (quintic, v=0.7, a=1.0, 2 kg)");
bounds = [1; find(C.label(2:end) ~= C.label(1:end-1)) + 1];
for s = bounds'
    xline(C.t(s), ":", C.label(s), "LabelVerticalAlignment","bottom", "HandleVisibility","off");
end
subplot(2,1,2);
plot(C.t, E.EmCum_Wh, "LineWidth",1.5); hold on; plot(C.t, E.EelCum_Wh, "LineWidth",1.5); grid on
xlabel("t [s]"); ylabel("E [Wh]"); legend("Mechanical work (Wh)","Electrical energy (Wh)","Location","northwest");
title("Cumulative energy");
exportgraphics(gcf, fullfile("figures","week9_energy_"+P.scenario+".png"), "Resolution",200);
