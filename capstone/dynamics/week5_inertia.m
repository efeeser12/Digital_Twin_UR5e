%% Week 5 - Inertia and payload parameters
clearvars -except scenario; clc;
if ~exist("scenario","var"), scenario = "A"; end
P     = params(scenario);
robot = loadrobot(P.robotName, "DataFormat", "row");
load(fullfile("data","task_points_"+P.scenario+".mat"), "qTask", "names");

%% 1) Link inertia table from the URDF
fprintf("%-18s %8s %26s %s\n","Body","Mass[kg]","CoM [m]","Inertia [Ixx Iyy Izz] [kg m^2]");
mTot = 0; T = table();
for i = 1:robot.NumBodies
    b = robot.Bodies{i};
    if b.Mass < 1e-6, continue; end
    fprintf("%-18s %8.3f   [%7.4f %7.4f %7.4f]   [%.4f %.4f %.4f]\n", ...
        b.Name, b.Mass, b.CenterOfMass, b.Inertia(1:3));
    T = [T; table(string(b.Name), b.Mass, b.CenterOfMass, b.Inertia(1:3), ...
        'VariableNames',["Body","Mass_kg","CoM_m","Ixx_Iyy_Izz"])]; %#ok<AGROW>
    mTot = mTot + b.Mass;
end
fprintf("Total arm mass: %.2f kg  (datasheet: 20.6 kg incl. cable)\n\n", mTot);
writetable(T, fullfile("data","inertia_table.csv"));

%% 2) Gravity torque at the pick pose for each payload
qPick = qTask(2,:);
fprintf("Gravity torque at '%s' [Nm]\n", names(2));
fprintf("%-10s %-10s %s\n","Part[kg]","Total[kg]","tau_g (j1..j6)");
for mL = P.loads
    rb = add_payload(robot, P, mL);
    tg = gravityTorque(rb, qPick);
    fprintf("%-10.1f %-10.2f %s\n", mL, P.mGripper+mL, mat2str(round(tg,2)));
    if any(abs(tg) ./ (P.tauUse*P.tauMax) > 1), warning("Static torque limit exceeded!"); end
end
fprintf("\nExpected: shoulder (j2) and elbow (j3) torque grow with payload; j1 ~ 0\n");
fprintf("(base axis is vertical, gravity does not turn it).\n");
