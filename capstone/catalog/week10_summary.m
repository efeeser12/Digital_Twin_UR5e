%% Week 10 - Catalog summary: feasibility, failure codes, time-energy plot
clearvars -except scenario; clc; close all;
if ~exist("scenario","var"), scenario = "A"; end
P    = params(scenario);
ver  = "v2";
file = fullfile("catalog","catalog_"+ver+"_"+P.scenario+".csv");
opts = detectImportOptions(file);
opts = setvartype(opts, ["op_id","cand_id","traj_type","reason","scenario","version"], "string");
K = readtable(file, opts);
K.reason(ismissing(K.reason)) = "";            % empty column when all are feasible

fprintf("Candidates: %d   Feasible: %d   Infeasible: %d\n\n", height(K), sum(K.feasible), sum(~K.feasible));
fprintf("Failure codes:\n");
for code = ["F01","F02","F03","F04","F05","F06","F07"]
    n = sum(contains(K.reason, code));
    if n > 0, fprintf("  %s : %d candidates\n", code, n); end
end

fprintf("\nFastest / lowest-energy FEASIBLE candidate per operation (2 kg):\n");
for o = ["O1","O2","O3"]
    S = K(K.op_id == o & K.load_kg == 2 & K.feasible == 1, :);
    [~, i1] = min(S.T_s); [~, i2] = min(S.E_motion_Wh); [~, i3] = min(S.E_elec_Wh);
    fprintf("  %s  fastest: %s (%.2f s)   min motion E: %s (%.4f Wh)   min total E: %s (%.4f Wh)\n", ...
        o, S.cand_id(i1), S.T_s(i1), S.cand_id(i2), S.E_motion_Wh(i2), S.cand_id(i3), S.E_elec_Wh(i3));
end

%% Time vs motion energy (O2, all payloads)
figure("Position",[100 100 1150 420]);
loads = unique(K.load_kg)';
for i = 1:numel(loads)
    subplot(1, numel(loads), i); hold on; grid on
    S = K(K.op_id == "O2" & K.load_kg == loads(i), :);
    for type = ["quintic","trapezoid"]
        m = S.traj_type == type;
        scatter(S.T_s(m & S.feasible==1), S.E_motion_Wh(m & S.feasible==1)*3600, 50, "filled", ...
            "DisplayName", type+" (feasible)");
        scatter(S.T_s(m & S.feasible==0), S.E_motion_Wh(m & S.feasible==0)*3600, 60, "x", ...
            "LineWidth",1.5, "DisplayName", type+" (infeasible)");
    end
    xlabel("Duration T [s]"); ylabel("Motion energy [J]");
    title(sprintf("O2, part = %d kg", loads(i)));
    if i == 1, legend("Location","northeast"); end
end
sgtitle("Candidate catalog (scenario " + P.scenario + "): duration vs motion energy");
exportgraphics(gcf, fullfile("figures","week10_time_energy_"+P.scenario+".png"), "Resolution",200);
