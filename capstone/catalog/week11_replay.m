%% Week 11 - Full-cycle replay of the selected configurations
% Reads the MILP selections from the optimization team, runs each one as a
% single continuous cycle and compares with the catalog sums (target <= 5%).
% Inputs : catalog/secilen_konfigurasyonlar.csv
%          data/operations_A.mat, data/operations_B.mat (from main.m)
% Outputs: catalog/replay_sablon_filled.csv  (template filled for the team)
%          catalog/replay_check.csv          (expected vs measured, deviation)
clearvars; clc;
robot = loadrobot("universalUR5e", "DataFormat", "row");
opts  = detectImportOptions(fullfile("catalog","secilen_konfigurasyonlar.csv"));
opts  = setvartype(opts, ["secim_id","scenario","profil","O1","O2","O3"], "string");
S     = readtable(fullfile("catalog","secilen_konfigurasyonlar.csv"), opts);

n = height(S);
T_meas = zeros(n,1); Em_meas = zeros(n,1); Ee_meas = zeros(n,1);
for i = 1:n
    P = params(S.scenario(i));
    load(fullfile("data","operations_"+P.scenario+".mat"), "ops");
    cand = [cand_from_id(S.O1(i), P), cand_from_id(S.O2(i), P), cand_from_id(S.O3(i), P)];
    C = replay_cycle(robot, P, ops, cand, S.load_kg(i));
    T_meas(i)  = C.T;
    Em_meas(i) = (C.E.EmPos_J + C.E.Ecu_J) / 3600;
    Ee_meas(i) = C.E.Eel_Wh;
    fprintf("[%2d/%d] %-18s T = %.2f s  E_motion = %.5f Wh  E_elec = %.5f Wh\n", ...
        i, n, S.secim_id(i), T_meas(i), Em_meas(i), Ee_meas(i));
end

%% Deviation from the catalog sums
dev = @(meas, exp) 100*abs(meas - exp)./abs(meas);
R = table(S.secim_id, S.scenario, S.load_kg, S.profil, ...
    S.beklenen_T_s, T_meas, dev(T_meas, S.beklenen_T_s), ...
    S.beklenen_E_motion_Wh, Em_meas, dev(Em_meas, S.beklenen_E_motion_Wh), ...
    S.beklenen_E_elec_Wh, Ee_meas, dev(Ee_meas, S.beklenen_E_elec_Wh), ...
    'VariableNames', ["secim_id","scenario","load_kg","profil", ...
    "T_exp_s","T_meas_s","T_dev_pct","Emotion_exp_Wh","Emotion_meas_Wh","Emotion_dev_pct", ...
    "Eelec_exp_Wh","Eelec_meas_Wh","Eelec_dev_pct"]);
R.pass = max([R.T_dev_pct R.Emotion_dev_pct R.Eelec_dev_pct], [], 2) <= 100*P.devMax;

fprintf("\nMax deviation: T %.3f %%, E_motion %.3f %%, E_elec %.3f %%  (target <= %.0f %%)\n", ...
    max(R.T_dev_pct), max(R.Emotion_dev_pct), max(R.Eelec_dev_pct), 100*P.devMax);
fprintf("Passed: %d / %d\n", sum(R.pass), n);

%% Save
F = table(S.secim_id, T_meas, Em_meas, Ee_meas, 'VariableNames', ...
    ["secim_id","olculen_T_s","olculen_E_motion_Wh","olculen_E_elec_Wh"]);
writetable(F, fullfile("catalog","replay_sablon_filled.csv"));
writetable(R, fullfile("catalog","replay_check.csv"));
disp("Saved: catalog/replay_sablon_filled.csv, catalog/replay_check.csv");

function c = cand_from_id(id, P)
% C01..C12 -> (type, v, a), same order as run_all
k = sscanf(char(id), "C%d");
[ia, iv, it] = ind2sub([numel(P.aLevels) numel(P.vLevels) numel(P.trajTypes)], k);
c = struct("type", P.trajTypes(it), "v", P.vLevels(iv), "a", P.aLevels(ia));
end
