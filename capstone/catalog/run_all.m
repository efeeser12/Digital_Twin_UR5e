%% Week 10 - Candidate catalog and time-series dataset
% 3 operations x 3 payloads x 12 candidates = 108 trajectories
% Outputs:
%   catalog/catalog_<ver>_<scenario>.csv   one summary row per trajectory (MILP input)
%   catalog/waits_<ver>_<scenario>.csv     grasp/release wait energy (for full-cycle totals)
%   data/dataset_<ver>_<scenario>.csv/.mat every time sample (q, qd, qdd, tau, power)
clearvars -except scenario; clc; close all;
if ~exist("scenario","var"), scenario = "A"; end
P     = params(scenario);
ver   = "v2";                                  % bump when parameters change
robot = loadrobot(P.robotName, "DataFormat", "row");
load(fullfile("data","operations_"+P.scenario+".mat"), "ops");
tableBox = collisionBox(P.table.size(1), P.table.size(2), P.table.size(3));
tableBox.Pose = trvec2tform(P.table.pos);

% Candidates C01..C12 = (type, v, a) combinations
cand = [];
for type = P.trajTypes
    for v = P.vLevels
        for a = P.aLevels
            cand = [cand; struct("type",type,"v",v,"a",a)]; %#ok<AGROW>
        end
    end
end
opNames = ["O1","O2","O3"];

% Payload models (gripper only / gripper + part), built once
rbLoad = containers.Map("KeyType","double","ValueType","any");
for mL = P.loads, rbLoad(mL) = add_payload(robot, P, mL); end

K = table(); DS = cell(0,1);
nTot = numel(opNames)*numel(P.loads)*numel(cand); cnt = 0; tic;
for o = opNames
    for mL = P.loads
        mPhys = 0; if o == "O2", mPhys = mL; end  % the part is only carried in O2
        rb = rbLoad(mPhys);
        for c = 1:numel(cand)
            cnt = cnt + 1;
            A   = cand(c);
            cid = sprintf("C%02d", c);
            Y   = build_operation(ops.(o), A.type, A.v, A.a, P);
            tau = inv_dynamics(rb, Y.q, Y.qd, Y.qdd, P);
            E   = compute_energy(Y.t, Y.qd, tau, P);
            [ok, reason] = check_feasibility(Y, tau, P.mGripper + mPhys, P, robot, tableBox);

            r = table(o, string(cid), A.type, A.v, A.a, mL, Y.T, ...
                E.Em_J/3600, E.EmPos_J/3600, (E.EmPos_J + E.Ecu_J)/3600, E.Eel_Wh, ...
                ok, string(reason), ...
                'VariableNames', ["op_id","cand_id","traj_type","v_lvl","a_lvl","load_kg","T_s", ...
                "E_mech_Wh","E_mechPos_Wh","E_motion_Wh","E_elec_Wh","feasible","reason"]);
            tp = max(abs(tau),[],1); vp = max(abs(Y.qd),[],1); ap = max(abs(Y.qdd),[],1);
            for j = 1:6
                r.("tau_peak_j"+j) = tp(j);
                r.("qd_peak_j"+j)  = vp(j);
                r.("qdd_peak_j"+j) = ap(j);
            end
            r.scenario = P.scenario;
            r.version  = ver;
            K = [K; r]; %#ok<AGROW>

            % time series
            n  = numel(Y.t);
            id = repmat(sprintf("%s_%s_L%d", o, cid, mL), n, 1);
            DS{end+1} = [table(id, repmat(o,n,1), repmat(string(cid),n,1), repmat(mL,n,1), Y.t, ...
                'VariableNames',["traj_id","op_id","cand_id","load_kg","t"]), ...
                array2table([Y.q Y.qd Y.qdd tau E.Pm E.Pel], 'VariableNames', ...
                ["q"+(1:6) "qd"+(1:6) "qdd"+(1:6) "tau"+(1:6) "P_mech" "P_el"])]; %#ok<AGROW>

            status = "OK"; if ~ok, status = reason; end
            fprintf("[%3d/%d] %s %s L=%d  %-9s v=%.1f a=%.1f  T=%.2fs  E_el=%.4fWh  %s\n", ...
                cnt, nTot, o, cid, mL, A.type, A.v, A.a, Y.T, E.Eel_Wh, status);
        end
    end
end
fprintf("Elapsed: %.1f min\n", toc/60);

%% Grasp / release waits
W = table();
qPick = ops.O1(end,:); qPlace = ops.O2(end,:);
tw = (0:1/P.fs:P.tWait)'; z = zeros(numel(tw),6);
for mL = P.loads
    for w = ["W1_grasp","W2_release"]
        if w == "W1_grasp", q = qPick; m = 0; else, q = qPlace; m = mL; end
        tauW = inv_dynamics(rbLoad(m), repmat(q,numel(tw),1), z, z, P);
        Ew   = compute_energy(tw, z, tauW, P);
        W = [W; table(w, mL, P.tWait, Ew.Eel_Wh, (Ew.EmPos_J+Ew.Ecu_J)/3600, P.scenario, ver, ...
            'VariableNames',["wait_id","load_kg","T_s","E_elec_Wh","E_motion_Wh","scenario","version"])]; %#ok<AGROW>
    end
end

%% Save
if ~exist("catalog","dir"), mkdir catalog; end
writetable(K, fullfile("catalog","catalog_"+ver+"_"+P.scenario+".csv"));
writetable(W, fullfile("catalog","waits_"+ver+"_"+P.scenario+".csv"));
dataset = vertcat(DS{:});
writetable(dataset, fullfile("data","dataset_"+ver+"_"+P.scenario+".csv"));
save(fullfile("data","dataset_"+ver+"_"+P.scenario+".mat"), "dataset", "K", "W", "P");
fprintf("\nCatalog: %d rows, feasible: %d, infeasible: %d\n", height(K), sum(K.feasible), sum(~K.feasible));
fprintf("Dataset: %d rows (time samples)\n", height(dataset));
