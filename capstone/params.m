function P = params(scenario)
% Project parameters. Every module reads its numbers from here.
% scenario "A": compact cell (default), "B": wide cell with a far place point.
% Sources: [DS] datasheet, [LIT] literature, [DD] design decision, [AS] assumption
% All coordinates are in the base frame of loadrobot("universalUR5e").

if nargin < 1, scenario = "A"; end
P.scenario = string(scenario);

%% Robot [DS]
P.robotName  = "universalUR5e";
P.ee         = "tool0";
P.payloadMax = 5.0;                              % kg
P.qLim   = deg2rad(360) * [-1 1] .* ones(6,1);   % rad, 6x2
P.qdMax  = deg2rad(180) * ones(1,6);             % rad/s
P.tauMax = [150 150 150 28 28 28];               % Nm, joint rating
P.tauUse = 0.8;                                  % [AS] 20% margin on peak joint torque

%% Acceleration limit [AS] - not published by UR
P.qddMax = 8.0 * ones(1,6);                      % rad/s^2, calibrated (4 -> 8)

%% Cell [DD]
P.table.size = [1.2 0.8 0.05];                   % m
P.table.pos  = [0.35 0 -0.03];                   % box center, m
P.qHome  = [0 -pi/2 pi/2 -pi/2 -pi/2 0];         % rad
P.pPick  = [0.45 -0.30 0.20];                    % m, flange position at pick
P.pPlace = [0.45  0.30 0.20];                    % m, flange position at place
P.hApproach = 0.10;                              % m, approach/retract height
P.Rtool  = [1 0 0; 0 -1 0; 0 0 -1];              % tool pointing down (Rx(pi))
P.tWait  = 0.5;                                  % s, grasp/release wait

%% Operations [DD]
% O1: home -> pick           gripper only
% O2: pick -> place          gripper + part
% O3: place -> home          gripper only
P.ops = ["O1","O2","O3"];

%% Candidate levels [DD]
P.trajTypes  = ["quintic","trapezoid"];
P.vLevels    = [0.40 0.70 1.00];                 % fraction of qdMax
P.aLevels    = [0.50 1.00];                      % fraction of qddMax
P.loads      = [0 2 4];                          % kg, part mass
P.mGripper   = 0.9;                              % kg [AS]
P.gripperCoM = [0 0 0.06];                       % m, w.r.t. tool0 [AS]

%% Sampling
P.fs = 100;                                      % Hz

%% Friction [LIT: Scalera & Gasparetto 2024, Table VI, converted to joint side]
% Fc = N*(Tc_dir + Tc_rev)/2,  Fv = N^2*kv
P.Fc = [8.24 10.52 7.90 1.43 1.06 1.63];         % Nm
P.Fv = [4.75 10.73 3.82 2.95 1.14 1.88];         % Nm*s/rad

%% Motor + gearbox inertia seen at the joint: N^2*(Jm + Jr) [LIT]
P.Jrot = [1.71 1.71 1.71 0.211 0.211 0.211];     % kg*m^2

%% Electrical model [LIT: Scalera & Gasparetto 2024]
P.N     = 100 * ones(1,6);                       % harmonic drive ratio
P.kt    = [0.1091 0.1071 0.1022 0.0793 0.0744 0.0769];   % Nm/A
P.R     = [0.158 0.153 0.139 1.430 1.258 1.345];         % ohm, R = (kt/km)^2
P.Pctrl = 90;                                    % W, controller base load [DS: UR5 min power]
P.regen = false;                                 % braking energy is not recovered

%% Scenario B [DD]: part goes to a far pallet near the edge of the reach.
% Higher shoulder load and a longer base rotation -> clearer trade-off and
% some torque-limited candidates. Point chosen with scenario_b_search.m.
if P.scenario == "B"
    P.pPlace     = [0.00 0.80 0.20];             % m, ~0.80 m from the base axis
    P.table.size = [1.2 1.8 0.05];               % larger table to hold the pallet
    P.table.pos  = [0.35 0.30 -0.03];
elseif P.scenario ~= "A"
    error("Unknown scenario: %s", P.scenario);
end

%% Feasibility thresholds
P.wMin   = 1e-3;                                 % manipulability threshold
P.devMax = 0.05;                                 % full-cycle deviation target (5%)
end