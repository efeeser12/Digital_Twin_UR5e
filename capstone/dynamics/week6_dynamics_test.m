%% Week 6 - Inverse dynamics, friction and torque tests
% tau = M(q)*qdd + C(q,qd)*qd + g(q) + Jrot*qdd + tau_f
clearvars -except scenario; clc; close all;
if ~exist("scenario","var"), scenario = "A"; end
P     = params(scenario);
robot = loadrobot(P.robotName, "DataFormat", "row");
load(fullfile("data","task_points_"+P.scenario+".mat"), "qTask");
rb = add_payload(robot, P, 4);                 % heaviest case
rng(2);

%% Test 1: static -> tau = g(q)
q = qTask(2,:);  z = zeros(1,6);
t1 = inv_dynamics(rb, q, z, z, P);
fprintf("Test 1  static:           |tau(q,0,0) - g(q)|      = %.2e Nm\n", norm(t1 - gravityTorque(rb,q)));

%% Test 2: equation terms -> M*qdd + C*qd + g = inverseDynamics
q = qTask(2,:) + 0.2*randn(1,6); qd = randn(1,6); qdd = 2*randn(1,6);
M  = massMatrix(rb, q);
Cq = velocityProduct(rb, q, qd);
g  = gravityTorque(rb, q);
fprintf("Test 2  terms:            |M*qdd + C*qd + g - ID|  = %.2e Nm\n", ...
    norm((M*qdd')' + Cq + g - inverseDynamics(rb,q,qd,qdd)));

%% Test 3: M is symmetric and positive definite
fprintf("Test 3  M symmetry:       |M - M'|                 = %.2e\n", norm(M - M'));
fprintf("        min eigenvalue of M:                        %.4f  (must be > 0)\n", min(eig(M)));

%% Test 4: forward dynamics gives back the same acceleration
tauRB = inverseDynamics(rb, q, qd, qdd);
fprintf("Test 4  forward dynamics: |qdd_FD - qdd|           = %.2e rad/s^2\n", ...
    norm(forwardDynamics(rb, q, qd, tauRB) - qdd));

%% Test 5: shoulder torque grows with payload
fprintf("Test 5  shoulder torque |tau2| [Nm]: ");
for mL = P.loads
    tg = gravityTorque(add_payload(robot, P, mL), qTask(2,:));
    fprintf("%.1f kg -> %.1f   ", mL, abs(tg(2)));
end
fprintf("\n");

%% Test 6: sample motion, pick -> place, quintic, T = 1.5 s, 4 kg
T  = 1.5; t = (0:1/P.fs:T)';
[qS, qdS, qddS] = quinticpolytraj([qTask(2,:)' qTask(4,:)'], [0 T], t');
[tau6, tauRB6, tauF6] = inv_dynamics(rb, qS', qdS', qddS', P);
lim   = P.tauUse * P.tauMax;
fprintf("Test 6  peak torque / limit:  %s\n", mat2str(round(max(abs(tau6)) ./ lim, 2)));

figure("Position",[100 100 1000 700]);
for j = 1:6
    subplot(3,2,j);
    plot(t, tau6(:,j), "LineWidth",1.5); hold on
    plot(t, tauRB6(:,j), "--"); plot(t, tauF6(:,j), ":");
    yline([lim(j) -lim(j)], "r-");
    title("Joint " + j); xlabel("t [s]"); ylabel("\tau [Nm]"); grid on
    if j == 1, legend("total","rigid body","friction","limit","Location","best"); end
end
sgtitle("Inverse dynamics: pick \rightarrow place, quintic, T = 1.5 s, 4 kg");
exportgraphics(gcf, fullfile("figures","week6_torque_"+P.scenario+".png"), "Resolution",200);

%% Friction model
v = linspace(-pi, pi, 400)';
figure; plot(v, P.Fc .* tanh(v/0.01) + P.Fv .* v, "LineWidth",1.2); grid on
xlabel("qd [rad/s]"); ylabel("\tau_f [Nm]"); title("Friction model (Coulomb + viscous)");
legend("j" + (1:6), "Location","northwest");
exportgraphics(gcf, fullfile("figures","week6_friction_"+P.scenario+".png"), "Resolution",200);
