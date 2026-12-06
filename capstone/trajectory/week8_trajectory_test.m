%% Week 8 - Two trajectory families, timing and limits
clearvars -except scenario; clc; close all;
if ~exist("scenario","var"), scenario = "A"; end
P = params(scenario);
load(fullfile("data","task_points_"+P.scenario+".mat"), "qTask");
% qTask: 1 pick_approach, 2 pick, 3 place_approach, 4 place
ops.O1 = [P.qHome; qTask(1,:); qTask(2,:)];                % home -> approach -> pick
ops.O2 = [qTask(2,:); qTask(1,:); qTask(3,:); qTask(4,:)]; % pick -> lift -> transfer -> lower
ops.O3 = [qTask(4,:); qTask(3,:); P.qHome];                % place -> lift -> home
save(fullfile("data","operations_"+P.scenario+".mat"), "ops");

%% Test 1: boundary conditions (rest to rest)
qa = qTask(2,:); qb = qTask(4,:); T = 1.5; t = (0:1/P.fs:T)';
[q1,qd1,qdd1] = quinticpolytraj([qa' qb'], [0 T], t');
q1 = q1'; qd1 = qd1'; qdd1 = qdd1';
fprintf("Test 1  quintic ends:   qd(0)=%.1e qd(T)=%.1e qdd(0)=%.1e qdd(T)=%.1e  |q(T)-qf|=%.1e\n", ...
    norm(qd1(1,:)), norm(qd1(end,:)), norm(qdd1(1,:)), norm(qdd1(end,:)), norm(q1(end,:)-qb));
[T2, ta2] = compute_duration(qa, qb, P.qdMax, P.qddMax, "trapezoid");
[q3,qd3] = trapveltraj([qa' qb'], 200, "EndTime", T2, "AccelTime", min(ta2, 0.5*T2-1e-9));
q3 = q3'; qd3 = qd3';
fprintf("Test 1  trapezoid ends: qd(0)=%.1e qd(T)=%.1e  |q(T)-qf|=%.1e\n", ...
    norm(qd3(1,:)), norm(qd3(end,:)), norm(q3(end,:)-qb));

%% Test 2: limits on every candidate + duration table
opNames = ["O1","O2","O3"];
fprintf("\nTest 2  Durations [s] and peak vel/acc ratios (must be <= 1)\n");
fprintf("%-4s %-10s %-5s %-5s %8s %10s %10s\n","Op","Type","v","a","T[s]","qd/lim","qdd/lim");
for o = opNames
    for type = P.trajTypes
        for v = P.vLevels
            for a = P.aLevels
                Y = build_operation(ops.(o), type, v, a, P);
                rv = max(abs(Y.qd),[],1)  ./ P.qdMax;
                ra = max(abs(Y.qdd),[],1) ./ P.qddMax;
                fprintf("%-4s %-10s %-5.2f %-5.2f %8.3f %10.3f %10.3f\n", o, type, v, a, Y.T, max(rv), max(ra));
            end
        end
    end
end
fprintf("qd/lim must not exceed the v level, qdd/lim must not exceed the a level.\n");

%% Plot: O2, both families, v = 0.7, a = 1.0
Yq = build_operation(ops.O2, "quintic",   0.7, 1.0, P);
Yt = build_operation(ops.O2, "trapezoid", 0.7, 1.0, P);
ylab = ["q [rad]","qd [rad/s]","qdd [rad/s^2]"];
figure("Position",[100 100 1100 750]);
for r = 1:3
    for c = 1:2
        Y = Yq; if c == 2, Y = Yt; end
        D = {Y.q, Y.qd, Y.qdd};
        subplot(3,2,(r-1)*2+c); plot(Y.t, D{r}, "LineWidth",1.2); grid on
        ylabel(ylab(r)); if r == 3, xlabel("t [s]"); end
        if r == 1, title(Y.type + sprintf("  (T = %.2f s)", Y.T)); end
        if r == 1 && c == 2, legend("j"+(1:6), "Location","eastoutside"); end
    end
end
sgtitle("O2 (pick \rightarrow place): quintic vs trapezoid, v = 0.7, a = 1.0");
exportgraphics(gcf, fullfile("figures","week8_trajectory_O2_"+P.scenario+".png"), "Resolution",200);

%% Animation (optional): O2 quintic
robot = loadrobot(P.robotName, "DataFormat", "row");
figure; ax = show(robot, Yq.q(1,:), "Frames","off"); hold on
axis([-0.6 0.9 -0.8 1.1 -0.05 1]); view(135,25);
for k = 1:3:numel(Yq.t)
    show(robot, Yq.q(k,:), "Parent",ax, "PreservePlot",false, "Frames","off");
    title(sprintf("O2 quintic  t = %.2f s", Yq.t(k))); drawnow;
end
