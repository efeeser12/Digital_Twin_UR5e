%% Week 2 - Cell layout and task points
% Solves the task poses with inverseKinematics, checks singularity, table
% collision and joint limits. Saves data/task_points_<scenario>.mat (qTask 4x6).
clearvars -except scenario; clc; close all;
if ~exist("scenario","var"), scenario = "A"; end
P     = params(scenario);
robot = loadrobot(P.robotName, "DataFormat", "row");
if ~exist("figures","dir"), mkdir figures; end
if ~exist("data","dir"),    mkdir data;    end

%% Task poses (tool pointing down)
up  = [0 0 P.hApproach];
pts = [P.pPick + up;      % 1 pick approach
       P.pPick;           % 2 pick
       P.pPlace + up;     % 3 place approach
       P.pPlace];         % 4 place
names = ["pick_approach","pick","place_approach","place"];

tableBox = collisionBox(P.table.size(1), P.table.size(2), P.table.size(3));
tableBox.Pose = trvec2tform(P.table.pos);

%% IK, each solution seeds the next one
ik = inverseKinematics("RigidBodyTree", robot);
ik.SolverParameters.MaxIterations = 1500;
qPrev = P.qHome;
qTask = zeros(4,6);
fprintf("%-16s %-8s %-12s %-10s %-6s\n","Point","IK","PosErr[mm]","w","Table");
for k = 1:4
    Tg = trvec2tform(pts(k,:)) * rotm2tform(P.Rtool);
    [q, info] = ik(P.ee, Tg, ones(1,6), qPrev);
    Tc  = getTransform(robot, q, P.ee);
    err = norm(Tc(1:3,4) - Tg(1:3,4)) * 1000;
    J   = geometricJacobian(robot, q, P.ee);
    w   = sqrt(abs(det(J*J')));
    c   = checkCollision(robot, q, {tableBox}, "IgnoreSelfCollision","on");
    fprintf("%-16s %-8s %-12.2e %-10.4f %-6d\n", names(k), info.Status, err, w, c(end));
    qTask(k,:) = q;
    qPrev = q;
end

limitHit = any(qTask < P.qLim(:,1)' | qTask > P.qLim(:,2)', "all");
fprintf("\nJoint limit violation: %d\n", limitHit);
disp("Task joint angles [deg]:"); disp(round(rad2deg(qTask),1));

%% Plot each pose
figure("Position",[100 100 1100 800]);
for k = 1:4
    subplot(2,2,k);
    show(robot, qTask(k,:), "Frames","off"); hold on
    [~, pm] = show(tableBox); pm.FaceAlpha = 0.3;
    plot3(pts(:,1),pts(:,2),pts(:,3),"ro","MarkerSize",6,"LineWidth",1.5);
    title(names(k), "Interpreter","none");
    axis([-0.4 0.9 -0.7 1.0 -0.05 0.9]); axis equal; view(135,25);
end
exportgraphics(gcf, fullfile("figures","cell_layout_"+P.scenario+".png"), "Resolution",200);

save(fullfile("data","task_points_"+P.scenario+".mat"), "qTask", "pts", "names");
fprintf("Saved: data/task_points_%s.mat, figures/cell_layout_%s.png\n", P.scenario, P.scenario);
