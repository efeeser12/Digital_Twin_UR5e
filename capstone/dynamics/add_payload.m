function rb = add_payload(robot, P, mLoad)
% Attaches gripper + part to tool0 as one rigid body and turns gravity on.
% Gripper: cylinder (r = 0.04 m, h = 0.12 m), CoM at P.gripperCoM
% Part   : point mass at the finger tip (z = 0.15 m from tool0)
% rigidBody.Inertia is about the body frame origin, so the parallel axis
% theorem is applied.
rb = copy(robot);
rb.Gravity = [0 0 -9.81];

mg = P.mGripper;  cg = P.gripperCoM(:)';
ml = mLoad;       cl = [0 0 0.15];
m  = mg + ml;
if m > P.payloadMax + 1e-9
    warning("Total payload %.2f kg exceeds the %.1f kg limit!", m, P.payloadMax);
end
com = (mg*cg + ml*cl) / m;

r = 0.04; h = 0.12;
Ic = diag([mg*(3*r^2+h^2)/12, mg*(3*r^2+h^2)/12, mg*r^2/2]);
pa = @(mm,p) mm*((p*p')*eye(3) - p'*p);          % parallel axis term
I  = Ic + pa(mg,cg) + pa(ml,cl);

b = rigidBody("payload");
b.Mass = m;
b.CenterOfMass = com;
b.Inertia = [I(1,1) I(2,2) I(3,3) I(2,3) I(1,3) I(1,2)];
addBody(rb, b, P.ee);
end
