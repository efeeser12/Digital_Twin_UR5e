function [tau, tauRB, tauF, tauRot] = inv_dynamics(rb, q, qd, qdd, P)
% Joint torques for a whole trajectory (N x 6 inputs):
%   tau = (M + Jrot)*qdd + C*qd + g + tau_f
% tauRB  : rigid body part from inverseDynamics (URDF links)
% tauRot : rotor + gearbox inertia, not in the URDF
% tauF   : Coulomb + viscous friction, tanh instead of sign near zero speed
N = size(q,1);
tauRB = zeros(N,6);
for k = 1:N
    tauRB(k,:) = inverseDynamics(rb, q(k,:), qd(k,:), qdd(k,:));
end
tauF   = P.Fc .* tanh(qd/0.01) + P.Fv .* qd;
tauRot = qdd .* P.Jrot;
tau    = tauRB + tauRot + tauF;
end
