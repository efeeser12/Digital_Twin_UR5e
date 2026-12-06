function E = compute_energy(t, qd, tau, P)
% Mechanical and electrical energy of a trajectory.
%   Pm_i  = tau_i*qd_i
%   I_i   = tau_i/(kt_i*N_i),  Pcu_i = R_i*I_i^2  (copper loss, also when holding)
%   Pel   = sum(max(Pm_i,0) + Pcu_i) + Pctrl     (no regeneration)
t = t(:);
Pm_j = tau .* qd;
Pm   = sum(Pm_j, 2);

I   = tau ./ (P.kt .* P.N);
Pcu = P.R .* I.^2;
if P.regen
    Pdrive = sum(Pm_j, 2);
else
    Pdrive = sum(max(Pm_j, 0), 2);
end
Pel = Pdrive + sum(Pcu, 2) + P.Pctrl;
if P.regen, Pel = max(Pel, P.Pctrl); end

J2Wh = 1/3600;
E.t         = t;
E.Pm        = Pm;
E.Pel       = Pel;
E.Em_J      = trapz(t, Pm);                       % net mechanical work
E.EmPos_J   = trapz(t, sum(max(Pm_j,0),2));       % positive mechanical work
E.Ecu_J     = trapz(t, sum(Pcu,2));               % copper loss
E.Ectrl_J   = P.Pctrl * (t(end) - t(1));          % controller base load
E.Eel_J     = trapz(t, Pel);                      % electrical total
E.Em_Wh     = E.Em_J  * J2Wh;
E.Eel_Wh    = E.Eel_J * J2Wh;
E.EmCum_Wh  = cumtrapz(t, Pm)  * J2Wh;
E.EelCum_Wh = cumtrapz(t, Pel) * J2Wh;
end
