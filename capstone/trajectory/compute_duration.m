function [T, ta, jCrit] = compute_duration(q0, qf, vmax, amax, type)
% Minimum motion time from the joint limits, synchronized over all joints.
% Every joint gets its own minimum time, the slowest one sets T.
%
% Quintic (rest to rest):
%   peak vel = 1.875*dq/T     -> T >= 1.875*dq/v
%   peak acc = 5.7735*dq/T^2  -> T >= sqrt(5.7735*dq/a)    (10/sqrt(3))
% Trapezoid:
%   dq >= v^2/a : T = dq/v + v/a,  ta = v/a
%   dq <  v^2/a : T = 2*sqrt(dq/a), ta = T/2  (triangular)
d = abs(qf(:)' - q0(:)');
switch type
    case "quintic"
        Tj = max(1.875*d./vmax, sqrt((10/sqrt(3))*d./amax));
        [T, jCrit] = max(Tj);
        ta = NaN;
    case "trapezoid"
        Tj = zeros(size(d)); taj = zeros(size(d));
        for j = 1:numel(d)
            if d(j) >= vmax(j)^2/amax(j)
                taj(j) = vmax(j)/amax(j);
                Tj(j)  = d(j)/vmax(j) + taj(j);
            else
                Tj(j)  = 2*sqrt(d(j)/amax(j));
                taj(j) = Tj(j)/2;
            end
        end
        [T, jCrit] = max(Tj);
        ta = taj(jCrit);
        % if a non-critical joint breaks a limit, stretch ta (and T if needed)
        for it = 1:50
            vj = d/(T-ta); aj = vj/ta;
            if all(aj <= amax*(1+1e-9)) && all(vj <= vmax*(1+1e-9)), break; end
            ta = min(ta*1.05, T/2);
            if ta >= T/2, T = T*1.05; ta = min(ta, T/2); end
        end
    otherwise
        error("Unknown trajectory type: %s", type);
end
T = max(T, 1e-3);
end
