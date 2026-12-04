function [e, m, d] = zonotopeDiagnostics(centers, gens, thetaTrues)

[n, ng, nSim] = size(gens);

m = zeros(1, nSim);

% Interval hull length over time
d = reshape(sum(abs(gens), 2), n, nSim);

% Normalized infty norm error over time
e = vecnorm((thetaTrues - centers) ./ d(:,1), inf);    % D_G^-1 (theta* - c_k), D_G = diag(d(:,1))

f = [zeros(ng,1); 1];
lb = [-inf(ng, 1); 0];
A = [eye(ng), -ones(ng, 1); -eye(ng), -ones(ng, 1)];
b = zeros(2*ng, 1);
opts = optimoptions('linprog', Display='none');
for i=1:nSim
    Aeq = [gens(:,:,i), zeros(n, 1)] ./ d(:,1);
    beq = (thetaTrues(:,i) - centers(:,i)) ./ d(:,1);
    [~, normStar, exitflag] = linprog(f, A, b, Aeq, beq, lb, [], opts);
    switch exitflag
        case 1
            m(i) = normStar;
        case -2
            m(i) = inf;
        otherwise
            m(i) = NaN;
            warning('Warning: awkward thetaTrue optimization at step %d, exitflag %d', ...
                num2str(i), num2str(exitflag));
    end
end
end