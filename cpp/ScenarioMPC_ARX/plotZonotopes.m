%% Zonotopes Z_k and the strips that changed them, for one passive-learning run
% Called by plotSim.m, one figure per passive-learning run.
%
%   plotZonotopes(T, name)
%     T    : one run's table, as plotSim's readRun returns it: thetaCenter
%            (one row per step, nUnc columns), thetaGens (cell, one
%            nUnc x nGens matrix per step), thetaTrue, t, stripEmpty and,
%            in files written since the strip was logged, stripPhi (one
%            row per step, nUnc columns), stripY, stripEps.
%     name : figure name (the run file's name).
%
% What a row holds (testMain.cpp): row k has Z_k, logged before the update
% of step k, and the strip of step k in physical units, over the uncertain
% parameters only:
%   S_k = {theta : |stripY_k - stripPhi_k' theta| <= stripEps_k}.
% The update of step k gives Z_{k+1}, in row k+1.
%
% Drawn, in the plane of the uncertain parameters:
%   - Z_0 (black) and every Z_{k+1} that differs from Z_k, with its centre
%     as a dot, coloured by update order (the colorbar gives the step k and
%     the time t_k of the measurement that produced it). Not by time:
%     updates cluster in time (at a constant reference, in the first few
%     tenths of a second), and a time scale would give them one colour;
%   - nUnc = 2: the strip S_k of each of those steps, as its two edges
%     stripPhi_k' theta = stripY_k -+ stripEps_k, in the same colour;
%     strips that missed Z_k (stripEmpty, update skipped) dashed red;
%   - theta*, the true plant's parameters (black star).
% With nUnc > 2, one tile per pair of parameters shows the projections of
% the zonotopes, without strips: a strip's projection onto a plane is the
% whole plane unless its normal stripPhi_k has no component along the
% other parameters.
% The axes are labelled theta_i with i = 1..nUnc, the index among the
% uncertain parameters (as in plotSim's detail figure).
function plotZonotopes(T, name)
C = T.thetaCenter;                     % K x nUnc
G = T.thetaGens;                       % K cells, nUnc x nGens
n = size(C, 2);
if n < 2, return; end                  % one parameter: plotSim's detail figure shows its interval
K = height(T);
hasStrip = ismember("stripPhi", T.Properties.VariableNames);

% Steps whose update changed the zonotope: Z_{k+1} ~= Z_k (row k+1 vs row k).
changed = false(K, 1);
for k = 1:K-1
    changed(k) = ~isequal(C(k+1, :), C(k, :)) || ~isequal(G{k+1}, G{k});
end
kUpd = find(changed);                  % row k: its strip produced row k+1
kEmpty = [];
if hasStrip, kEmpty = find(T.stripEmpty == 1); end

% Colour of the j-th update: row j of the turbo map.
nUpd = numel(kUpd);
cmap = turbo(max(nUpd, 1));

thTrue = unique(T.thetaTrue, "rows", "stable");   % one row: the plant is fixed within a run

if n == 2
    pairs = [1 2];
else
    pairs = nchoosek(1:n, 2);
end
fig = figure(Name="Zonotopes: " + name);
tl = tiledlayout(fig, "flow", TileSpacing="compact");
for p = 1:size(pairs, 1)
    ij = pairs(p, :);
    ax = nexttile(tl);
    hold(ax, "on"); grid(ax, "on");

    % Zonotopes: Z_0, then each Z_{k+1} produced by step k.
    P0 = zonoPolygon(C(1, ij)', G{1}(ij, :));
    hZ0 = plot(ax, P0(1, :), P0(2, :), 'k', LineWidth=1.5);
    allP = P0;
    for j = 1:nUpd
        k = kUpd(j);
        P = zonoPolygon(C(k+1, ij)', G{k+1}(ij, :));
        col = cmap(j, :);
        plot(ax, P(1, :), P(2, :), Color=col, LineWidth=1.2);
        plot(ax, C(k+1, ij(1)), C(k+1, ij(2)), '.', Color=col, MarkerSize=12);
        allP = [allP, P]; %#ok<AGROW>
    end
    hTh = plot(ax, thTrue(:, ij(1)), thTrue(:, ij(2)), 'k*', MarkerSize=10, LineWidth=1.5);
    allP = [allP, thTrue(:, ij)'];   %#ok<AGROW>

    % Axis limits: every zonotope drawn and theta*, plus 10%. Set before
    % the strips, whose edges are drawn longer than the box and clipped.
    lo = min(allP, [], 2); hi = max(allP, [], 2);
    pad = max(0.1 * (hi - lo), 1e-9 * max(1, max(abs([lo, hi]), [], 2)));   % > 0 if all points coincide
    box = [lo - pad, hi + pad];        % [xmin xmax; ymin ymax]
    xlim(ax, box(1, :)); ylim(ax, box(2, :));

    hEmpty = gobjects(0);
    if n == 2 && hasStrip
        L = norm(box(:, 2) - box(:, 1));    % edge half-length: the box diagonal
        for j = 1:nUpd
            k = kUpd(j);
            stripEdges(ax, T.stripPhi(k, :)', T.stripY(k), T.stripEps(k), box, L, ...
                {'-', 'Color', [cmap(j, :), 0.6], 'LineWidth', 0.8});
        end
        for k = kEmpty'
            hEmpty = stripEdges(ax, T.stripPhi(k, :)', T.stripY(k), T.stripEps(k), box, L, ...
                {'--', 'Color', [0.85 0.1 0.1], 'LineWidth', 1});
        end
    end

    colormap(ax, cmap); clim(ax, [0.5, max(nUpd, 1) + 0.5]);   % update j at the centre of colour j
    xlabel(ax, sprintf('\\theta_%d', ij(1))); ylabel(ax, sprintf('\\theta_%d', ij(2)));
    h = [hZ0, hTh(1)]; lab = {'Z_0', '\theta^*'};
    if ~isempty(hEmpty), h(end+1) = hEmpty(1); lab{end+1} = 'strip that missed Z_k (skipped)'; end
    legend(ax, h, lab, Location="best");
end
if nUpd > 0
    cb = colorbar(ax);                 % the last tile's: every tile has the same scale
    cb.Layout.Tile = "east";
    tk = unique(round(linspace(1, nUpd, min(nUpd, 10))));   % at most 10 labels
    cb.Ticks = tk;
    cb.TickLabels = compose("k = %d, %.3g s", T.k(kUpd(tk)), T.t(kUpd(tk)));
    cb.Label.String = 'update producing Z_{k+1}: step k, time t_k';
end

head = string(sprintf('%s: Z_0 and the %d zonotopes produced by an update', strrep(name, "_", " "), numel(kUpd)));
if n == 2 && hasStrip
    head = head + ", with the strips that produced them";
    if ~isempty(kEmpty)
        head = head + sprintf(" (%d strips missed Z_k)", numel(kEmpty));
    end
elseif n == 2
    head = head + " (no strip columns in this file)";
else
    head = head + " (projections; strips not drawn)";
end
title(tl, head);
end

% Polygon of the 2-D zonotope {c + G xi : ||xi||_inf <= 1}, closed (last
% vertex = first), counter-clockwise. Its edges are the generators, each
% traversed once as 2 g_j and once as -2 g_j, in order of angle.
function P = zonoPolygon(c, G)
G = G(:, any(G ~= 0, 1));              % a zero generator adds no edge
flip = G(2, :) < 0 | (G(2, :) == 0 & G(1, :) < 0);
G(:, flip) = -G(:, flip);              % g_j -> -g_j leaves the set unchanged (xi_j -> -xi_j)
[~, o] = sort(atan2(G(2, :), G(1, :)));    % angles in [0, pi)
G = G(:, o);
start = c - sum(G, 2);                 % the lowest vertex: every g_j points up
P = start + [zeros(2, 1), cumsum(2 * [G, -G], 2)];   % up the right side, back down the left
end

% The two edges phi' theta = y - e and phi' theta = y + e of a strip, as
% segments of half-length L around the point of each line closest to the
% box centre (so they cross the whole box). Returns the first line's handle.
function h = stripEdges(ax, phi, y, e, box, L, style)
nrm = norm(phi);
if nrm == 0, h = gobjects(0); return; end   % phi = 0: no information, no strip
u = phi / nrm;                         % unit normal
v = [-u(2); u(1)];                     % direction of the edges
mid = mean(box, 2);
h = gobjects(0);
for s = [-1, 1]
    off = (y + s * e) / nrm;           % the line is u' theta = off
    p0 = mid + (off - u' * mid) * u;   % its point closest to the box centre
    seg = p0 + v * [-L, L];
    hh = plot(ax, seg(1, :), seg(2, :), style{:});
    if isempty(h), h = hh; end
end
end
