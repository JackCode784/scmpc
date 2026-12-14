%% Zonotopes Z_k and the strips that changed them, for the runs of one experiment
% Called by plotSim.m, once per passive-learning experiment (group).
%
%   plotZonotopes(data, runIds, label)
%     data   : cell array, one run's table per cell, as plotSim's readRun
%              returns it: thetaCenter (one row per step, nUnc columns),
%              thetaGens (cell, one nUnc x nGens matrix per step),
%              thetaTrue, k, t, stripEmpty and, in files written since the
%              strip was logged, stripPhi (one row per step, nUnc
%              columns), stripY, stripEps.
%     runIds : the runs' indices (tile titles).
%     label  : the experiment's label (figure name and title).
%
% What a row holds (testMain.cpp): row k has Z_k, logged before the update
% of step k, and the strip of step k in physical units, over the uncertain
% parameters only:
%   S_k = {theta : |stripY_k - stripPhi_k' theta| <= stripEps_k}.
% The update of step k gives Z_{k+1}, in row k+1.
%
% One figure, one tile per run (nUnc = 2: plane; nUnc = 3: 3-D, rotate with
% the mouse). Each tile draws:
%   - Z_0 (black) and every Z_{k+1} that differs from Z_k (solid, thick),
%     with its centre as a dot, coloured by update order within the run,
%     first (dark blue) to last (dark red). Not by time: at a constant
%     reference the updates cluster in the first few tenths of a second.
%     With a single run, the colorbar gives the step k and the time t_k.
%   - the strip S_k that produced each Z_{k+1}, dotted, in the same colour:
%     each of its two edges stripPhi_k' theta = stripY_k -+ stripEps_k
%     that cuts Z_k (an edge that misses Z_k constrained nothing), drawn
%     across the axes box (a line in 2-D, a plane's outline in 3-D). Across
%     the box, not only through Z_k: the cut is an edge or face of
%     Z_{k+1}, and would hide under it.
%   - strips that missed Z_k (stripEmpty, update skipped): both edges,
%     dashed red;
%   - theta*, the true plant's parameters (black star).
% With nUnc > 3 there is one figure per run instead, with one tile per
% pair of parameters (2-D projections, without strips: a strip's
% projection onto a plane is the whole plane unless its normal has no
% component along the other parameters).
% Axes are labelled theta_i with i = 1..nUnc, the index among the
% uncertain parameters (as in plotSim's detail figure).
function plotZonotopes(data, runIds, label)
n = size(data{1}.thetaCenter, 2);
if n < 2, return; end                  % one parameter: plotSim's detail figure shows its interval
label = string(label);
txt = strrep(label, "_", " ");         % TeX titles

if n > 3
    pairs = nchoosek(1:n, 2);
    for r = 1:numel(data)
        fig = figure(Name=sprintf("Zonotopes: %s, run %d", label, runIds(r)));
        tl = tiledlayout(fig, "flow", TileSpacing="compact");
        for p = 1:size(pairs, 1)
            ax = nexttile(tl);
            info = drawRun(ax, data{r}, pairs(p, :));
            if p == 1, addLegend(ax, 2, false); end
        end
        addColorbar(ax, data(r), info);
        title(tl, sprintf('%s, run %d: Z_0 and the %d zonotopes produced by an update (projections)', ...
            txt, runIds(r), info.nUpd));
    end
    return
end

fig = figure(Name="Zonotopes: " + label);
tl = tiledlayout(fig, "flow", TileSpacing="compact");
anyEmpty = false;
for r = 1:numel(data)
    ax = nexttile(tl);
    info = drawRun(ax, data{r}, 1:n);
    anyEmpty = anyEmpty || info.nEmpty > 0;
    head = sprintf('run %d: %d updates', runIds(r), info.nUpd);
    if info.nEmpty > 0, head = [head, sprintf(', %d missed strips', info.nEmpty)]; end %#ok<AGROW>
    title(ax, head);
    if r == 1, firstAx = ax; end
end
addLegend(firstAx, n, anyEmpty);
addColorbar(ax, data, info);
title(tl, sprintf(['%s: Z_0 (black), the zonotopes produced by an update (solid) and the strips ' ...
    'that produced them (dotted, same colour)'], txt));
end


%% ---------------------------------------------------------------------
%  One run on one axes
%  ---------------------------------------------------------------------
% Draws run T on ax over the parameters dims (2 or 3 of them). Strips are
% drawn only when dims holds every uncertain parameter.
function info = drawRun(ax, T, dims)
hold(ax, "on"); grid(ax, "on");
C = T.thetaCenter(:, dims);            % K x d
G = cellfun(@(g) g(dims, :), T.thetaGens, UniformOutput=false);
d = numel(dims);
K = height(T);
withStrips = d == size(T.thetaCenter, 2) && ismember("stripPhi", T.Properties.VariableNames);

% Steps whose update changed the zonotope: Z_{k+1} ~= Z_k (row k+1 vs row k).
changed = false(K, 1);
for k = 1:K-1
    changed(k) = ~isequal(T.thetaCenter(k+1, :), T.thetaCenter(k, :)) || ~isequal(T.thetaGens{k+1}, T.thetaGens{k});
end
kUpd = find(changed);                  % row k: its strip produced row k+1
nUpd = numel(kUpd);
kEmpty = [];
if withStrips, kEmpty = find(T.stripEmpty == 1); end
pos = updatePositions(nUpd);           % colour position in [0, 1] of each update
cmap = colorMap();
colorOf = @(s) cmap(1 + round(s * (size(cmap, 1) - 1)), :);

% Coordinates are scaled by the half-widths of Z_0's interval hull for the
% geometry (convex hulls, plane cuts): the parameters' scales differ by
% orders of magnitude. Drawing is in physical units.
sc = sum(abs(G{1}), 2);
sc(sc == 0) = 1;

% Zonotopes, as vertex sets (2-D: ordered polygon; 3-D: hull triangles).
Z = cell(K, 1);
Z{1} = zonotopeShape(C(1, :)', G{1}, sc);
allP = Z{1}.P;
for j = 1:nUpd
    k = kUpd(j);
    if isempty(Z{k}), Z{k} = zonotopeShape(C(k, :)', G{k}, sc); end      % Z_k, for the strip test
    Z{k+1} = zonotopeShape(C(k+1, :)', G{k+1}, sc);
    allP = [allP, Z{k+1}.P]; %#ok<AGROW>
end
thTrue = unique(T.thetaTrue(:, dims), "rows", "stable")';   % d x 1: the plant is fixed within a run
allP = [allP, thTrue];

% Axes box: every zonotope and theta*, plus 10%.
lo = min(allP, [], 2); hi = max(allP, [], 2);
pad = max(0.1 * (hi - lo), 1e-9 * max(1, max(abs([lo, hi]), [], 2)));   % > 0 if all points coincide
box = [lo - pad, hi + pad];            % d x 2: [min max] per parameter

drawShape(ax, Z{1}, [0 0 0], sc);
for j = 1:nUpd
    k = kUpd(j);
    col = colorOf(pos(j));
    drawShape(ax, Z{k+1}, col, sc);
    drawCentre(ax, C(k+1, :)', col);
end
if withStrips
    for j = 1:nUpd
        k = kUpd(j);
        for s = [-1, 1]
            off = T.stripY(k) + s * T.stripEps(k);     % edge: stripPhi' theta = off
            if cuts(Z{k}, T.stripPhi(k, :)', off)
                drawPlane(ax, T.stripPhi(k, :)', off, box, sc, colorOf(pos(j)), ':');
            end
        end
    end
    for k = kEmpty'
        for s = [-1, 1]
            drawPlane(ax, T.stripPhi(k, :)', T.stripY(k) + s * T.stripEps(k), box, sc, [0.85 0.1 0.1], '--');
        end
    end
end
if d == 2
    plot(ax, thTrue(1, :), thTrue(2, :), 'k*', MarkerSize=12, LineWidth=1.5);
else
    plot3(ax, thTrue(1, :), thTrue(2, :), thTrue(3, :), 'k*', MarkerSize=12, LineWidth=1.5);
    zlim(ax, box(3, :)); zlabel(ax, sprintf('\\theta_%d', dims(3)));
    view(ax, 3);
end
xlim(ax, box(1, :)); ylim(ax, box(2, :));
xlabel(ax, sprintf('\\theta_%d', dims(1))); ylabel(ax, sprintf('\\theta_%d', dims(2)));
colormap(ax, cmap); clim(ax, [0 1]);

info.nUpd = nUpd; info.kUpd = kUpd; info.nEmpty = numel(kEmpty); info.pos = pos;
end

% Colour position of update j of nUpd: 0 (first) .. 1 (last).
function pos = updatePositions(nUpd)
if nUpd <= 1
    pos = zeros(nUpd, 1);
else
    pos = ((0:nUpd-1) / (nUpd - 1))';
end
end

function cmap = colorMap()
cmap = turbo(256);
end


%% ---------------------------------------------------------------------
%  Geometry
%  ---------------------------------------------------------------------
% Z = {c + G xi : ||xi||_inf <= 1} in d = 2 or 3 dimensions.
%   d = 2: S.P is its polygon, closed (last vertex = first).
%   d = 3: S.P are the 2^nGens points c + G xi, xi in {-1, 1}^nGens (every
%          vertex is one of them), S.F the triangles of their convex hull
%          (rows of indices into S.P), computed on the points scaled by sc.
function S = zonotopeShape(c, G, sc)
G = G(:, any(G ~= 0, 1));              % a zero generator changes nothing
if size(c, 1) == 2
    S.P = zonoPolygon(c, G); S.F = [];
    return
end
ng = size(G, 2);
xi = 1 - 2 * (dec2bin(0:2^ng-1, ng)' - '0');     % ng x 2^ng sign patterns
S.P = c + G * xi;
try
    S.F = convhull((S.P ./ sc)');
catch
    S.F = [];                          % flat zonotope (zero volume): points only
end
end

% Polygon of a 2-D zonotope, counter-clockwise. Its edges are the
% generators, each traversed once as 2 g_j and once as -2 g_j, in order of
% angle.
function P = zonoPolygon(c, G)
flip = G(2, :) < 0 | (G(2, :) == 0 & G(1, :) < 0);
G(:, flip) = -G(:, flip);              % g_j -> -g_j leaves the set unchanged (xi_j -> -xi_j)
[~, o] = sort(atan2(G(2, :), G(1, :)));    % angles in [0, pi)
G = G(:, o);
start = c - sum(G, 2);                 % the lowest vertex: every g_j points up
P = start + [zeros(2, 1), cumsum(2 * [G, -G], 2)];   % up the right side, back down the left
end

% true if the hyperplane a' theta = off passes through the interior of Z
% (its vertices lie strictly on both sides).
function tf = cuts(S, a, off)
s = a' * S.P - off;
tf = any(s > 0) && any(s < 0);
end

% Polygon where the hyperplane a' theta = off cuts the axes box (2-D: a
% segment; 3-D: up to six vertices), drawn with the given colour and line
% style.
function drawPlane(ax, a, off, box, sc, col, style)
d = numel(a);
corners = zeros(d, 2^d);               % corner m+1 takes bound bitget(m, i) of parameter i
for m = 0:2^d-1
    for i = 1:d
        corners(i, m+1) = box(i, 1 + bitget(m, i));
    end
end
% Scaled coordinates x = theta ./ sc: the hyperplane is (a .* sc)' x = off.
an = a .* sc; X = corners ./ sc;
s = an' * X - off;                     % signed distance (times |an|) of each corner
Q = zeros(d, 0);
for i = 1:2^d                          % box edges: corners differing in one bit
    for b = 1:d
        j = bitxor(i - 1, 2^(b-1)) + 1;
        if j > i && s(i) * s(j) < 0
            Q(:, end+1) = X(:, i) + s(i) / (s(i) - s(j)) * (X(:, j) - X(:, i)); %#ok<AGROW>
        end
    end
end
if size(Q, 2) < 2, return; end         % the hyperplane misses the box
if d == 3                              % order the vertices around their centroid, in the plane
    m = mean(Q, 2);
    u = null(an')';                    % 2 x 3: orthonormal basis of the plane
    ang = atan2(u(2, :) * (Q - m), u(1, :) * (Q - m));
    [~, o] = sort(ang);
    Q = Q(:, [o, o(1)]);
end
Q = Q .* sc;
if d == 2
    plot(ax, Q(1, :), Q(2, :), style, Color=col, LineWidth=1.5);
else
    plot3(ax, Q(1, :), Q(2, :), Q(3, :), style, Color=col, LineWidth=1.5);
end
end

% Zonotope outline: the polygon in 2-D; in 3-D a light fill and the edges
% of the polyhedron (hull triangle edges between faces that are not
% coplanar: the triangulation's diagonals on a flat face are left out).
function drawShape(ax, S, col, sc)
if size(S.P, 1) == 2
    plot(ax, S.P(1, :), S.P(2, :), Color=col, LineWidth=2);
    return
end
if isempty(S.F)
    plot3(ax, S.P(1, :), S.P(2, :), S.P(3, :), '.', Color=col);
    return
end
P = S.P'; F = S.F;
patch(ax, Faces=F, Vertices=P, FaceColor=col, FaceAlpha=0.05, EdgeColor="none");
X = P ./ sc';                          % scaled, as for the hull: the coplanarity test needs comparable axes
N = cross(X(F(:, 2), :) - X(F(:, 1), :), X(F(:, 3), :) - X(F(:, 1), :), 2);
N = N ./ vecnorm(N, 2, 2);             % unit outward normal of each triangle
E = sort([F(:, [1 2]); F(:, [2 3]); F(:, [3 1])], 2);   % each hull edge appears twice
tri = repmat((1:size(F, 1))', 3, 1);
[E, ~, ic] = unique(E, "rows");
f1 = accumarray(ic, tri, [], @min); f2 = accumarray(ic, tri, [], @max);
E = E(sum(N(f1, :) .* N(f2, :), 2) < 1 - 1e-6, :);   % crease edges only
L = nan(3 * size(E, 1), 3);
L(1:3:end, :) = P(E(:, 1), :); L(2:3:end, :) = P(E(:, 2), :);   % NaN rows separate the segments
plot3(ax, L(:, 1), L(:, 2), L(:, 3), Color=col, LineWidth=2);
end

function drawCentre(ax, c, col)
if numel(c) == 2
    plot(ax, c(1), c(2), '.', Color=col, MarkerSize=14);
else
    plot3(ax, c(1), c(2), c(3), '.', Color=col, MarkerSize=14);
end
end


%% ---------------------------------------------------------------------
%  Legend and colorbar
%  ---------------------------------------------------------------------
% Legend of the line styles, on one tile (NaN lines: nothing is drawn).
function addLegend(ax, d, withEmpty)
h = [plotNaN(ax, d, '-', 'Color', [0 0 0], 'LineWidth', 2), ...
     plotNaN(ax, d, '-', 'Color', [0.5 0.5 0.5], 'LineWidth', 2), ...
     plotNaN(ax, d, ':', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.5), ...
     plotNaN(ax, d, '*', 'Color', [0 0 0], 'MarkerSize', 12, 'LineWidth', 1.5)];
lab = {'Z_0', 'Z_{k+1} (colour: update order)', 'strip S_k that produced it', '\theta^*'};
if withEmpty
    h(end+1) = plotNaN(ax, d, '--', 'Color', [0.85 0.1 0.1], 'LineWidth', 1.5);
    lab{end+1} = 'strip that missed Z_k (update skipped)';
end
legend(ax, h, lab, Location="best");
end

function h = plotNaN(ax, d, varargin)
if d == 2
    h = plot(ax, NaN, NaN, varargin{:});
else
    h = plot3(ax, NaN, NaN, NaN, varargin{:});
end
end

% One colorbar for the figure, on the right of the layout. With one run it
% names each update (step k, time t_k); with several, only first and last.
function addColorbar(ax, data, info)
cb = colorbar(ax);
cb.Layout.Tile = "east";
if isscalar(data) && info.nUpd > 0
    T = data{1};
    j = unique(round(linspace(1, info.nUpd, min(info.nUpd, 10))));   % at most 10 labels
    cb.Ticks = info.pos(j);
    cb.TickLabels = compose("k = %d, %.3g s", T.k(info.kUpd(j)), T.t(info.kUpd(j)));
    cb.Label.String = 'update producing Z_{k+1}: step k, time t_k';
else
    cb.Ticks = [0 1];
    cb.TickLabels = {'first update', 'last update'};
    cb.Label.String = 'update order within each run';
end
end
