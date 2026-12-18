%% Plot closed-loop simulations of testMain.cpp
% Replaces plotOutputCpp.m and plotMultipleOutputsCpp.m.
%
% Every run selected is read once. The result is one table, runs, with one
% row per run: group, tag, run, file, the summary's values, the metrics,
% and the run itself in runs.data{r}, a table with one row per step (the
% run file's columns, k, t and, for passive learning, the zonotope
% diagnostics). A "group" is one experiment: one tag read from one folder
% (float or Vitis), labelled e.g. "pendulum_scen_pl_nl (float)".
%
% Usage
%   plotSim()                                   every *_summary.txt in FloatSimulations
%   plotSim(struct(tags="pendulum_scen_pl_nl"))
%       one experiment, all runs overlaid
%   plotSim(struct(tags=["pendulum_scen_pl_nl" "pendulum_scen_scmpc_nl"]))
%       paired comparison
%   plotSim(struct(tags=["pendulum_scen_pl_nl" "pendulum_scen_pl_nl"], isVitisSim=[false true]))
%       float vs fixed point, paired
%   plotSim(struct(tags="pendulum_scen_pl_nl", runs=6))
%       run 6 only, with detail figures
%   plotSim(struct(fileName="output.txt"))      a single file (testbench nRuns == 1)
%   runs = plotSim(...)                         the table, for further analysis
%
% Options (all optional)
%   isVitisSim : logical, scalar or one per tag (or per file). false reads
%                FloatSimulations in the current folder, true the Vitis
%                csim build folder. Default false. Without tags: the
%                summaries of every folder listed.
%   tags       : string array of <sys>_<ctrl>_<plant> tags, e.g.
%                "pendulum_scen_pl_nl".
%                Default: every runs_*_summary.txt found; if there is
%                none, output.txt.
%   fileName   : string array of run files (name in the folder, or a full
%                path). Overrides tags. The tag and the run index are
%                taken from the name runs_<tag>_<NNN>.txt; any other name
%                (output.txt) is its own tag, run 0.
%   runs       : run indices to keep (default: all).
%   detail     : true adds one detail figure per run. Default: true only
%                when exactly one run is selected.
%   zonotopes  : true adds one figure per passive-learning experiment,
%                one tile per run, with the zonotopes and strips
%                (plotZonotopes.m). Default true.
%
% Figures
%   per group : "Tracking" (y, Delta y, u); "Zonotope" (passive learning
%               only, from zonotopeDiagnostics.m: relative volume, centre
%               error e_k, containment m_k; and, in files with the strip
%               columns, rho_k = ||stripPhi' G_k||_1 / stripEps). Several runs are
%               overlaid, red when the run violates a constraint on y,
%               Delta y or u.
%               "Zonotopes" (passive learning only, plotZonotopes.m, with
%               opts.zonotopes): one tile per run with Z_0, every zonotope
%               produced by an update, the strips that produced them and
%               theta* (3-D for nUnc = 3).
%   per run   : "Detail" (tracking error, ADC/DAC codes, interval hull of
%               Z_k per uncertain parameter), with opts.detail.
%   paired groups: "Comparison", one per set of groups with the same runs
%               and the same true plants (same seed, plant model and
%               system, checked on the summaries' plant parameters).
%
% Metrics are recomputed from the run files with the formulas of
% testMain.cpp, and checked against the summary files when there are any.
function varargout = plotSim(opts)
if nargin < 1, opts = struct(); end
opts = withDefaults(opts);

runs = listRuns(opts);
if ~isempty(opts.runs)
    runs = runs(ismember(runs.run, opts.runs), :);
end
if height(runs) == 0
    error('plotSim:noRuns', 'No run selected (check opts.tags, opts.fileName, opts.runs).');
end
runs.group = removecats(runs.group);   % groups emptied by opts.runs
runs = sortrows(runs, ["group", "run"]);
if isempty(opts.detail), opts.detail = height(runs) == 1; end

runs.data = arrayfun(@readRun, runs.file, UniformOutput=false);   % each file read once
runs = [runs, runMetrics(runs.data)];
checkSummary(runs);
runs.violating = runs.nViolY > 0 | runs.nViolDy > 0 | runs.nViolU > 0;

groups = categories(runs.group);
for g = 1:numel(groups)
    plotGroup(runs(runs.group == groups{g}, :));
end
if opts.detail
    for r = 1:height(runs)
        plotDetail(runs(r, :));
    end
end
if opts.zonotopes
    for g = 1:numel(groups)
        R = runs(runs.group == groups{g} & runs.hasZon, :);
        if height(R) > 0, plotZonotopes(R.data, R.run, groups{g}); end
    end
end
clusters = pairedClusters(runs);
for c = 1:numel(clusters)
    plotComparison(runs(ismember(runs.group, clusters{c}), :));
end

if nargout > 0, varargout = {runs}; end
end


%% ---------------------------------------------------------------------
%  Options and file selection
%  ---------------------------------------------------------------------
function opts = withDefaults(opts)
defaults = {"isVitisSim", false; "tags", strings(0); "fileName", strings(0); ...
            "runs", []; "detail", []; "zonotopes", true};
for i = 1:size(defaults, 1)
    if ~isfield(opts, defaults{i, 1}) || isempty(opts.(defaults{i, 1}))
        opts.(defaults{i, 1}) = defaults{i, 2};
    end
end
opts.tags = string(opts.tags);
opts.fileName = string(opts.fileName);
opts.isVitisSim = logical(opts.isVitisSim);
end

function d = simFolder(isVitisSim)
if isVitisSim
    d = fullfile("..", "..", "vitis", "scmpc-controller2026", "scmpc-controller2026", "hls", "csim", "build");
else
    d = fullfile(pwd, "FloatSimulations");
end
end

% One row per run: group, label, tag, isVitisSim, run, file, plantParams
% and the summary's metrics (summary_*; NaN without a summary).
function runs = listRuns(opts)
if ~isempty(opts.fileName)
    runs = runsFromFiles(opts.fileName, expandTo(opts.isVitisSim, numel(opts.fileName), "fileName"));
else
    tags = opts.tags;
    if isempty(tags)
        % Discover the experiments in every folder asked for.
        tags = strings(0, 1); src = false(0, 1);
        for v = unique(opts.isVitisSim(:))'
            s = dir(fullfile(simFolder(v), "runs_*_summary.txt"));
            found = extractBetween(string({s.name})', "runs_", "_summary.txt");
            tags = [tags; found]; src = [src; repmat(v, numel(found), 1)]; %#ok<AGROW>
        end
        if isempty(tags)
            f = fullfile(simFolder(opts.isVitisSim(1)), "output.txt");
            if ~isfile(f)
                error('plotSim:noFiles', 'No runs_*_summary.txt and no output.txt in %s.', fileparts(f));
            end
            tags = strings(0, 1);
            files = f; src = opts.isVitisSim(1);
        end
    else
        src = expandTo(opts.isVitisSim, numel(tags), "tags");
    end
    if isempty(tags)                   % no summary: output.txt
        runs = runsFromFiles(files, src);
    else
        parts = arrayfun(@(i) runsFromSummary(tags(i), src(i)), (1:numel(tags))', UniformOutput=false);
        runs = vertcat(parts{:});
    end
end
% Groups keep the order in which they were asked for.
runs.group = categorical(runs.label, unique(runs.label, "stable"));
end

function v = expandTo(v, n, what)
v = v(:);
if isscalar(v), v = repmat(v, n, 1); end
if numel(v) ~= n
    error('plotSim:isVitisSim', 'opts.isVitisSim must be a scalar or have one entry per %s.', what);
end
end

function label = groupLabel(tag, isVitisSim)
src = ["float"; "fixed"];
label = tag(:) + " (" + src(1 + isVitisSim(:)) + ")";
end

function R = runsFromSummary(tag, isVitisSim)
d = simFolder(isVitisSim);
f = fullfile(d, "runs_" + tag + "_summary.txt");
if ~isfile(f), error('plotSim:noSummary', 'Summary not found: %s', f); end
S = readtable(f, VariableNamingRule="preserve");

metricNames = ["maxViolY", "nViolY", "maxViolDy", "nViolDy", "rmse"];
% Every other column (theta1.., l, m for the pendulum) describes the plant.
paramNames = setdiff(string(S.Properties.VariableNames), ["run", metricNames], "stable");

n = height(S);
R = table(repmat(groupLabel(tag, isVitisSim), n, 1), repmat(tag, n, 1), ...
          repmat(isVitisSim, n, 1), S.run, ...
          fullfile(d, "runs_" + tag + "_" + compose("%03d", S.run) + ".txt"), ...
          num2cell(S{:, paramNames}, 2), ...
          VariableNames=["label", "tag", "isVitisSim", "run", "file", "plantParams"]);
for m = metricNames
    R.("summary_" + m) = S.(m);
end
end

function R = runsFromFiles(files, isVitisSim)
n = numel(files);
files = files(:); isVitisSim = isVitisSim(:);
tag = strings(n, 1); run = zeros(n, 1);
for i = 1:n
    if ~isfile(files(i)), files(i) = fullfile(simFolder(isVitisSim(i)), files(i)); end
    if ~isfile(files(i)), error('plotSim:noFile', 'File not found: %s', files(i)); end
    [~, name] = fileparts(char(files(i)));
    tok = regexp(name, '^runs_(.+)_(\d+)$', 'tokens', 'once');
    if isempty(tok)
        tag(i) = name;                     % e.g. "output"
    else
        tag(i) = tok{1}; run(i) = str2double(tok{2});
    end
end
R = table(groupLabel(tag, isVitisSim), tag, isVitisSim, run, files, repmat({[]}, n, 1), ...
          VariableNames=["label", "tag", "isVitisSim", "run", "file", "plantParams"]);
for m = ["maxViolY", "nViolY", "maxViolDy", "nViolDy", "rmse"]
    R.("summary_" + m) = NaN(n, 1);
end
end


%% ---------------------------------------------------------------------
%  Reading and metrics
%  ---------------------------------------------------------------------
% One run file: one row per step, with its own columns (the digital and
% zonotope ones exist only in their modes), plus k and t. For passive
% learning, the zonotope columns become numeric (nUnc per step), except
% thetaGens (one nUnc x nGens matrix per step), and the diagnostics of
% zonotopeDiagnostics.m are added: e (centre error), m (containment) and
% d (half-widths of the interval hull). stripPhi, the strip's regressor,
% becomes numeric too (nUnc per step; files written since it was logged),
% and rho is added: rho_k = ||stripPhi_k' G_k||_1 / stripEps_k, the
% half-width of Z_k along stripPhi_k over the strip's half-width (both
% physical; the ratio is the same in normalized coordinates). NaN on steps
% skipped for ADC clipping (clipSkip), whose strip bounds nothing.
function T = readRun(file)
T = readtable(file, VariableNamingRule="preserve", Delimiter=" ");
T.k = (0:height(T)-1)';
T.t = T.Ts .* T.k;                             % t_k = k Ts  [s]

if ismember("vol", T.Properties.VariableNames)   % CTRL_MODE_PL / CTRL_MODE_AL
    % Matrices are written as MATLAB literals without spaces: "[a;b]", "[a,b;c,d]".
    C  = cellfun(@str2num, T.thetaCenter, UniformOutput=false);
    Th = cellfun(@str2num, T.thetaTrue,   UniformOutput=false);
    T.thetaGens = cellfun(@str2num, T.thetaGens, UniformOutput=false);   % nUnc x nGens per step
    C = [C{:}]; Th = [Th{:}];                  % nUnc x T
    [e, m, d] = zonotopeDiagnostics(C, cat(3, T.thetaGens{:}), Th);
    T.thetaCenter = C';                        % T x nUnc
    T.thetaTrue = Th';                         % T x nUnc
    T.e = e(:);                                % ||D_G^-1 (c_k - theta*)||_inf
    T.m = m(:);                                % min ||xi||_inf s.t. G_k xi = theta* - c_k
    T.d = d';                                  % d_i(k) = sum_j |G_k(i,j)|, T x nUnc
    if ismember("stripPhi", T.Properties.VariableNames)
        S = cellfun(@str2num, T.stripPhi, UniformOutput=false);
        T.stripPhi = [S{:}]';                  % T x nUnc: |stripY - stripPhi*theta| <= stripEps
        p = cellfun(@(phi, G) phi * G, num2cell(T.stripPhi, 2), T.thetaGens, UniformOutput=false);   % p_j = phi_k' g_j
        T.rho = cellfun(@(pk) sum(abs(pk)), p) ./ T.stripEps;   % rho_k = ||phi_k' G_k||_1 / eps_k
        T.rho(T.clipSkip == 1) = NaN;
    end
end
end

% One row per run, from each run's table.
function M = runMetrics(data)
s = cellfun(@metrics, data, UniformOutput=false);
M = struct2table(vertcat(s{:}), AsArray=true);
end

% Same definitions as testMain.cpp (summary file), plus the input bounds
% and, for passive learning, containment: the fraction of steps with
% theta* in Z_k, and the first step k without it (NaN: never left).
function s = metrics(T)
s.rmse = sqrt(mean((T.yref - T.yMeasLog).^2));            % sqrt(mean((yref_k - y_k)^2))
[vY, vDy, vU] = violations(T);
s.nViolY  = nnz(vY);  s.maxViolY  = max([0; vY]);
s.nViolDy = nnz(vDy); s.maxViolDy = max([0; vDy]);
s.nViolU  = nnz(vU);  s.maxViolU  = max([0; vU]);
s.hasDig = ismember("yMeasDigLog", T.Properties.VariableNames);
s.hasZon = ismember("m", T.Properties.VariableNames);
s.fracContained = NaN; s.firstExit = NaN;
if s.hasZon
    inside = T.m <= 1 + containTol();          % theta* in Z_k  <=>  m_k <= 1
    s.fracContained = mean(inside);
    kOut = find(~inside, 1);
    if ~isempty(kOut), s.firstExit = T.k(kOut); end
end
end

% Constraint violations per step, as in testMain.cpp; 0 where satisfied.
function [vY, vDy, vU] = violations(T)
y = T.yMeasLog; u = T.uAppliedLog;
vY  = max(max(y - T.yMax, T.yMin - y), 0);                % distance of y_k outside [yMin, yMax]
vDy = max(abs(diff(y)) - T.deltaY(2:end), 0);             % excess of |y_k - y_{k-1}| over deltaY, k >= 1
vU  = max(max(u - T.uMax, T.uMin - u), 0);                % distance of u_k outside [uMin, uMax]
end

% m_k <= 1 + containTol counts as contained: the logged zonotopes have 9
% significant digits (%.9g), so a theta* on the boundary must not flicker.
function tol = containTol()
tol = 1e-6;
end

% The summary is computed from the exact doubles, the run files from y
% and the bounds printed with %f, i.e. on a 1e-6 grid, each off by up to
% 5e-7; the summary prints %.6e.
% - Values (RMSE, largest violations) must agree within 2e-6 plus the
%   summary's relative precision.
% - A recomputed violation v is a difference of two printed values, so the
%   true one lies within 1e-6 of it. v > 1.5e-6 (i.e. >= 2e-6 on the grid)
%   is surely a violation, v > 0 possibly one: the summary's count must lie
%   between the two counts. (Pendulum run 5 of seed 1 has |dy| printed as
%   exactly deltaY, which double arithmetic makes 0.01 + 8.7e-18.)
function checkSummary(runs)
R = runs(~isnan(runs.summary_rmse), :);
near    = @(a, b) abs(a - b) <= 2e-6 + 1e-6 * abs(b);
between = @(v, n) nnz(v > 1.5e-6) <= n && n <= nnz(v > 0);
bad = false(height(R), 1);
for r = 1:height(R)
    [vY, vDy] = violations(R.data{r});
    bad(r) = ~near(R.rmse(r), R.summary_rmse(r)) ...
        || ~near(R.maxViolY(r),  R.summary_maxViolY(r))  || ~between(vY,  R.summary_nViolY(r)) ...
        || ~near(R.maxViolDy(r), R.summary_maxViolDy(r)) || ~between(vDy, R.summary_nViolDy(r));
end
if any(bad)
    warning('plotSim:summaryMismatch', ...
        'Metrics from the run files differ from the summary for: %s.', ...
        strjoin(R.label(bad) + " run " + R.run(bad), ", "));
end
end


%% ---------------------------------------------------------------------
%  Figures
%  ---------------------------------------------------------------------
function c = runColor(violating, overlay)
if ~overlay
    c = [0 0.4470 0.7410];
elseif violating
    c = [0.8500 0.1 0.0980 0.8];       % RGBA: red
else
    c = [0 0.4470 0.7410 0.35];        % RGBA: semi-transparent blue
end
end

function ax = newAxes(name, n)
fig = figure(Name=name);
tl = tiledlayout(fig, n, 1, TileSpacing="compact");
ax = gobjects(n, 1);
for i = 1:n
    ax(i) = nexttile(tl);
    hold(ax(i), "on"); grid(ax(i), "on");
end
end

function txt = tex(s)
txt = strrep(s, "_", " ");             % tags in TeX titles
end

% Tracking and, for passive learning, zonotope figures of one group.
function plotGroup(runsG)
label = string(runsG.label(1));
overlay = height(runsG) > 1;

ax = newAxes("Tracking: " + label, 3);
for r = 1:height(runsG)
    plotTracking(ax, runsG.data{r}, runColor(runsG.violating(r), overlay));
end
decorateTracking(ax, runsG);
linkaxes(ax, "x");

if ~any(runsG.hasZon), return; end
hasRho = all(cellfun(@(T) ismember("rho", T.Properties.VariableNames), runsG.data));
ax = newAxes("Zonotope: " + label, 3 + hasRho);
for r = 1:height(runsG)
    plotZonotopeDiag(ax, runsG.data{r}, runColor(runsG.violating(r), overlay));
end
set(ax([1 3]), YScale="log");          % set explicitly: plot under hold on keeps the scale
ylabel(ax(1), 'Vol(Z_k) / Vol(Z_0)');
title(ax(1), 'Zonotope volume, relative to step 0 (steps with zero volume are not drawn)');
yline(ax(2), 1, 'k:', 'edge of the initial hull', LineWidth=1.5);
ylabel(ax(2), '||D_G^{-1}(c_k - \theta^*)||_\infty');
title(ax(2), 'Centre error, relative to the initial interval hull');
yline(ax(3), 1, 'k:', '\theta^* \in Z_k below', LineWidth=1.5);
ylabel(ax(3), 'm_k');
head = string(sprintf('Containment m_k (\\theta^* \\in Z_k iff m_k \\leq 1; m_k = \\infty drawn at %g): ', mInfPlot()));   % string, so + concatenates
if overlay
    title(ax(3), head + sprintf('%d of %d runs always contain \\theta^*', ...
        nnz(isnan(runsG.firstExit)), height(runsG)));
else
    if isnan(runsG.firstExit)
        exitStr = "never";                 % string(NaN) is <missing>, which sprintf rejects
    else
        exitStr = sprintf('k = %d', runsG.firstExit);
    end
    title(ax(3), head + sprintf('%.0f%% of steps contain \\theta^*, first exit: %s', ...
        100 * runsG.fracContained, exitStr));
end
if hasRho
    set(ax(4), YScale="log");
    yline(ax(4), 1, 'k:', 'strip narrower than Z_k along \phi_k above', LineWidth=1.5);
    ylabel(ax(4), '\rho_k');
    title(ax(4), '\rho_k = ||\phi_k^T G_k||_1 / \epsilon: half-width of Z_k along \phi_k over the strip''s (clipped steps not drawn)');
end
xlabel(ax(end), 'time [s]');
linkaxes(ax, "x");
end

% One run's traces on the three tracking axes.
function plotTracking(ax, T, color)
plot(ax(1), T.t, T.yMeasLog, Color=color, LineWidth=1);
plot(ax(2), T.t(2:end), diff(T.yMeasLog), Color=color, LineWidth=1);   % y_k - y_{k-1}
plot(ax(3), T.t, T.uAppliedLog, Color=color, LineWidth=1);
end

% One run's zonotope measures: volume, centre error, containment and,
% with a fourth axis, rho_k.
function plotZonotopeDiag(ax, T, color)
m = T.m;
m(isinf(m)) = mInfPlot();              % theta* outside the affine hull of Z_k
plot(ax(1), T.t, T.vol, Color=color, LineWidth=1);
plot(ax(2), T.t, T.e, Color=color, LineWidth=1);
plot(ax(3), T.t, m, Color=color, LineWidth=1);
if numel(ax) > 3, plot(ax(4), T.t, T.rho, Color=color, LineWidth=1); end
end

% Where m_k = Inf is drawn on the log axis (a log axis cannot show Inf).
function v = mInfPlot()
v = 1e3;
end

% Reference and bounds, drawn once per group from its first run, after
% checking that every run has the same ones.
function decorateTracking(ax, runsG)
first = runsG.data{1};
if ~all(cellfun(@(T) isequal(T.yref, first.yref), runsG.data))
    warning('plotSim:yref', '%s: the runs have different references; drawing the first run''s.', runsG.label(1));
end
B = cell2mat(cellfun(@(T) T{:, ["yMin", "yMax", "uMin", "uMax", "deltaY"]}, runsG.data, UniformOutput=false));
if any(max(B, [], 1) > min(B, [], 1))
    warning('plotSim:bounds', '%s: the bounds change across runs or steps; drawing the first values.', runsG.label(1));
end

plot(ax(1), first.t, first.yref, 'k--', LineWidth=1.5);
yline(ax(1), [first.yMin(1), first.yMax(1)], 'k:', {num2str(first.yMin(1)), num2str(first.yMax(1))}, LineWidth=1.5);
ylabel(ax(1), 'y_k');
yline(ax(2), first.deltaY(1) * [-1, 1], 'k:', {num2str(-first.deltaY(1)), num2str(first.deltaY(1))}, LineWidth=1.5);
ylabel(ax(2), 'y_k - y_{k-1}'); title(ax(2), '\Deltay');
yline(ax(3), [first.uMin(1), first.uMax(1)], 'k:', {num2str(first.uMin(1)), num2str(first.uMax(1))}, LineWidth=1.5);
ylabel(ax(3), 'u_k'); title(ax(3), 'Applied input'); xlabel(ax(3), 'time [s]');

if height(runsG) > 1
    title(ax(1), sprintf(['%s: %d runs, %d leave [y_{min}, y_{max}], %d exceed \\Deltay, ' ...
        '%d leave [u_{min}, u_{max}] (red: any violation)'], tex(runsG.label(1)), height(runsG), ...
        nnz(runsG.nViolY), nnz(runsG.nViolDy), nnz(runsG.nViolU)));
else
    title(ax(1), sprintf('%s, run %d: RMSE %.4g', tex(runsG.label(1)), runsG.run(1), runsG.rmse(1)));
end
end

% One run (one row of runs): tracking error, converter codes and, for
% passive learning, one band per uncertain parameter, the interval hull
% c_k(i) +- d_i(k) of Z_k, with theta*_i.
function plotDetail(run)
T = run.data{1};
[~, name, ext] = fileparts(run.file);
n = 0;
if run.hasZon, n = size(T.thetaCenter, 2); end
ax = newAxes("Detail: " + name + ext, 1 + 2 * run.hasDig + n);

err = T.yref - T.yMeasLog;                     % yref_k - y_k
eMean = mean(err);
eRMSE = sqrt(mean(err.^2));
plot(ax(1), T.t, err, LineWidth=1.5);
yline(ax(1), eMean, 'r--', num2str(eMean), LineWidth=1.5);
yline(ax(1), eRMSE, 'k:', num2str(eRMSE), LineWidth=1.5);
legend(ax(1), 'e_k = y^*_k - y_k', 'Mean', 'RMSE');
title(ax(1), 'Tracking error');

if run.hasDig
    stairs(ax(2), T.t, T.yMeasDigLog, LineWidth=1.5);
    ylabel(ax(2), 'ADC code'); title(ax(2), 'Measured output, digital');
    stairs(ax(3), T.t, T.uAppliedDigLog, LineWidth=1.5);
    ylabel(ax(3), 'DAC code'); title(ax(3), 'Applied input, digital');
end

blue = [0 0.4470 0.7410];
for i = 1:n
    a = ax(1 + 2 * run.hasDig + i);
    c = T.thetaCenter(:, i); d = T.d(:, i);
    fill(a, [T.t; flipud(T.t)], [c - d; flipud(c + d)], blue, FaceAlpha=0.25, EdgeColor="none");
    plot(a, T.t, c, Color=blue, LineWidth=1);
    plot(a, T.t, T.thetaTrue(:, i), 'k--', LineWidth=1.5);
    ylabel(a, sprintf('\\theta_%d', i));
    legend(a, 'c_k \pm d(k)', 'c_k', '\theta^*', Location="best");
end
if n > 0, title(ax(2 + 2 * run.hasDig), 'Interval hull of Z_k per uncertain parameter'); end
xlabel(ax(end), 'time [s]');
linkaxes(ax, "x");
end

% Several groups: runs with violations per group, and per-run metrics
% paired by run index.
function plotComparison(runs)
runs.group = removecats(runs.group);   % only this set's groups
metricNames = ["maxViolY", "maxViolDy", "rmse"];
labels = ["Largest excursion outside [y_{min}, y_{max}]", ...
          "Largest excess of |\Deltay| over \Deltay_{max}", "RMSE"];
if any(runs.hasZon)                    % groups without a zonotope plot nothing here
    metricNames(end+1) = "fracContained";
    labels(end+1) = "Fraction of steps with \theta^* \in Z_k";
end
ax = newAxes("Comparison: " + strjoin(string(categories(runs.group)), ", "), 1 + numel(metricNames));

runs.isViolY  = double(runs.nViolY  > 0);
runs.isViolDy = double(runs.nViolDy > 0);
runs.isViolU  = double(runs.nViolU  > 0);
cnt = groupsummary(runs, "group", "sum", ["isViolY", "isViolDy", "isViolU"]);
bar(ax(1), cnt.group, cnt{:, ["sum_isViolY", "sum_isViolDy", "sum_isViolU"]});
ax(1).TickLabelInterpreter = "none";
legend(ax(1), 'y outside [y_{min}, y_{max}]', '|\Deltay| > \Deltay_{max}', 'u outside [u_{min}, u_{max}]', Location="best");
ylabel(ax(1), 'Runs with violations');
title(ax(1), sprintf('%s runs per experiment', strjoin(string(cnt.GroupCount'), "/")));

groups = categories(runs.group);
for m = 1:numel(metricNames)
    a = ax(m + 1);
    for g = 1:numel(groups)
        R = runs(runs.group == groups{g}, :);
        plot(a, R.run, R.(metricNames(m)), 'o-', LineWidth=1.2, DisplayName=groups{g});
    end
    legend(a, Interpreter="none", Location="best");
    ylabel(a, labels(m));
end
xlabel(ax(end), 'Run (same true plant in every experiment)');
end

% Groups that can be compared run by run: the same run indices and, per
% run, the same plant parameters (from the summaries), i.e. the same seed,
% plant model and system. Returns one cell of group names per set of at
% least two such groups; plotSim() without tags finds every experiment in
% the folder, and unrelated ones are simply not compared. Groups without a
% summary (fileName mode) cannot be checked: they form one set, paired by
% run index only.
function clusters = pairedClusters(runs)
groups = categories(runs.group);
key = strings(numel(groups), 1);
for g = 1:numel(groups)
    R = runs(runs.group == groups{g}, :);       % sorted by run
    P = vertcat(R.plantParams{:});
    if size(P, 1) ~= height(R)
        key(g) = "unchecked";
    else
        key(g) = mat2str([R.run, P], 17);        % identical runs and plants <=> identical key
    end
end
[~, ~, id] = unique(key, "stable");
clusters = {};
for c = 1:max(id)
    members = groups(id == c);
    if numel(members) < 2, continue; end
    if key(find(id == c, 1)) == "unchecked"
        warning('plotSim:pairingUnchecked', ['%s: no summary, so the runs are paired by run ' ...
            'index only; the plant parameters are not checked.'], strjoin(members, ", "));
    end
    clusters{end+1} = members; %#ok<AGROW>
end
end
