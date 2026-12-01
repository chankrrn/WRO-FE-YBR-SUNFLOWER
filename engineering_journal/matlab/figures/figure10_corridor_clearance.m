%% Figure 10
% OPEN CHALLENGE: RACING-LINE CLEARANCE IN NARROW CORRIDORS
% WRO 2026 Future Engineers | engineering_journal/3-software.md, Section 13
%
% QUESTION:
%   At the International Final a corridor can be 1000 mm or 600 mm wide
%   (+/-100 mm). Our Open Challenge racing line is a rounded square set
%   wall_margin_mm away from the outer wall, with 700 mm corner arcs.
%   Which wall_margin_mm keeps the robot clear of BOTH walls when corridors
%   are narrow? This model chose the value now deployed on the robot.
%
% SOURCE-BACKED:
%   Field: outer walls 3000 mm apart (src/Raspberrypi/classes/field_map.py).
%   Racing line geometry: src/Raspberrypi/classes/racing_line.py
%     (straights at half = 1500 - wall_margin_mm, corner centre at half - r).
%   Corner radius 700 mm: tasks/qualification/config.toml.
%   Robot body width 140 mm (1-mech Section 3.2) -> half-width 70 mm.
%
% SIMULATED (Python, src/Raspberrypi/test_driving.py, 25 Nov 2026):
%   all corridors 600 mm, wall_margin 320 -> worst inner-wall gap 1-14 mm
%   all corridors 600 mm, wall_margin 260 -> worst inner-wall gap 83-97 mm
%
% MODEL ASSUMPTIONS:
%   The robot centre follows the line exactly; gap = distance from the line
%   to the wall minus the half-width. Tracking error and the body's yaw
%   overhang are NOT modelled; the Python simulator shows they cost about
%   25-40 mm, so we require a design gap of 50 mm.
%   All four corridors are given the same width (worst case).
%
% Requires base MATLAB R2020a+ (exportgraphics, tiledlayout); run the entire script.
% Results: visualization/10_corridor_clearance.png
%          visualization/10_simulation_inputs.mat

clearvars; close all; clc;

%% 1. Inputs
p.project = 'YBR-SUNFLOWER | WRO 2026 Future Engineers';
p.figureID = '10/10';
p.outerHalfMm = 1500;            % centre to outer wall
p.cornerRadiusMm = 700;          % racing-line corner radius
p.robotHalfWidthMm = 70;         % 140 mm body
p.designGapMm = 50;              % required model gap (covers tracking error)
p.wallMarginsMm = 180:5:420;     % candidates to scan
p.corridorsMm = [1000 700 600 500];
p.oldMarginMm = 320;             % value before 25 Nov 2026
p.newMarginMm = 260;             % value deployed after this study
p.samplesPerSegment = 4000;

% Python-simulator check points (worst inner gap range, mm)
sim.marginMm = [320 260];
sim.gapLowMm = [1 83];
sim.gapHighMm = [14 97];

assert(all(p.outerHalfMm - p.wallMarginsMm > p.cornerRadiusMm));
assert(p.designGapMm > 0 && p.robotHalfWidthMm > 0);

%% 2. Model
nM = numel(p.wallMarginsMm);
nC = numel(p.corridorsMm);
innerGap = zeros(nC, nM);
outerGap = p.wallMarginsMm - p.robotHalfWidthMm;
for i = 1:nC
    innerHalf = p.outerHalfMm - p.corridorsMm(i);
    for j = 1:nM
        P = racingQuadrant(p.outerHalfMm - p.wallMarginsMm(j), ...
            p.cornerRadiusMm, p.samplesPerSegment);
        innerGap(i, j) = gapToBlock(P, innerHalf) - p.robotHalfWidthMm;
    end
end

% Allowed window per corridor width: both gaps >= design gap
window = nan(nC, 2);
for i = 1:nC
    ok = innerGap(i, :) >= p.designGapMm & outerGap >= p.designGapMm;
    if any(ok)
        window(i, :) = [min(p.wallMarginsMm(ok)) max(p.wallMarginsMm(ok))];
    end
end
iOld = find(p.wallMarginsMm == p.oldMarginMm, 1);
iNew = find(p.wallMarginsMm == p.newMarginMm, 1);
i600 = find(p.corridorsMm == 600, 1);
gapOld600 = innerGap(i600, iOld);
gapNew600 = innerGap(i600, iNew);

%% 3. Figure
ink = [0.13 0.15 0.20]; muted = [0.45 0.48 0.55];
blue = [0.18 0.38 0.71]; red = [0.79 0.31 0.23]; amber = [0.71 0.46 0.11];
shades = [0.10 0.10 0.10; 0.40 0.40 0.40; 0.18 0.38 0.71; 0.79 0.31 0.23];

fig = figure('Color', [1 1 1], 'Units', 'pixels', 'Position', [60 60 1600 900]);
tl = tiledlayout(fig, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Figure %s - Racing-line clearance in narrow corridors  |  %s', ...
    p.figureID, p.project), 'FontName', 'Arial', 'FontSize', 15, ...
    'FontWeight', 'bold', 'Color', ink, 'Interpreter', 'none');

% (a) Geometry, one quarter of the field
axA = nexttile(tl);
hold(axA, 'on'); axis(axA, 'equal'); box(axA, 'on');
set(axA, 'FontName', 'Arial', 'FontSize', 12, 'XColor', ink, 'YColor', ink);
plot(axA, [0 1500 1500], [1500 1500 0], '-', 'Color', ink, 'LineWidth', 3);
plot(axA, [0 500 500], [500 500 0], '-', 'Color', muted, 'LineWidth', 2.5);
plot(axA, [0 900 900], [900 900 0], '-', 'Color', red, 'LineWidth', 2.5);
Pold = racingQuadrant(p.outerHalfMm - p.oldMarginMm, p.cornerRadiusMm, 400);
Pnew = racingQuadrant(p.outerHalfMm - p.newMarginMm, p.cornerRadiusMm, 400);
hOld = plot(axA, Pold(:,1), Pold(:,2), '--', 'Color', amber, 'LineWidth', 2);
hNew = plot(axA, Pnew(:,1), Pnew(:,2), '-', 'Color', blue, 'LineWidth', 2.5);
text(axA, 520, 440, 'inner wall, 1000 mm corridor', 'FontName', 'Arial', ...
    'FontSize', 10, 'Color', muted);
text(axA, 920, 840, 'inner wall, 600 mm corridor', 'FontName', 'Arial', ...
    'FontSize', 10, 'Color', red);
xlim(axA, [0 1550]); ylim(axA, [0 1550]);
xlabel(axA, 'x from field centre (mm)'); ylabel(axA, 'y from field centre (mm)');
title(axA, '(a) One quarter of the field', 'FontSize', 13, 'Color', ink);
legend(axA, [hOld hNew], {sprintf('Old line, wall margin %d mm', p.oldMarginMm), ...
    sprintf('New line, wall margin %d mm', p.newMarginMm)}, ...
    'Location', 'southwest', 'FontSize', 11, 'Box', 'off');

% (b) Gap vs wall margin
axB = nexttile(tl);
hold(axB, 'on'); grid(axB, 'on'); box(axB, 'off');
set(axB, 'FontName', 'Arial', 'FontSize', 12, 'XColor', ink, 'YColor', ink);
axB.GridAlpha = 0.12;
h = gobjects(nC + 3, 1);
for i = 1:nC
    h(i) = plot(axB, p.wallMarginsMm, innerGap(i, :), '-', ...
        'Color', shades(i, :), 'LineWidth', 2);
end
h(nC + 1) = plot(axB, p.wallMarginsMm, outerGap, '--', 'Color', ink, 'LineWidth', 1.5);
plot(axB, [min(p.wallMarginsMm) max(p.wallMarginsMm)], [p.designGapMm p.designGapMm], ...
    ':', 'Color', muted, 'LineWidth', 1.5);
plot(axB, [min(p.wallMarginsMm) max(p.wallMarginsMm)], [0 0], '-', 'Color', muted, 'LineWidth', 1);
text(axB, 185, p.designGapMm + 15, sprintf('design gap %d mm', p.designGapMm), ...
    'FontName', 'Arial', 'FontSize', 10, 'Color', muted);
for k = 1:numel(sim.marginMm)
    plot(axB, [sim.marginMm(k) sim.marginMm(k)], [sim.gapLowMm(k) sim.gapHighMm(k)], ...
        '-', 'Color', red, 'LineWidth', 7);
end
h(nC + 2) = plot(axB, NaN, NaN, '-', 'Color', red, 'LineWidth', 7);
h(nC + 3) = plot(axB, [p.newMarginMm p.newMarginMm], [-150 800], '-', ...
    'Color', blue, 'LineWidth', 1.5);
xlim(axB, [180 420]); ylim(axB, [-150 800]);
xlabel(axB, 'wall\_margin\_mm (racing line to outer wall, mm)');
ylabel(axB, 'Smallest gap between robot body and wall (mm)');
title(axB, '(b) Gap to the inner wall vs. wall margin', 'FontSize', 13, 'Color', ink);
labels = cell(nC + 3, 1);
for i = 1:nC
    labels{i} = sprintf('inner wall, %d mm corridors', p.corridorsMm(i));
end
labels{nC + 1} = 'outer wall (any corridor)';
labels{nC + 2} = 'Python simulator, 600 mm corridors';
labels{nC + 3} = sprintf('chosen: %d mm', p.newMarginMm);
legend(axB, h, labels, 'Location', 'southoutside', 'NumColumns', 2, ...
    'FontSize', 10, 'Box', 'off');

%% 4. Save
scriptDir = fileparts(mfilename('fullpath'));
if isempty(scriptDir)
    error('Run the complete saved .m script from its figures folder.');
end
outDir = fullfile(fileparts(scriptDir), 'visualization');
if ~exist(outDir, 'dir')
    [ok, message] = mkdir(outDir);
    if ~ok
        error('Cannot create output folder: %s', message);
    end
end
figurePath = fullfile(outDir, '10_corridor_clearance.png');
inputPath  = fullfile(outDir, '10_simulation_inputs.mat');
exportgraphics(fig, figurePath, 'Resolution', 240, 'BackgroundColor', 'white');
save(inputPath, 'p', 'sim', 'innerGap', 'outerGap', 'window', 'gapOld600', 'gapNew600');

fprintf('\nYBR-SUNFLOWER | FIGURE 10/10 | CORRIDOR CLEARANCE\n');
for i = 1:nC
    if isnan(window(i, 1))
        fprintf('%4d mm corridors: no wall margin gives %d mm on both sides\n', ...
            p.corridorsMm(i), p.designGapMm);
    else
        fprintf('%4d mm corridors: wall margin %d-%d mm keeps >= %d mm on both sides\n', ...
            p.corridorsMm(i), window(i, 1), window(i, 2), p.designGapMm);
    end
end
fprintf('600 mm corridors: inner gap %.0f mm at %d (old) -> %.0f mm at %d (new)\n', ...
    gapOld600, p.oldMarginMm, gapNew600, p.newMarginMm);
fprintf('SAVED: %s\n', figurePath);

%% Local functions
function P = racingQuadrant(halfMm, radiusMm, n)
% One quarter of the rounded-square racing line (x, y >= 0), as in racing_line.py.
c = halfMm - radiusMm;
ys = linspace(0, c, n)';
t = linspace(0, pi/2, n)';
xs = linspace(c, 0, n)';
P = [repmat(halfMm, n, 1), ys; ...
     c + radiusMm * cos(t), c + radiusMm * sin(t); ...
     xs, repmat(halfMm, n, 1)];
end

function d = gapToBlock(P, innerHalf)
% Smallest distance from the path to the square inner block (negative = inside).
dx = max(P(:,1) - innerHalf, 0);
dy = max(P(:,2) - innerHalf, 0);
dist = hypot(dx, dy);
inside = P(:,1) < innerHalf & P(:,2) < innerHalf;
dist(inside) = -min(innerHalf - P(inside,1), innerHalf - P(inside,2));
d = min(dist);
end
