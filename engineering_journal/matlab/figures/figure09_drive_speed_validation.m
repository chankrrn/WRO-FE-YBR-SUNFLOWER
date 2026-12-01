%% Figure 09
% DRIVE-SPEED MODEL VS. TAPE MEASUREMENTS
% WRO 2026 Future Engineers | engineering_journal/1-mech.md, Section 14.1
%
% QUESTION:
%   Can the supplier's motor data plus our gearing and tyre size predict how
%   fast the robot really drives, and is the speed constant used by the
%   robot's navigation software (mm_per_s_at_full = 482) consistent with it?
%
% SOURCE-BACKED (supplier / documentation):
%   CHP-20GP-180 gearbox output: 780 rpm no-load, 680 rpm at rated torque, 12 V.
%   External gearing: V2.4 = 18:28, V1.3 = 16:28 (1-mech Section 5).
%   LEGO tyre 49.5 mm outside diameter (1-mech Section 3.2).
%   Speed command scale 0-255, mapped linearly to 0-100 % PWM duty by
%   src/Raspberrypi/classes/motor_manager.py (SPEED_FULL_SCALE = 255).
%
% MEASURED (tape and stopwatch, 1-mech Section 14.1):
%   V2.4: 870 mm in 3.01 s at speed command 60 (replacement DFR0592).
%   V1.3: 700 mm in 3.00 s at speed command 60 (earlier robot, earlier tyres).
%
% MODEL ASSUMPTIONS:
%   Wheel speed is proportional to PWM duty. The real operating point lies
%   between the no-load and rated-torque motor speeds, so the model is a
%   band, not a single line. Tyre slip and supply droop are not modelled.
%
% Requires base MATLAB R2020a+ (exportgraphics); run the entire script.
% Results: visualization/09_drive_speed_validation.png
%          visualization/09_simulation_inputs.mat

clearvars; close all; clc;

%% 1. Inputs
p.project = 'YBR-SUNFLOWER | WRO 2026 Future Engineers';
p.figureID = '09/10';
p.motorNoLoadRpm = 780;          % gearbox output, no load [supplier]
p.motorRatedRpm = 680;           % gearbox output, rated torque [supplier]
p.gearV24 = 18/28;               % external gearing, V2.4
p.gearV13 = 16/28;               % external gearing, V1.3
p.tireDiameterMm = 49.5;         % LEGO 49.5 x 20 tyre
p.commandFullScale = 255;        % MotorManager speed-command full scale
p.cmd = 0:255;                   % speed commands to plot
p.softwareMmPerSAt100 = 482;     % config.toml startup.mm_per_s_at_full

m.v24Cmd = 60;  m.v24DistMm = 870; m.v24TimeS = 3.01;
m.v13Cmd = 60;  m.v13DistMm = 700; m.v13TimeS = 3.00;

assert(p.motorRatedRpm < p.motorNoLoadRpm);
assert(m.v24TimeS > 0 && m.v13TimeS > 0);
assert(p.gearV24 > p.gearV13);

%% 2. Model and comparison
wheelCircMm = pi * p.tireDiameterMm;                    % 155.5 mm
duty = p.cmd / p.commandFullScale;                      % 0..1
vNoLoad = duty * p.motorNoLoadRpm * p.gearV24 * wheelCircMm / 60;   % mm/s
vRated  = duty * p.motorRatedRpm  * p.gearV24 * wheelCircMm / 60;   % mm/s
vSoftware = p.cmd / 100 * p.softwareMmPerSAt100;        % robot's own model

v24Meas = m.v24DistMm / m.v24TimeS;                     % 289 mm/s
v13Meas = m.v13DistMm / m.v13TimeS;                     % 233 mm/s
bandLow  = interp1(p.cmd, vRated,  m.v24Cmd);           % 267 mm/s
bandHigh = interp1(p.cmd, vNoLoad, m.v24Cmd);           % 306 mm/s
bandMid  = (bandLow + bandHigh) / 2;
inBand   = (v24Meas >= bandLow) && (v24Meas <= bandHigh);
errMidPct = 100 * (v24Meas - bandMid) / bandMid;
gearOnlyGainPct = 100 * (p.gearV24 / p.gearV13 - 1);    % +12.5 %
measuredGainPct = 100 * (v24Meas / v13Meas - 1);        % +24 %

%% 3. Figure
ink = [0.13 0.15 0.20]; muted = [0.45 0.48 0.55];
blue = [0.18 0.38 0.71]; grey = [0.62 0.64 0.68]; red = [0.79 0.31 0.23];

fig = figure('Color', [1 1 1], 'Units', 'pixels', 'Position', [70 70 1480 880]);
ax = axes('Parent', fig, 'Position', [0.09 0.30 0.86 0.58], ...
    'FontName', 'Arial', 'FontSize', 13, 'Box', 'off', ...
    'XColor', ink, 'YColor', ink, 'LineWidth', 1.0);
hold(ax, 'on'); grid(ax, 'on');
ax.GridAlpha = 0.12;

hBand = fill(ax, [p.cmd fliplr(p.cmd)], [vRated fliplr(vNoLoad)], blue, ...
    'FaceAlpha', 0.18, 'EdgeColor', 'none');
plot(ax, p.cmd, vNoLoad, '-', 'Color', blue, 'LineWidth', 1.0);
plot(ax, p.cmd, vRated,  '-', 'Color', blue, 'LineWidth', 1.0);
hSw = plot(ax, p.cmd, vSoftware, '--', 'Color', ink, 'LineWidth', 2.0);
hV24 = plot(ax, m.v24Cmd, v24Meas, 'o', 'MarkerSize', 11, ...
    'MarkerFaceColor', red, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5);
hV13 = plot(ax, m.v13Cmd, v13Meas, 's', 'MarkerSize', 10, ...
    'MarkerFaceColor', grey, 'MarkerEdgeColor', 'w', 'LineWidth', 1.5);

text(ax, m.v24Cmd + 6, v24Meas + 25, ...
    sprintf('V2.4 measured: %.0f mm/s', v24Meas), ...
    'FontName', 'Arial', 'FontSize', 12, 'FontWeight', 'bold', 'Color', red);
text(ax, m.v13Cmd + 6, v13Meas - 30, ...
    sprintf('V1.3 measured: %.0f mm/s (16:28, earlier tyres)', v13Meas), ...
    'FontName', 'Arial', 'FontSize', 11, 'Color', muted);

xlim(ax, [0 255]); ylim(ax, [0 1400]);
xlabel(ax, 'Speed command (0-255 = 0-100 % PWM duty)', 'Color', ink);
ylabel(ax, 'Robot speed (mm/s)', 'Color', ink);
legend(ax, [hBand hSw hV24 hV13], ...
    {'Model band, 18:28: rated-torque to no-load motor speed', ...
     'Speed model used on the robot (482 mm/s per 100)', ...
     'V2.4 tape measurement', 'V1.3 tape measurement'}, ...
    'Location', 'northwest', 'FontSize', 11, 'Box', 'off');

annotation(fig, 'textbox', [0.09 0.90 0.86 0.08], ...
    'String', sprintf(['Figure %s - Drive-speed model vs. tape measurements  |  ' ...
    '%s'], p.figureID, p.project), ...
    'FontName', 'Arial', 'FontSize', 15, 'FontWeight', 'bold', ...
    'Color', ink, 'LineStyle', 'none', 'Interpreter', 'none');

if inBand
    verdict = 'INSIDE the model band';
else
    verdict = 'OUTSIDE the model band';
end
summary = sprintf(['At command %d the model predicts %.0f-%.0f mm/s; the tape gave %.0f mm/s ' ...
    '(%s, %+.1f %% from the band centre).\n' ...
    'Gearing alone (16:28 -> 18:28) explains +%.1f %%; measured V1.3 -> V2.4 gain is +%.1f %% ' ...
    '(tyres and the replacement motor board add the rest).\n' ...
    'The robot''s navigation filter uses %.0f mm/s per 100 command units, taken from the same tape run.'], ...
    m.v24Cmd, bandLow, bandHigh, v24Meas, verdict, errMidPct, ...
    gearOnlyGainPct, measuredGainPct, p.softwareMmPerSAt100);
annotation(fig, 'textbox', [0.09 0.04 0.86 0.17], 'String', summary, ...
    'FontName', 'Arial', 'FontSize', 12, 'Color', ink, ...
    'LineStyle', 'none', 'Interpreter', 'none', 'VerticalAlignment', 'top');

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
figurePath = fullfile(outDir, '09_drive_speed_validation.png');
inputPath  = fullfile(outDir, '09_simulation_inputs.mat');
exportgraphics(fig, figurePath, 'Resolution', 240, 'BackgroundColor', 'white');
save(inputPath, 'p', 'm', 'vNoLoad', 'vRated', 'vSoftware', ...
    'v24Meas', 'v13Meas', 'bandLow', 'bandHigh', 'errMidPct', ...
    'gearOnlyGainPct', 'measuredGainPct');

fprintf('\nYBR-SUNFLOWER | FIGURE 09/10 | DRIVE-SPEED VALIDATION\n');
fprintf('Model band at command %d: %.1f - %.1f mm/s\n', m.v24Cmd, bandLow, bandHigh);
fprintf('Measured V2.4: %.1f mm/s (%s, %+.1f %% from centre)\n', v24Meas, verdict, errMidPct);
fprintf('Gain from gearing only: +%.1f %%; measured gain: +%.1f %%\n', gearOnlyGainPct, measuredGainPct);
fprintf('SAVED: %s\n', figurePath);
