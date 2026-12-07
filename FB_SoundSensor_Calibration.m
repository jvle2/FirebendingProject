%% DFR0034 Double-Snap Statistical Calibration & Optimizer
clear; clc; close all;

% --- CONFIGURATION --
COM_PORT = "COM8";      % <--- CHANGE THIS TO YOUR ARDUINO PORT
BAUD_RATE = 9600;
SNAP_TRIALS = 10;       % Number of double-snaps to record (20 snaps total)
NOISE_SECONDS = 15;     % Seconds to record screams, talking, claps, etc.

% Connect to Arduino
fprintf('Connecting to Arduino on %s...\n', COM_PORT);
s = serialport(COM_PORT, BAUD_RATE);
configureTerminator(s, "LF");
flush(s);

% Wait for Arduino boot & START_CSV header
while true
    line = strtrim(readline(s));
    if line == "START_CSV"
        break;
    end
end
fprintf('Connected! Calibrating...\n\n');

%% PHASE 1: RECORD TARGET DOUBLE-SNAPS
fprintf('=== PHASE 1: DOUBLE-SNAP RECORDING ===\n');
fprintf('Perform %d normal double-snaps (pause ~2 seconds between each pair).\n', SNAP_TRIALS);

snapEvents = []; % Columns: [Gap_ms, PeakMag, Length_ms]
targetEvents = SNAP_TRIALS * 2;

while size(snapEvents, 1) < targetEvents
    if s.NumBytesAvailable > 0
        line = strtrim(readline(s));
        vals = str2double(split(line, ','));
        if numel(vals) == 3 && ~any(isnan(vals))
            snapEvents = [snapEvents; vals']; %#ok<AGROW>
            fprintf('Recorded Snap %d/%d -> Gap: %4d ms | Peak: %4d | Length: %3d ms\n', ...
                size(snapEvents, 1), targetEvents, vals(1), vals(2), vals(3));
        end
    end
end

%% PHASE 2: RECORD NEGATIVE SAMPLES (SCREAMS, VOICE, CLAPS)
fprintf('\n=== PHASE 2: NOISE & SCREAM REJECTION RECORDING ===\n');
fprintf('For the next %d seconds: SCREAM, talk loudly, clap, or tap the desk!\n', NOISE_SECONDS);
pause(1);
flush(s);

noiseEvents = [];
tStart = tic;
while toc(tStart) < NOISE_SECONDS
    if s.NumBytesAvailable > 0
        line = strtrim(readline(s));
        vals = str2double(split(line, ','));
        if numel(vals) == 3 && ~any(isnan(vals))
            noiseEvents = [noiseEvents; vals']; %#ok<AGROW>
            fprintf('[Noise] Gap: %4d ms | Peak: %4d | Length: %3d ms\n', ...
                vals(1), vals(2), vals(3));
        end
    end
end

% Close Serial Port
clear s;
fprintf('\nRecording complete! Running statistical optimization...\n\n');

%% PHASE 3: STATISTICAL OPTIMIZATION
% Separate Snap 1 and Snap 2 (every 2nd event is Snap 2)
snapPeaks   = snapEvents(:, 2);
snapLengths = snapEvents(:, 3);
snap2Gaps   = snapEvents(2:2:end, 1); % Valid inter-snap gaps

% 1. Optimal Minimum Peak Threshold (SNAP_HIGH_THRESH)
% Set to 5th percentile of your snaps with a 15% safety margin below it
opt_SNAP_HIGH_THRESH = round(prctile(snapPeaks, 5) * 0.85);

% 2. Optimal Pulse Width Window (MIN_SNAP_WIDTH & MAX_SNAP_WIDTH)
opt_MIN_SNAP_WIDTH = max(1, floor(min(snapLengths) * 0.7));

if ~isempty(noiseEvents)
    noiseLengths = noiseEvents(:, 3);
    % Grid search for the pulse length cutoff that maximizes Youden's J (TPR - FPR)
    candidateWidths = 5:1:250;
    bestScore = -inf;
    opt_MAX_SNAP_WIDTH = round(prctile(snapLengths, 95) * 1.25);
    
    for w = candidateWidths
        tpr = mean(snapLengths <= w);      % True Positive Rate (Snaps accepted)
        fpr = mean(noiseLengths <= w);     % False Positive Rate (Noise accepted)
        score = tpr - (1.5 * fpr);         % Penalize false triggers from screams
        if score > bestScore
            bestScore = score;
            opt_MAX_SNAP_WIDTH = w;
        end
    end
else
    % Fallback if no noise was recorded: 95th percentile + 25% buffer
    opt_MAX_SNAP_WIDTH = round(prctile(snapLengths, 95) * 1.25);
end

% 3. Optimal Double-Snap Gap Window (SNAP_MIN_GAP & SNAP_MAX_GAP)
% Filter out any accidental >1500ms pauses in case a pair was missed
validGaps = snap2Gaps(snap2Gaps < 1500);
if isempty(validGaps), validGaps = snap2Gaps; end

gapMean = mean(validGaps);
gapStd  = std(validGaps);
opt_SNAP_MIN_GAP = max(80, round(min(validGaps) - 1.5 * gapStd));
opt_SNAP_MAX_GAP = round(max(validGaps) + 2.0 * gapStd);

%% DISPLAY ARDUINO CONSTANTS & VISUALIZATION
fprintf('=====================================================\n');
fprintf('   COPY THESE OPTIMIZED CONSTANTS INTO ARDUINO IDE   \n');
fprintf('=====================================================\n');
fprintf('const int SNAP_HIGH_THRESH = %d;\n', opt_SNAP_HIGH_THRESH);
fprintf('const unsigned long MIN_SNAP_WIDTH = %d;\n', opt_MIN_SNAP_WIDTH);
fprintf('const unsigned long MAX_SNAP_WIDTH = %d;\n', opt_MAX_SNAP_WIDTH);
fprintf('const unsigned long SNAP_MIN_GAP   = %d;\n', opt_SNAP_MIN_GAP);
fprintf('const unsigned long SNAP_MAX_GAP   = %d;\n', opt_SNAP_MAX_GAP);
fprintf('=====================================================\n');

% Plot Separation Clusters
figure('Name', 'DFR0034 Snap vs. Scream Classification', 'Color', 'w');
scatter(snapLengths, snapPeaks, 70, 'b', 'filled', 'DisplayName', 'Your Snaps'); hold on;
if ~isempty(noiseEvents)
    scatter(noiseEvents(:,3), noiseEvents(:,2), 70, 'r', 'x', 'LineWidth', 1.5, 'DisplayName', 'Screams / Noise');
end
xline(opt_MAX_SNAP_WIDTH, '--k', 'LineWidth', 1.5, 'DisplayName', sprintf('Max Width Cutoff (%d ms)', opt_MAX_SNAP_WIDTH));
yline(opt_SNAP_HIGH_THRESH, ':g', 'LineWidth', 1.5, 'DisplayName', sprintf('Min Peak Cutoff (%d)', opt_SNAP_HIGH_THRESH));
xlabel('Pulse Length / Duration (ms)');
ylabel('Peak Sound Magnitude (0-1023)');
title('Decision Boundary: Snaps vs. Screams/Noise');
legend('Location', 'best');
grid on;
