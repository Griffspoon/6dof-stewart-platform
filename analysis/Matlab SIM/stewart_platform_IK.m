% Rotary Stewart platform inverse kinematics. Run this script in base MATLAB.
% Run the script, then use the sliders. The inputs below set the startup pose.
% Zero translation and rotation replay the neutral pose in the STEP.
% X and Y lie in the base plane, and +Z points up toward the top plate.
% Origin is the lower plate CAD origin. From that part's CAD axes, the mapping
% is [X, -Z, Y]. The moving point is the top plate CAD origin at its top face.
% Rotation is Rz(yaw)*Ry(pitch)*Rx(roll) relative to the exported orientation.

translationFromCAD_mm = [0, 0, 0];  % [X, Y, Z] offset from the exported position
rollPitchYaw_deg = [0, 0, 0];        % [roll, pitch, yaw] relative to the STEP
showIsometricView = true;

% Optional measured servo settings, with one row per motor in the table.
% Enter the command that reproduces the CAD horn pose, the command direction
% (+1 if a positive model angle increases the command, otherwise -1), and
% the measured minimum/maximum command angles. Leave unknown values as NaN.
servoCommandAtCAD_deg = nan(6, 1);
servoCommandDirection = nan(6, 1);
servoCommandLimits_deg = nan(6, 2);

% Geometry from 001_6dof-platform_A.STEP (SolidWorks export 2026-12-23 14:35:24).
% The exported top is at the neutral mate with a -0.4683 deg model pitch.
% Its horn angles define zero. The as-exported ball centers give a 22 mm
% effective arm radius. The horn's physical mounting-hole radius is 20 mm.
% Motors are numbered counterclockwise from +X, viewed from above.
% STEP motor occurrences in row order are 8, 7, 4, 3, 6, 5.
% The CAD uses SER0037 bodies, SG90 horns and 59935K11 rod ends.
cadTopPosition_mm = [-3.863, 0, 115.552];
cadTopOrientation_deg = [0, -0.4683, 0]; % Actual neutral orientation in the base frame
shaftCenter_mm = [                 % Point on shaft axis in lower ball's orbit plane
     87.3908919083,  25.1383456637, 18.9000000009
    -21.9249999983,  88.2519052838, 18.9000000060
    -65.4658919080,  63.1135596202, 18.9000000009
    -65.4658919083, -63.1135596196, 18.9000000003
    -21.9250000003, -88.2519052838, 18.9000000009
     87.3908919080, -25.1383456642, 18.9000000003];
shaftAxis = [                     % Points toward splined end of each shaft
     sqrt(3)/2,  0.5, 0
             0,    1, 0
    -sqrt(3)/2,  0.5, 0
    -sqrt(3)/2, -0.5, 0
             0,   -1, 0
     sqrt(3)/2, -0.5, 0];
lowerBallAtCAD_mm = [             % Sphere centers, measured at exported pose
     95.4477865915,  11.1833947213, 33.8781772018
    -40.7049085087,  88.2519052838, 30.3592773070
    -56.9746567898,  77.8208102639, 32.8855534283
    -56.9746567901, -77.8208102634, 32.8855534276
    -40.7049085094, -88.2519052838, 30.3592773076
     95.4477865911, -11.1833947218, 33.8781772012];
upperBallOffset_mm = [            % Relative to top origin in the exported orientation
     49.7375909172,  72.9198729811, -4.5936338861
     38.3408572850,  79.5000000000, -4.6867857597
    -87.9558489140,   6.5801270189, -5.7190793263
    -87.9558489140,  -6.5801270189, -5.7190793263
     38.3408572850, -79.5000000000, -4.6867857597
     49.7375909172, -72.9198729811, -4.5936338861];
rodLength_mm = 110.5 * ones(6, 1); % Ball center to ball center

validateattributes(translationFromCAD_mm, {'numeric'}, {'real', 'finite', 'numel', 3});
validateattributes(rollPitchYaw_deg, {'numeric'}, {'real', 'finite', 'numel', 3});
initialPose = [translationFromCAD_mm(:).', rollPitchYaw_deg(:).'];
U = lowerBallAtCAD_mm - shaftCenter_mm;
U = U - dot(U, shaftAxis, 2) .* shaftAxis; % Remove any axial rounding error
V = cross(shaftAxis, U, 2);
referenceD = upperBallOffset_mm + cadTopPosition_mm - shaftCenter_mm;
branch = -sign(dot(referenceD, V, 2));
model = struct('reference', cadTopPosition_mm, 'neutralRotation', poseRotation(cadTopOrientation_deg), ...
    'centers', shaftCenter_mm, ...
    'U', U, 'V', V, 'upperOffsets', upperBallOffset_mm, 'lengths', rodLength_mm, ...
    'rotationScale', max(vecnorm(upperBallOffset_mm, 2, 2)));
[angleFromCAD_deg, upperBall_mm, reachable, indeterminate] = ...
    solvePlatformAngles(model, initialPose, branch);
desiredTopPosition_mm = model.reference + initialPose(1:3);
lowerBall_mm = hornEndpoints(model, angleFromCAD_deg);
rodError_mm = vecnorm(upperBall_mm - lowerBall_mm, 2, 2) - rodLength_mm;
geometryStatus = repmat("Unreachable", 6, 1);
geometryStatus(indeterminate) = "Indeterminate";
geometryStatus(reachable) = "Reachable";

% Check the servo command range only where calibration is available.
% Equivalent angles allow a command on either side of the +/-180 wrap.
% This model checks rod closure. Ball joint travel and collisions need CAD
% or physical checks. Confirm the installed horn and linkage dimensions.
servoCommand_deg = nan(6, 1);
commandStatus = repmat("No geometric solution", 6, 1);
for motor = find(reachable).'
    atCAD = servoCommandAtCAD_deg(motor);
    direction = servoCommandDirection(motor);
    limits = servoCommandLimits_deg(motor, :);
    commandStatus(motor) = "Calibration needed";
    if any(isnan([atCAD, direction, limits]))
        continue
    end
    assert(all(isfinite([atCAD, direction, limits])) && abs(direction) == 1 && ...
        limits(1) <= atCAD && atCAD <= limits(2) && ...
        limits(1) < limits(2) && diff(limits) < 360, ...
        'Invalid servo calibration for motor %d.', motor);
    candidates = atCAD + direction * (angleFromCAD_deg(motor) + [-360, 0, 360]);
    inRange = candidates >= limits(1) - 1e-7 & candidates <= limits(2) + 1e-7;
    commandStatus(motor) = "Outside servo range";
    if any(inRange)
        servoCommand_deg(motor) = max(limits(1), min(limits(2), candidates(find(inRange, 1))));
        commandStatus(motor) = "Within servo range";
    end
end

results = table((1:6).', shaftCenter_mm(:, 1), shaftCenter_mm(:, 2), ...
    angleFromCAD_deg, rodError_mm, geometryStatus, servoCommand_deg, commandStatus, ...
    'VariableNames', {'Motor', 'ShaftX_mm', 'ShaftY_mm', 'AngleFromCAD_deg', ...
    'RodError_mm', 'GeometryStatus', 'ServoCommand_deg', 'CommandStatus'});
fprintf('Top plate position [X Y Z] in mm: [%.3f %.3f %.3f]\n', desiredTopPosition_mm);
disp(results);

if showIsometricView
    showPlatform(model, initialPose, angleFromCAD_deg, branch);
end

function [angles, upper, reachable, indeterminate] = solvePlatformAngles(model, pose, branch)
    upper = model.upperOffsets * poseRotation(pose(4:6)).' + model.reference + pose(1:3);
    D = upper - model.centers;
    % Rod closure reduces to a*cos(theta) + b*sin(theta) = rhs.
    a = dot(D, model.U, 2);
    b = dot(D, model.V, 2);
    rhs = (dot(D, D, 2) + dot(model.U, model.U, 2) - model.lengths.^2) / 2;
    amplitude = hypot(a, b);
    tolerance = 1e-10 * max(1, max(amplitude, abs(rhs)));
    indeterminate = amplitude <= tolerance & abs(rhs) <= tolerance;
    reachable = amplitude > tolerance & abs(rhs) <= amplitude + tolerance;
    ratio = rhs(reachable) ./ amplitude(reachable);
    theta = atan2d(b(reachable), a(reachable)) + ...
        branch(reachable) .* acosd(max(-1, min(1, ratio)));
    angles = nan(6, 1);
    angles(reachable) = atan2d(sind(theta), cosd(theta));
    angles(abs(angles) < 1e-7) = 0;
end

function R = poseRotation(rpy)
    c = cosd(rpy);
    s = sind(rpy);
    Rx = [1, 0, 0; 0, c(1), -s(1); 0, s(1), c(1)];
    Ry = [c(2), 0, s(2); 0, 1, 0; -s(2), 0, c(2)];
    Rz = [c(3), -s(3), 0; s(3), c(3), 0; 0, 0, 1];
    R = Rz * Ry * Rx;
end

function lower = hornEndpoints(model, angles)
    % Positive angles follow the right-hand rule about the shaft axes.
    lower = model.centers + model.U .* cosd(angles) + model.V .* sind(angles);
end

function [pose, converged] = solvePlatformPose(model, lower, seed)
    % Start from the displayed assembly to follow its forward-kinematic solution.
    pose = seed;
    position = model.reference + seed(1:3);
    R = poseRotation(seed(4:6));
    scale = model.rotationScale;
    converged = false;
    for iteration = 1:30
        offsets = model.upperOffsets * R.';
        vectors = offsets + position - lower;
        lengths = vecnorm(vectors, 2, 2);
        error_mm = lengths - model.lengths;
        if norm(error_mm, inf) <= 1e-6
            pitch = atan2d(-R(3,1), hypot(R(1,1), R(2,1)));
            if abs(pitch) >= 90 - 1e-8
                rpy = [0, pitch, atan2d(-R(1,2), R(2,2))];
            else
                rpy = [atan2d(R(3,2), R(3,3)), pitch, atan2d(R(2,1), R(1,1))];
            end
            rpy([1,3]) = rpy([1,3]) + 360 * round((seed([4,6]) - rpy([1,3])) / 360);
            pose = [position - model.reference, rpy];
            converged = true;
            return
        end

        directions = vectors ./ max(lengths, eps);
        J = [directions, cross(offsets, directions, 2) / scale];
        step = -((J.' * J + 1e-8 * eye(6)) \ (J.' * error_mm));
        fraction = min(1, 30 / max(norm(step), eps));
        for trial = 1:10
            trialPosition = position + fraction * step(1:3).';
            trialR = incrementalRotation(fraction * step(4:6) / scale) * R;
            trialLengths = vecnorm(model.upperOffsets * trialR.' + trialPosition - lower, 2, 2);
            if norm(trialLengths - model.lengths) < norm(error_mm)
                break
            end
            fraction = fraction / 2;
        end
        if trial == 10 && norm(trialLengths - model.lengths) >= norm(error_mm)
            return
        end
        position = trialPosition;
        R = trialR;
    end
end

function R = incrementalRotation(rotationVector)
    angle = norm(rotationVector);
    R = eye(3);
    if angle > eps
        axis = rotationVector / angle;
        K = [0, -axis(3), axis(2); axis(3), 0, -axis(1); -axis(2), axis(1), 0];
        R = R + sin(angle) * K + (1 - cos(angle)) * K * K;
    end
end

function showPlatform(model, pose, angles, initialBranch)
    hornLimits = [-135, 135];
    branch = initialBranch;
    if any(~isfinite(angles) | abs(angles) > hornLimits(2))
        pose = zeros(1, 6);
        angles = zeros(6, 1);
    end

    previous = findall(groot, 'Type', 'figure', 'Tag', 'StewartPlatformIsometric');
    if ~isempty(previous)
        close(previous);
    end
    window = uifigure('Name', 'Stewart Platform', 'Position', [100, 100, 1060, 665], ...
        'Tag', 'StewartPlatformIsometric');
    layout = uigridlayout(window, [2, 2], 'ColumnWidth', {310, '1x'}, ...
        'RowHeight', {'1x', 32}, 'Padding', [12, 12, 12, 12]);
    controls = uigridlayout(layout, [3, 1], 'RowHeight', {'1x', '1x', 28}, ...
        'Padding', [0, 0, 0, 0]);
    controls.Layout.Row = 1;
    controls.Layout.Column = 1;
    ax = uiaxes(layout);
    ax.Layout.Row = 1;
    ax.Layout.Column = 2;
    status = uilabel(layout, 'Text', 'All six rods close.', 'WordWrap', 'on');
    status.Layout.Row = 2;
    status.Layout.Column = [1, 2];

    colors = [0.75, 0.25, 0.18; 0.60, 0.40, 0.05; 0.16, 0.50, 0.28; ...
        0.04, 0.41, 0.62; 0.32, 0.28, 0.70; 0.61, 0.25, 0.52];
    poseNames = {'X (mm)', 'Y (mm)', 'Z (mm)', 'Rot X (deg)', 'Rot Y (deg)', 'Rot Z (deg)'};
    hornNames = arrayfun(@(n) sprintf('Horn %d', n), 1:6, 'UniformOutput', false);
    poseLimits = [-40, 40; -38, 38; -27, 27; -21, 21; -20, 20; -24, 24];
    [poseSliders, poseReadout] = addSliders('Top plate from neutral', poseNames, ...
        poseLimits, repmat([0.15, 0.15, 0.15], 6, 1), true);
    [hornSliders, hornReadout] = addSliders('Horn angles from neutral (deg)', hornNames, ...
        repmat(hornLimits, 6, 1), colors, false);
    uibutton(controls, 'Text', 'Reset to neutral', 'ButtonPushedFcn', @(~, ~) resetPose());

    % Draw the simplified plates, rods and effective cranks.
    hexagon = [cosd((0:60:300).'), sind((0:60:300).')];
    hold(ax, 'on');
    drawPlate(ax, [63.452994616 * hexagon, zeros(6, 1)], ...
        [75 * hexagon, -10 * ones(6, 1)], [0.40, 0.46, 0.54]);
    topOutline = [86.602540378 * hexagon, zeros(6, 1)];
    topPatches = drawPlate(ax, topOutline, topOutline - [0, 0, 10], [0.20, 0.54, 0.84]);
    rods = gobjects(6, 1);
    horns = gobjects(6, 1);
    for rodIndex = 1:6
        rods(rodIndex) = plot3(ax, nan, nan, nan, '-', ...
            'Color', colors(rodIndex, :), 'LineWidth', 2.5);
        horns(rodIndex) = plot3(ax, nan, nan, nan, '-', ...
            'Color', 0.72 * colors(rodIndex, :), 'LineWidth', 5, ...
            'Marker', 'o', 'MarkerIndices', 1, 'MarkerSize', 6, ...
            'MarkerFaceColor', 0.72 * colors(rodIndex, :));
    end
    render();
    xlabel(ax, 'X (mm)');
    ylabel(ax, 'Y (mm)');
    zlabel(ax, 'Z (mm)');
    grid(ax, 'on');
    axis(ax, 'equal');
    axis(ax, 'vis3d');
    view(ax, 45, asind(1/sqrt(3)));
    camproj(ax, 'orthographic');
    ax.Interactions = [rotateInteraction zoomInteraction];
    updateSliders(0, 0);

    function [sliders, readouts] = addSliders(titleText, names, bounds, labelColors, isPose)
        panel = uipanel(controls, 'Title', titleText, 'FontWeight', 'bold');
        rows = uigridlayout(panel, [6, 3], 'ColumnWidth', {77, '1x', 55}, ...
            'RowHeight', repmat({'1x'}, 1, 6), 'Padding', [9, 5, 9, 5]);
        sliders = gobjects(6, 1);
        readouts = gobjects(6, 1);
        for channel = 1:6
            label = uilabel(rows, 'Text', names{channel}, 'FontColor', labelColors(channel, :));
            label.Layout.Row = channel;
            label.Layout.Column = 1;
            sliders(channel) = uislider(rows, 'Limits', bounds(channel, :), ...
                'Value', 0, 'MajorTicks', [], 'MinorTicks', []);
            sliders(channel).Layout.Row = channel;
            sliders(channel).Layout.Column = 2;
            sliders(channel).ValueChangingFcn = @(~, event) change(isPose, channel, event.Value, false);
            sliders(channel).ValueChangedFcn = @(source, ~) change(isPose, channel, source.Value, true);
            readouts(channel) = uilabel(rows, 'HorizontalAlignment', 'right');
            readouts(channel).Layout.Row = channel;
            readouts(channel).Layout.Column = 3;
        end
    end

    function change(isPose, channel, value, committed)
        message = 'All six rods close.';
        if isPose
            requested = pose;
            requested(channel) = value;
            [candidate, ~, reachable] = solvePlatformAngles(model, requested, branch);
            outsideTravel = abs(candidate) > hornLimits(2) + 1e-8;
            if ~all(reachable)
                message = sprintf('Rods %s cannot close at this pose. Holding the last solved pose.', ...
                    strtrim(num2str(find(~reachable).')));
            elseif any(outsideTravel)
                message = sprintf('Horns %s exceed 270 deg of travel on this branch. Holding the last solved pose.', ...
                    strtrim(num2str(find(outsideTravel).')));
            else
                pose = requested;
                angles = max(hornLimits(1), min(hornLimits(2), candidate));
            end
        else
            candidate = angles;
            candidate(channel) = value;
            lower = hornEndpoints(model, candidate);
            [solution, converged] = solvePlatformPose(model, lower, pose);
            if converged
                pose = solution;
                angles = candidate;
                upper = model.upperOffsets * poseRotation(pose(4:6)).' + model.reference + pose(1:3);
                tangent = model.V .* cosd(angles) - model.U .* sind(angles);
                slope = dot(upper - model.centers, tangent, 2);
                branch(slope > 1e-7) = -1;
                branch(slope < -1e-7) = 1;
            else
                message = 'No nearby platform pose found for those horn angles. Holding the last solved pose.';
            end
        end
        status.Text = message;
        render();
        updateSliders(isPose * channel * ~committed, ~isPose * channel * ~committed);
    end

    function resetPose()
        pose = zeros(1, 6);
        angles = zeros(6, 1);
        branch = initialBranch;
        status.Text = 'All six rods close.';
        render();
        updateSliders(0, 0);
    end

    function updateSliders(activePose, activeHorn)
        for channel = 1:6
            if channel ~= activePose
                % Allow forward solutions beyond the pose sliders' initial span.
                limits = poseSliders(channel).Limits;
                poseSliders(channel).Limits = [min(limits(1), floor(pose(channel))), ...
                    max(limits(2), ceil(pose(channel)))];
                poseSliders(channel).Value = pose(channel);
            end
            if channel ~= activeHorn
                hornSliders(channel).Value = angles(channel);
            end
            poseReadout(channel).Text = sprintf('%.1f', pose(channel));
            hornReadout(channel).Text = sprintf('%.1f', angles(channel));
        end
    end

    function render()
        R = poseRotation(pose(4:6));
        position = model.reference + pose(1:3);
        plateRotation = R * model.neutralRotation;
        top = topOutline * plateRotation.' + position;
        underside = (topOutline - [0, 0, 10]) * plateRotation.' + position;
        set(topPatches, 'Vertices', [top; underside]);
        upper = model.upperOffsets * R.' + position;
        lower = hornEndpoints(model, angles);
        for leg = 1:6
            set(rods(leg), 'XData', [lower(leg, 1), upper(leg, 1)], ...
                'YData', [lower(leg, 2), upper(leg, 2)], ...
                'ZData', [lower(leg, 3), upper(leg, 3)]);
            set(horns(leg), 'XData', [model.centers(leg, 1), lower(leg, 1)], ...
                'YData', [model.centers(leg, 2), lower(leg, 2)], ...
                'ZData', [model.centers(leg, 3), lower(leg, 3)]);
        end
    end
end

function pieces = drawPlate(ax, top, bottom, color)
    vertices = [top; bottom];
    edge = (1:6).';
    next = [2:6, 1].';
    sides = [edge, next, next + 6, edge + 6];
    pieces = [patch(ax, 'Vertices', vertices, 'Faces', sides, 'FaceColor', 0.75 * color); ...
        patch(ax, 'Vertices', vertices, 'Faces', [1:6; 12:-1:7], 'FaceColor', color)];
end
