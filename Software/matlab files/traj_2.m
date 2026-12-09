% simulation for arm reach range and behavior if wall is tilted

clear; clc; close all;

%% MODULE 1: ROBOT SETUP
robot = importrobot( ...
    'C:\Users\TCZ\Desktop\Muqeet\Cleaning Drone\AerialCleaningDrone-main\CAD Files\URDF\Assembly_arm_base_below.SLDASM\urdf\Assembly_arm_base_below.SLDASM.urdf');

robot.DataFormat = 'struct';

jointNames = {'rotate_base_joint', 'arm_joint', 'forearm_joint'};

%% MODULE 2: ROBOT PARAMETERS
L1 = 0.25;     % Link 1 length (m)
L2 = 0.22;     % Link 2 length (m) 

COXA  = 0.05;  % meters
FEMUR = L1;
TIBIA = L2;

% Wall orientation about the wall centre, in degrees (world axes).
wallRotX_deg = 0;
wallRotY_deg = 0;
wallRotZ_deg = 60;

% Shoulder offset used inside the IK (previously hidden in the IK function).
% These make the IK frame differ from the world frame.
% Set both to 0 if the URDF base frame is already at the shoulder pivot.
ikOffsetY = 0.01;   % m
ikOffsetZ = 0.10;   % m

% Joint angle offsets: not necessary if servos are calibrated according to
% the IK calculations performed
offsetBase_deg     = 0;
offsetShoulder_deg = 0;
offsetForearm_deg  = 0;

%% MODULE 3: CLEANING AREA / TRAJECTORY PARAMETERS
xMin = -0.30;
xMax =  0.30;

zMin = -0.50;
zMax = -0.10;

wallY = 0.3;        % Adjustable wall Y-coordinate (m) at the wall centre
rowSpacing = 0.05;  % Spacing between lawn-mower passes (m)
pointsPerPass = 40;

%% MODULE 4: GENERATE LAWN-MOWER TRAJECTORY
% Trajectory is defined in the wall's own local coordinates:
% column 1 = X along the wall, column 2 = Z (height) along the wall.
zRows = zMin:rowSpacing:zMax;
if isempty(zRows) || zRows(end) < zMax
    zRows = [zRows zMax];
end

trajectory = [];
for i = 1:length(zRows)
    xPass = linspace(xMin, xMax, pointsPerPass);
    if mod(i,2) == 0
        xPass = fliplr(xPass);
    end
    trajectory = [trajectory;
        xPass(:), repmat(zRows(i),length(xPass),1)]; %#ok<AGROW>
end

zCenter = (zMin + zMax)/2;

%% MODULE 5: GUI INITIALIZATION
fig = figure('Name','Drone Cleaning Arm', ...
    'NumberTitle','off','Position',[100 100 1000 700]);

ax = axes('Parent',fig,'Position',[0.07 0.22 0.88 0.73]);

show(robot,homeConfiguration(robot),'Parent',ax);
hold(ax,'on');
grid(ax,'on');
axis(ax,'equal');

% Editable wall Y position
% Since we assumed that wall is present along the Y axis
uicontrol(fig,'Style','text','String','Wall Y position (m)', ...
    'Position',[20 105 130 25], ...
    'HorizontalAlignment','left');

yBox = uicontrol(fig,'Style','edit','String',num2str(wallY), ...
    'Position',[150 105 90 28]);

% Editable wall rotation about X, Y, Z
uicontrol(fig,'Style','text','String','Wall rot X (deg)', ...
    'Position',[20 72 100 25],'HorizontalAlignment','left');
rxBox = uicontrol(fig,'Style','edit','String',num2str(wallRotX_deg), ...
    'Position',[120 72 50 28]);

uicontrol(fig,'Style','text','String','Y', ...
    'Position',[180 72 20 25],'HorizontalAlignment','left');
ryBox = uicontrol(fig,'Style','edit','String',num2str(wallRotY_deg), ...
    'Position',[200 72 50 28]);

uicontrol(fig,'Style','text','String','Z', ...
    'Position',[260 72 20 25],'HorizontalAlignment','left');
rzBox = uicontrol(fig,'Style','edit','String',num2str(wallRotZ_deg), ...
    'Position',[280 72 50 28]);

% Readouts
distanceText = uicontrol(fig,'Style','text', ...
    'Position',[270 105 400 25], ...
    'HorizontalAlignment','left');

jointText = uicontrol(fig,'Style','text', ...
    'Position',[270 40 700 45], ...
    'HorizontalAlignment','left');

setappdata(fig,'wallY',wallY);
setappdata(fig,'rotX',wallRotX_deg);
setappdata(fig,'rotY',wallRotY_deg);
setappdata(fig,'rotZ',wallRotZ_deg);

yBox.Callback  = @(src,~) updateParam(src,fig,'wallY');
rxBox.Callback = @(src,~) updateParam(src,fig,'rotX');
ryBox.Callback = @(src,~) updateParam(src,fig,'rotY');
rzBox.Callback = @(src,~) updateParam(src,fig,'rotZ');

% Graphics objects created ONCE and updated in the loop
hWall = patch(ax,'Vertices',zeros(4,3),'Faces',[1 2 3 4], ...
    'FaceColor',[0.7 0.8 0.9],'FaceAlpha',0.25,'EdgeColor','b');
hPt   = plot3(ax,NaN,NaN,NaN,'r.','MarkerSize',15);
hTrail = plot3(ax,NaN,NaN,NaN,'g-','LineWidth',1);
trail = zeros(0,3);

skippedPoints = 0;
rotate3d(fig,'on');

%% MODULE 6: ANIMATION LOOP
dt = 0.001;

for k = 1:size(trajectory,1)

    if ~isvalid(fig)
        break;
    end

    % MODULE 6A: READ GUI INPUT
    wallY = getappdata(fig,'wallY');
    rx = deg2rad(getappdata(fig,'rotX'));
    ry = deg2rad(getappdata(fig,'rotY'));
    rz = deg2rad(getappdata(fig,'rotZ'));

    % Wall rotation matrix (world axes), applied about the wall centre.
    R = rotZ(rz) * rotY(ry) * rotX(rx);
    wallCenter = [0; wallY; zCenter];

    % MODULE 6B: MAP LOCAL TRAJECTORY ONTO THE ROTATED WALL
    % Local wall point is [x; 0; z - zCenter]. The same R is used to draw the wall.
    pLocal = [trajectory(k,1); 0; trajectory(k,2) - zCenter];
    pWorld = wallCenter + R * pLocal;

    targetX = pWorld(1);
    targetY = pWorld(2);
    targetZ = pWorld(3);

    % MODULE 6C: INVERSE KINEMATICS
    % IMPORTANT: verify joint axes / zero-angle conventions against the URDF.
    [qBase_raw, qShoulder_raw, qForearm_raw] = ...
        armIK(targetX, targetY, targetZ, COXA, FEMUR, TIBIA, ikOffsetY, ikOffsetZ);

    if any(isnan([qBase_raw,qShoulder_raw,qForearm_raw]))
        skippedPoints = skippedPoints + 1;
        fprintf('Skipped point %d: X=%.3f, Y=%.3f, Z=%.3f\n', ...
            k, targetX, targetY, targetZ);
        continue;
    end

    % MODULE 6D: APPLY JOINT OFFSETS
    qBase     = qBase_raw     + deg2rad(offsetBase_deg);
    qShoulder = qShoulder_raw + deg2rad(offsetShoulder_deg);
    qForearm  = qForearm_raw  + deg2rad(offsetForearm_deg);

    % MODULE 6E: UPDATE ROBOT CONFIGURATION
    config = homeConfiguration(robot);
    config = setJointAngle(config,jointNames{1},qBase);
    config = setJointAngle(config,jointNames{2},qShoulder);
    config = setJointAngle(config,jointNames{3},qForearm);

    % MODULE 6F: DRAW ROBOT
    show(robot,config,'Parent',ax, ...
        'PreservePlot',false,'FastUpdate',true);
    hold(ax,'on');

    % MODULE 6G: UPDATE ROTATED WALL (same R and centre as the trajectory)
    zCorners = [zMin; zMin; zMax; zMax];
    xCorners = [xMin; xMax; xMax; xMin];

    cornersLocal = [xCorners, zeros(4,1), zCorners - zCenter]';   % 3x4
    cornersWorld = wallCenter + R * cornersLocal;                 % 3x4
    hWall.Vertices = cornersWorld';

    % Target point and trail
    set(hPt,'XData',targetX,'YData',targetY,'ZData',targetZ);
    trail(end+1,:) = [targetX targetY targetZ]; %#ok<SAGROW>
    set(hTrail,'XData',trail(:,1),'YData',trail(:,2),'ZData',trail(:,3));

    % MODULE 6H: UPDATE GUI READOUTS
    set(distanceText,'String',sprintf( ...
        'Wall Y: %.3f m | Rot X/Y/Z: %.1f / %.1f / %.1f deg', ...
        wallY, rad2deg(rx), rad2deg(ry), rad2deg(rz)));

    set(jointText,'String',sprintf( ...
        'Base: %.1f deg | Shoulder: %.1f deg | Forearm: %.1f deg', ...
        rad2deg(qBase),rad2deg(qShoulder),rad2deg(qForearm)));

    title(ax,sprintf('Trajectory point %d / %d', k, size(trajectory,1)));

    axis(ax,'manual');
    xlim(ax,[min(xMin,-0.5) max(xMax,0.5)]);
    ylim(ax,[min(-0.4,wallY-0.3) max(0.8,wallY+0.3)]);
    zlim(ax,[-0.9 0.2]);

    grid(ax,'on');
    drawnow;
    pause(dt);
end

fprintf('Done. Skipped points: %d of %d\n', skippedPoints, size(trajectory,1));

%% MODULE 7: LOCAL FUNCTIONS
function config = setJointAngle(config,jointName,angle)
    idx = find(strcmp({config.JointName},jointName),1);
    if isempty(idx)
        error('Joint not found: %s',jointName);
    end
    config(idx).JointPosition = angle;
end

% IK function: for more details check README file
function [qBase_raw, qShoulder_raw, qForearm_raw] = armIK( ...
        targetX, targetY, targetZ, COXA, FEMUR, TIBIA, ikOffsetY, ikOffsetZ)

    targetY = targetY + ikOffsetY;
    targetZ = targetZ + ikOffsetZ;

    % Base joint rotation (angle measured from the Y axis)
    theta_c_rad = atan2(targetX, targetY);
    qBase_raw = theta_c_rad;

    % Project into side-view plane. Direction from Y axis is (sin, cos).
    x1 = targetX - COXA * sin(theta_c_rad);
    y1 = targetY - COXA * cos(theta_c_rad);
    y_new = sqrt(x1^2 + y1^2);

    % Distance from shoulder pivot to target
    L = sqrt(y_new^2 + targetZ^2);
    alpha = atan2(y_new, -targetZ);

    % Shoulder joint angle
    term1 = (FEMUR^2 + L^2 - TIBIA^2) / (2 * FEMUR * L);
    if term1 < -1 || term1 > 1
        qBase_raw = NaN; qShoulder_raw = NaN; qForearm_raw = NaN;
        return;
    end
    qShoulder_raw = alpha - acos(term1);

    % Forearm joint angle
    % NOTE: asin of a law-of-cosines ratio is unusual (acos is typical).
    % Kept as in your original; verify against the URDF zero-angle convention.
    term2 = (FEMUR^2 + TIBIA^2 - L^2) / (2 * FEMUR * TIBIA);
    if term2 < -1 || term2 > 1
        qBase_raw = NaN; qShoulder_raw = NaN; qForearm_raw = NaN;
        return;
    end
    qForearm_raw = asin(term2);
end

function R = rotX(a)
    R = [1 0 0; 0 cos(a) -sin(a); 0 sin(a) cos(a)];
end

function R = rotY(a)
    R = [cos(a) 0 sin(a); 0 1 0; -sin(a) 0 cos(a)];
end

function R = rotZ(a)
    R = [cos(a) -sin(a) 0; sin(a) cos(a) 0; 0 0 1];
end

function updateParam(src,fig,name)
    value = str2double(src.String);
    if isfinite(value)
        setappdata(fig,name,value);
    else
        src.String = num2str(getappdata(fig,name));
    end
end