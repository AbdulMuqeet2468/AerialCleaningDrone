% tried to find out envelope of the arm
% doesnt work as expected
clear; clc; close all;

%% 1. LOAD URDF
urdfPath = ['C:\Users\TCZ\Desktop\Muqeet\Cleaning Drone\' ...
    'AerialCleaningDrone-main\CAD Files\URDF\' ...
    'Assembly_arm_base_below.SLDASM\urdf\' ...
    'Assembly_arm_base_below.SLDASM.urdf'];

robot = importrobot(urdfPath);
robot.DataFormat = 'struct';

jointNames = {'rotate_base_joint', 'arm_joint', 'forearm_joint'};

% IMPORTANT: Verify this is the actual cleaning-tip body.
endName = robot.BodyNames{end};
tipOffset = [0 0 0];

%% 2. ROBOT PARAMETERS
L1 = 0.25;
L2 = 0.22;

COXA  = 0.05;
FEMUR = L1;
TIBIA = L2;

ikOffsetY = 0.01;
ikOffsetZ = 0.10;

offsetBase_deg     = 0;
offsetShoulder_deg = 0;
offsetForearm_deg  = 0;

jointOffsets = deg2rad([offsetBase_deg, ...
                        offsetShoulder_deg, ...
                        offsetForearm_deg]);

%% 3. SPHERE AND GRID
R = 0.4;
center = [0 0 0];

spacing = 0.04;
positionTolerance = 0.01;

v = -R:spacing:R;
[X,Y,Z] = ndgrid(v,v,v);

inside = X.^2 + Y.^2 + Z.^2 <= R^2;

targets = [X(inside)+center(1), ...
           Y(inside)+center(2), ...
           Z(inside)+center(3)];

N = size(targets,1);

fprintf('Target points: %d\n',N);
fprintf('End-effector body: %s\n',endName);

%% 4. READ URDF JOINT LIMITS
cfgStruct = homeConfiguration(robot);
idx = zeros(1,3);
limits = zeros(3,2);

for j = 1:3
    idx(j) = find(strcmp({cfgStruct.JointName}, ...
        jointNames{j}),1);

    if isempty(idx(j))
        error('Joint not found: %s',jointNames{j});
    end

    found = false;

    for b = 1:robot.NumBodies
        body = robot.Bodies{b};

        if strcmp(body.Joint.Name,jointNames{j})
            limits(j,:) = body.Joint.PositionLimits;
            found = true;
            break;
        end
    end

    if ~found || any(~isfinite(limits(j,:))) || ...
            limits(j,1) >= limits(j,2)
        error('Invalid joint limits for %s. Check the URDF.', ...
            jointNames{j});
    end

    fprintf('%s limits: %.1f to %.1f deg\n', ...
        jointNames{j},rad2deg(limits(j,1)), ...
        rad2deg(limits(j,2)));
end

%% 5. PREPARE ROBOT
robot.DataFormat = 'column';
cfgHome = homeConfiguration(robot);

% Class labels:
% 0 = unreachable / invalid IK / FK mismatch
% 1 = reachable and collision-free
% 2 = reachable but colliding

class = zeros(N,1);
positionError = nan(N,1);
jointAngles = nan(N,3);

countIKFail = 0;
countLimitFail = 0;
countFKFail = 0;

%% 6. IK, FORWARD KINEMATICS AND COLLISION CHECK
wb = waitbar(0,'Testing workspace points...');

for i = 1:N

    x = targets(i,1);
    y = targets(i,2);
    z = targets(i,3);

    % Call the included IK function
    [qBase,qShoulder,qForearm] = armIK( ...
        x,y,z,COXA,FEMUR,TIBIA,ikOffsetY,ikOffsetZ);

    q = [qBase,qShoulder,qForearm] + jointOffsets;

    % Check IK result
    if any(~isfinite(q))
        countIKFail = countIKFail + 1;
        continue;
    end

    % Check joint limits
    if any(q(:) < limits(:,1)) || any(q(:) > limits(:,2))
        countLimitFail = countLimitFail + 1;
        continue;
    end

    % Apply IK solution to URDF configuration
    cfg = cfgHome;
    cfg(idx(1)) = q(1);
    cfg(idx(2)) = q(2);
    cfg(idx(3)) = q(3);

    % Forward kinematics validation
    T = getTransform(robot,cfg,endName);
    p = T * [tipOffset(:);1];
    actualPosition = p(1:3)';

    err = norm(actualPosition - targets(i,:));
    positionError(i) = err;

    if i <= 10
        fprintf('\nTarget:    [% .3f % .3f % .3f]\n', ...
            targets(i,1), targets(i,2), targets(i,3));

        fprintf('IK angles: [% .3f % .3f % .3f] rad\n', q);

        fprintf('FK result: [% .3f % .3f % .3f]\n', ...
            actualPosition(1), actualPosition(2), actualPosition(3));

        fprintf('Position error: %.4f m\n', err);
    end

    if err > positionTolerance
        countFKFail = countFKFail + 1;
        continue;
    end

    jointAngles(i,:) = q;

    % Check robot collision geometry
    isColliding = checkCollision(robot,cfg, ...
        'SkippedSelfCollisions','parent');

    if isColliding
        class(i) = 2;
    else
        class(i) = 1;
    end

    if mod(i,25)==0 || i==N
        waitbar(i/N,wb);
    end
end

close(wb);

%% 7. SUMMARIZE
unreachable = class == 0;
free = class == 1;
colliding = class == 2;

fprintf('\n===== RESULTS =====\n');
fprintf('Total targets:              %d\n',N);
fprintf('IK failures:                %d\n',countIKFail);
fprintf('Joint limit violations:     %d\n',countLimitFail);
fprintf('FK validation failures:     %d\n',countFKFail);
fprintf('Reachable, collision-free:  %d\n',nnz(free));
fprintf('Reachable, colliding:       %d\n',nnz(colliding));

%% 8. PLOT
figure('Color','w','Name','Workspace Feasibility');
hold on;

scatter3(targets(unreachable,1), ...
         targets(unreachable,2), ...
         targets(unreachable,3), ...
         8,[0.65 0.65 0.65],'filled');

scatter3(targets(free,1), ...
         targets(free,2), ...
         targets(free,3), ...
         12,[0 0.6 0.15],'filled');

scatter3(targets(colliding,1), ...
         targets(colliding,2), ...
         targets(colliding,3), ...
         12,[0.9 0.1 0.1],'filled');

% Reference sphere
[ux,uy,uz] = sphere(32);

surf(center(1)+R*ux,center(2)+R*uy,center(3)+R*uz, ...
    'FaceColor','none', ...
    'EdgeColor',[0.2 0.2 0.2], ...
    'EdgeAlpha',0.15);

axis equal;
grid on;
view(135,25);

xlabel('X (m)');
ylabel('Y (m)');
zlabel('Z (m)');
title('IK Reachability and Collision Map');

legend('Unreachable / invalid IK', ...
       'Reachable and collision-free', ...
       'Reachable but colliding', ...
       'Reference sphere', ...
       'Location','bestoutside');

%% 9. SAVE RESULTS
results = table(targets(:,1),targets(:,2),targets(:,3), ...
    class,positionError, ...
    'VariableNames',{'X','Y','Z','Class','PositionError'});

writetable(results,'workspace_results.csv');
save('workspace_results.mat','results','targets', ...
    'class','positionError','jointAngles','R','center');

disp('Saved workspace_results.csv and workspace_results.mat');


%% 10. YOUR INVERSE KINEMATICS FUNCTION
function [qBase_raw,qShoulder_raw,qForearm_raw] = armIK( ...
        targetX,targetY,targetZ,COXA,FEMUR,TIBIA,ikOffsetY,ikOffsetZ)

    targetY = targetY + ikOffsetY;
    targetZ = targetZ + ikOffsetZ;

    % Base rotation measured from the Y axis
    theta_c_rad = atan2(targetX,targetY);
    qBase_raw = theta_c_rad;

    % Project into the side-view plane
    x1 = targetX - COXA*sin(theta_c_rad);
    y1 = targetY - COXA*cos(theta_c_rad);
    y_new = sqrt(x1^2 + y1^2);

    % Distance from shoulder pivot to target
    L = sqrt(y_new^2 + targetZ^2);
    alpha = atan2(y_new,-targetZ);

    % Shoulder joint angle
    term1 = (FEMUR^2 + L^2 - TIBIA^2) / ...
            (2*FEMUR*L);

    if term1 < -1 || term1 > 1
        qBase_raw = NaN;
        qShoulder_raw = NaN;
        qForearm_raw = NaN;
        return;
    end

    qShoulder_raw = alpha - acos(term1);

    % Forearm angle using your original equation
    term2 = (FEMUR^2 + TIBIA^2 - L^2) / ...
            (2*FEMUR*TIBIA);

    if term2 < -1 || term2 > 1
        qBase_raw = NaN;
        qShoulder_raw = NaN;
        qForearm_raw = NaN;
        return;
    end

    qForearm_raw = asin(term2);
end
