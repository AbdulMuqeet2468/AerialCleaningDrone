% angle input based rotation
% used to calibrate servo angles and IK planning
%clear; clc; close all;

%% MODULE 1: LOAD ROBOT
robot = importrobot( ...
    'C:\Users\TCZ\Desktop\Muqeet\Cleaning Drone\AerialCleaningDrone-main\CAD Files\URDF\Assembly_arm_base_below.SLDASM\urdf\Assembly_arm_base_below.SLDASM.urdf');

robot.DataFormat = 'struct';

jointNames = {'rotate_base_joint', 'arm_joint', 'forearm_joint'};

%% MODULE 2: INITIAL ANGLES (DEGREES)
base_deg     = 0;
shoulder_deg = 0;
forearm_deg  = 0;

%% MODULE 3: DISPLAY ROBOT
fig = figure('Name','Manual Joint Angle Control', ...
    'NumberTitle','off','Position',[100 100 1000 650]);

ax = axes('Parent',fig,'Position',[0.05 0.25 0.9 0.7]);

config = homeConfiguration(robot);

config = setJointAngle(config,jointNames{1},deg2rad(base_deg));
config = setJointAngle(config,jointNames{2},deg2rad(shoulder_deg));
config = setJointAngle(config,jointNames{3},deg2rad(forearm_deg));

show(robot,config,'Parent',ax);
axis(ax,'equal');
grid(ax,'on');
view(ax,135,25);
rotate3d(fig,'on');

%% MODULE 4: ANGLE INPUT BOXES
uicontrol(fig,'Style','text','String','Base angle (deg)', ...
    'Position',[50 150 120 25]);
baseBox = uicontrol(fig,'Style','edit','String',num2str(base_deg), ...
    'Position',[180 150 100 30]);

uicontrol(fig,'Style','text','String','Shoulder angle (deg)', ...
    'Position',[320 150 140 25]);
shoulderBox = uicontrol(fig,'Style','edit','String',num2str(shoulder_deg), ...
    'Position',[460 150 100 30]);

uicontrol(fig,'Style','text','String','Forearm angle (deg)', ...
    'Position',[600 150 130 25]);
forearmBox = uicontrol(fig,'Style','edit','String',num2str(forearm_deg), ...
    'Position',[730 150 100 30]);

uicontrol(fig,'Style','pushbutton','String','Update Robot', ...
    'Position',[400 80 150 40], ...
    'Callback',@(~,~) updateRobot());

%% MODULE 5: UPDATE FUNCTION
function updateRobot()
fig = gcbf;
robot = getappdata(fig,'robot');
ax = getappdata(fig,'ax');
jointNames = getappdata(fig,'jointNames');

base_deg = str2double(getappdata(fig,'baseBox').String);
shoulder_deg = str2double(getappdata(fig,'shoulderBox').String);
forearm_deg = str2double(getappdata(fig,'forearmBox').String);

if any(~isfinite([base_deg,shoulder_deg,forearm_deg]))
    errordlg('Enter valid numeric angles.','Invalid input');
    return;
end

config = homeConfiguration(robot);
config = setJointAngle(config,jointNames{1},deg2rad(base_deg));
config = setJointAngle(config,jointNames{2},deg2rad(shoulder_deg));
config = setJointAngle(config,jointNames{3},deg2rad(forearm_deg));

show(robot,config,'Parent',ax,'PreservePlot',false);
axis(ax,'equal');
grid(ax,'on');
view(ax,135,25);
end

function config = setJointAngle(config,jointName,angle)
idx = find(strcmp({config.JointName},jointName),1);
if isempty(idx)
    error('Joint not found: %s',jointName);
end
config(idx).JointPosition = angle;
end

%% MODULE 6: STORE GUI REFERENCES
setappdata(fig,'robot',robot);
setappdata(fig,'ax',ax);
setappdata(fig,'jointNames',jointNames);
setappdata(fig,'baseBox',baseBox);
setappdata(fig,'shoulderBox',shoulderBox);
setappdata(fig,'forearmBox',forearmBox);
