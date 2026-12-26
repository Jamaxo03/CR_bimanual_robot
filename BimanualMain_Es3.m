function BimanualMain_Es3()
%BIMANUALMAIN Assemble and run the two-Panda task-priority simulation.
%
% The control vector is q_dot = [q_dot_left; q_dot_right]. At every sample the active task hierarchy computes this fourteen-dimensional reference, BimanualSim integrates it, UDPInterface sends the resulting state or command, and SimulationLogger stores the signals required for analysis.
%% Make exercise dependencies visible to MATLAB
% if you have issues, clear the paths from Home -> Set Path to avoid
% ambiguities with other scripts
addpath('./tools');
addpath('./icat');
addpath('./tpik');

%% Configure the simulation
dt = 0.005;
endTime = 7;
realRobot = false;

% Each PandaArm loads the common mechanical model from panda.mat. The two instances differ only through their fixed world-to-base transforms.
wTbLeft = eye(4);
wTbRight = [-1 0 0 1.06;
            0 -1 0 -0.01;
            0 0 1 0;
            0 0 0 1];
eRt = RPYToRotationMatrix(0,0,-44.9949*pi/180);
eTt = [eRt, [0;0;0.2104]; 
       0, 0, 0, 1];
leftArm = PandaArm(wTbLeft, eTt);
rightArm = PandaArm(wTbRight, eTt);
bimanualSystem = BimanualSim(dt, leftArm, rightArm, endTime);

%% Define the object and individual tool goals
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);

% TODO: derive distinct left and right tool goals from the object pose and the desired grasp transforms.
lenght_object = 0.12;

toolGoalObjectPosition_left = objectPosition - [lenght_object/2; 0; 0];
toolGoalObjectPosition_right = objectPosition + [lenght_object/2; 0; 0];

leftArm.setGoal(objectPosition, objectOrientation, toolGoalObjectPosition_left, leftArm.wTt(1:3,1:3) * RPYToRotationMatrix(0, 30*pi/180, 0));
rightArm.setGoal(objectPosition, objectOrientation, toolGoalObjectPosition_right, rightArm.wTt(1:3,1:3) * RPYToRotationMatrix(0, 30*pi/180, 0));

% The cooperative-motion object goal is stored now for tasks introduced in the following exercise phases.
wTog = [RPYToRotationMatrix(0, 0, 0) [0.60; 0.40; 0.48]; 0 0 0 1];
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
% PARAMETERS
minimumManipulability = 0.02;
manipulabilityActivationThreshold = 0.05;
minAltitude = 0.15;
deltaAltitude = 0.03;

leftJointLimit = TaskJointLimit(leftArm, "left", "left joint");
rightJointLimit = TaskJointLimit(rightArm, "right", "right joint");
leftMinAltitude = TaskMinimumAltitude(leftArm, "left", "left altitude", minAltitude, deltaAltitude);
rightMinAltitude = TaskMinimumAltitude(rightArm, "right", "right altitude", minAltitude, deltaAltitude);
leftManipulabilityTask = TaskManipulability(leftArm, "left", "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, "right", "right manipulability", minimumManipulability, manipulabilityActivationThreshold);
leftToolTask = TaskTool(leftArm, "left", "left tool");
rightToolTask = TaskTool(rightArm, "right", "right tool");
%robotStopTask = TaskStop(leftArm, rightArm, "left", "right", "robot stop task");

%%%%%%%%%%%%%%%%%%%
leftTasks  = {leftJointLimit, leftMinAltitude, leftManipulabilityTask, leftToolTask};
rightTasks = {rightJointLimit, rightMinAltitude, rightManipulabilityTask, rightToolTask};

left_ActionManager = ArmActionManager(leftArm, "left");
left_ActionManager.setUnifiedList(leftTasks, 2);
left_ActionManager.addAction("go to", leftTasks);
left_ActionManager.setCurrentAction("go to", bimanualSystem.time);

right_ActionManager = ArmActionManager(rightArm, "right");
right_ActionManager.setUnifiedList(rightTasks, 2);
right_ActionManager.addAction("go to", rightTasks);
right_ActionManager.setCurrentAction("go to", bimanualSystem.time);

%%%%%%%%%%%%%%%%%%%



%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, [leftTasks, rightTasks]);
posTol = 0.005;  
rotTol = 0.02;
%flag_Stop= true; 
phase  = 1;       % 1 presa, 2 trasporto, 3 stop
tGrasp = NaN;

%% Run the closed-loop kinematic simulation
tic
for step = 1:bimanualSystem.maxSteps
    % In real-robot mode, replace the simulated configuration with the latest measurements before computing the new reference.
    [q_left, q_right] = robotUDP.receive(bimanualSystem.time);
    if realRobot
        bimanualSystem.leftArm.q = q_left;
        bimanualSystem.rightArm.q = q_right;
        bimanualSystem.updateKinematics();
    end

    switch phase
        case 1
            q_dot_left  = left_ActionManager.computeICAT(bimanualSystem.time);
            q_dot_right = right_ActionManager.computeICAT(bimanualSystem.time);
    end

    bimanualSystem.step([q_dot_left; q_dot_right]);

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s\n', bimanualSystem.time);
    end
    SlowdownToRealtime(dt);

    if phase == 1 && isnan(tGrasp)
        [angL, linL] = CartesianError(leftArm.wTg, leftArm.wTt);
        [angR, linR] = CartesianError(rightArm.wTg, rightArm.wTt);

        if norm(linL) < posTol && norm(linR) < posTol && norm(angL) < rotTol && norm(angR) < rotTol
            tGrasp = bimanualSystem.time;
            fprintf('presa: t = %.2f s\n', tGrasp);
        end
    end
end

%% Review results and release communication resources
logger.plotAll();
delete(robotUDP);
end
