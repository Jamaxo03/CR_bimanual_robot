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
realRobot = false;

minAltitude = 0.15;
endTime = 10;
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);
wTog = [RPYToRotationMatrix(0, 0, 0) [0.75; 0.40; 0.48]; 0 0 0 1];

% THE ORIGINAL PARAMETERS
% minAltitude = 0.15;
% endTime = 10;
% objectPosition = [0.5; 0; 0.59];
% objectOrientation = RPYToRotationMatrix(0, 0, 0);
% wTog = [RPYToRotationMatrix(0, 0, 0) [0.60; 0.40; 0.48]; 0 0 0 1];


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

% TODO: derive distinct left and right tool goals from the object pose and the desired grasp transforms.
lenght_object = 0.12;

toolGoalObjectPosition_left = objectPosition - [lenght_object/2; 0; 0];
toolGoalObjectPosition_right = objectPosition + [lenght_object/2; 0; 0];

leftArm.setGoal(objectPosition, objectOrientation, toolGoalObjectPosition_left, leftArm.wTt(1:3,1:3) * RPYToRotationMatrix(0, 30*pi/180, 0));
rightArm.setGoal(objectPosition, objectOrientation, toolGoalObjectPosition_right, rightArm.wTt(1:3,1:3) * RPYToRotationMatrix(0, 30*pi/180, 0));

% The cooperative-motion object goal is stored now for tasks introduced in the following exercise phases.
leftArm.setObjectGoal(wTog);
rightArm.setObjectGoal(wTog);

%% Define named actions as strict-priority task stacks
% PARAMETERS
minimumManipulability = 0.02;
manipulabilityActivationThreshold = 0.05;
deltaAltitude = 0.03;

leftJointLimit = TaskJointLimit(leftArm, "left", "left joint");
rightJointLimit = TaskJointLimit(rightArm, "right", "right joint");
leftMinAltitude = TaskMinimumAltitude(leftArm, "left", "left altitude", minAltitude, deltaAltitude);
rightMinAltitude = TaskMinimumAltitude(rightArm, "right", "right altitude", minAltitude, deltaAltitude);
leftManipulabilityTask = TaskManipulability(leftArm, "left", "left manipulability", minimumManipulability, manipulabilityActivationThreshold);
rightManipulabilityTask = TaskManipulability(rightArm, "right", "right manipulability", minimumManipulability, manipulabilityActivationThreshold);
leftToolTask = TaskTool(leftArm, "left", "left tool");
rightToolTask = TaskTool(rightArm, "right", "right tool");
leftObjectVelocityTask = TaskObjectVelocity(leftArm, "left", "left object velocity");
leftCoopTask = TaskObjectVelocity(leftArm, "left", "left cooperative velocity");
rightObjectVelocityTask = TaskObjectVelocity(rightArm, "right", "right object velocity");
rightCoopTask = TaskObjectVelocity(rightArm, "right", "right cooperative velocity");
leftStopTask = TaskStop(leftArm,rightArm, "left","right", "left stop");
rightStopTask = TaskStop(leftArm,rightArm, "left","right", "right stop");

for task = {leftObjectVelocityTask, rightObjectVelocityTask, leftCoopTask, rightCoopTask}
    task{1}.lambda = 1e-8;
    task{1}.threshold = 1e-4;
end

left_Safety = {leftJointLimit,leftMinAltitude,leftManipulabilityTask};
right_Safety = {rightJointLimit,rightMinAltitude,rightManipulabilityTask};

leftTasks  = [left_Safety, {leftObjectVelocityTask, leftToolTask, leftStopTask}];
rightTasks  = [right_Safety, {rightObjectVelocityTask, rightToolTask, rightStopTask} ];

left_ActionManager = ArmActionManager(leftArm, "left");
left_ActionManager.setUnifiedList(leftTasks, 1);
left_ActionManager.addAction("move to", [left_Safety,{leftToolTask}]);
left_ActionManager.setCurrentAction("move to", bimanualSystem.time);

right_ActionManager = ArmActionManager(rightArm, "right");
right_ActionManager.setUnifiedList(rightTasks, 1);
right_ActionManager.addAction("move to", [right_Safety,{rightToolTask}]);
right_ActionManager.setCurrentAction("move to", bimanualSystem.time);

left_ActionManager.addAction("move Object", [left_Safety,{leftObjectVelocityTask}]);
left_TPIK2 = ArmActionManager(leftArm, "left");
left_TPIK2.setUnifiedList([{leftCoopTask}, left_Safety], 1);
left_TPIK2.addAction("move Object coop left", [{leftCoopTask}, left_Safety]);

right_ActionManager.addAction("move Object", [right_Safety,{rightObjectVelocityTask}]);
right_TPIK2 = ArmActionManager(rightArm, "right");
right_TPIK2.setUnifiedList([{rightCoopTask}, right_Safety], 1);
right_TPIK2.addAction("move Object coop right", [{rightCoopTask}, right_Safety]);

left_ActionManager.addAction("stop left", {leftMinAltitude,leftStopTask});
right_ActionManager.addAction("stop right", {rightMinAltitude,rightStopTask});


%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, [leftTasks, {leftCoopTask}, rightTasks, {rightCoopTask}]);
posTol = 0.01;  
rotTol = 0.04;
tGrasp = NaN; 
tStop = NaN;
%flag_Stop= true; 
phase  = 1;       % 1 presa, 2 trasporto, 3 stop
N = bimanualSystem.maxSteps;
sig = struct('t', zeros(1,N), 'wTeL', zeros(4,4,N), 'wTeR', zeros(4,4,N));
for name = ["xDes", "xL", "xR", "xCoop", "actL", "actR"]
    sig.(name) = NaN(6,N);
end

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

        case 2
            t = bimanualSystem.time;
            leftArm.wTo  = leftArm.wTt  * leftObjectVelocityTask.tTo;
            rightArm.wTo = rightArm.wTt * rightObjectVelocityTask.tTo;

            % velocità desiderata dell'oggetto, uguale per i due bracci
            [angO, linO] = CartesianError(wTog, leftArm.wTo);
            xDes = [Saturate(angO, 0.5); Saturate(linO, 0.5)];
            leftObjectVelocityTask.velocityRef  = xDes;
            rightObjectVelocityTask.velocityRef = xDes;

            % TPIK1: velocità non cooperative
            qL = left_ActionManager.computeICAT(t);
            qR = right_ActionManager.computeICAT(t);
            xL = leftObjectVelocityTask.Jo  * qL;      % Jo va letto dopo computeICAT, che lo aggiorna
            xR = rightObjectVelocityTask.Jo * qR;
            HL = leftObjectVelocityTask.Jo  * pinv(leftObjectVelocityTask.Jo);
            HR = rightObjectVelocityTask.Jo * pinv(rightObjectVelocityTask.Jo);

            % coordinazione, poi TPIK2
            [leftCoopTask.velocityRef, rightCoopTask.velocityRef] = CoordinationPolicy(xDes, xL, xR, HL, HR);
            q_dot_left  = left_TPIK2.computeICAT(t);
            q_dot_right = right_TPIK2.computeICAT(t);

            sig.xDes(:,step)  = xDes;
            sig.xL(:,step)    = xL;
            sig.xR(:,step)    = xR;
            sig.xCoop(:,step) = leftCoopTask.velocityRef;    % uguale a quella del destro
            sig.actL(:,step)  = leftCoopTask.Jo  * q_dot_left;
            sig.actR(:,step)  = rightCoopTask.Jo * q_dot_right;

        case 3
            q_dot_left  = left_ActionManager.computeICAT(bimanualSystem.time);
            q_dot_right = right_ActionManager.computeICAT(bimanualSystem.time);

    end

    bimanualSystem.step([q_dot_left; q_dot_right]);

    % Send either velocity commands to the physical robots or joint positions to PyBullet, then store the completed sample.
    robotUDP.send(bimanualSystem.time, bimanualSystem);
    logger.update(bimanualSystem.time, bimanualSystem.loopCounter);

    sig.t(step) = bimanualSystem.time;
    sig.wTeL(:,:,step) = leftArm.wTe;
    sig.wTeR(:,:,step) = rightArm.wTe;

    if mod(step, round(1/dt)) == 0
        fprintf('t = %.2f s\n', bimanualSystem.time);
    end
    SlowdownToRealtime(dt);

    if phase == 1
        [angL, linL] = CartesianError(leftArm.wTg, leftArm.wTt);
        [angR, linR] = CartesianError(rightArm.wTg, rightArm.wTt);

        if norm(linL) < posTol && norm(linR) < posTol && norm(angL) < rotTol && norm(angR) < rotTol
            fprintf('presa: t = %.2f s\n', bimanualSystem.time);

            leftObjectVelocityTask.tTo   = leftArm.wTt  \ leftArm.wTo;
            rightObjectVelocityTask.tTo  = rightArm.wTt \ rightArm.wTo;
            leftCoopTask.tTo  = leftObjectVelocityTask.tTo;
            rightCoopTask.tTo = rightObjectVelocityTask.tTo;

            left_ActionManager.setCurrentAction("move Object", bimanualSystem.time);
            right_ActionManager.setCurrentAction("move Object", bimanualSystem.time);
            left_TPIK2.setCurrentAction("move Object coop left", bimanualSystem.time);
            right_TPIK2.setCurrentAction("move Object coop right", bimanualSystem.time);
            tGrasp = bimanualSystem.time;
            phase = 2;
        end

    elseif phase == 2
        [angL, linL] = CartesianError(leftArm.wTog, leftArm.wTo);
        [angR, linR] = CartesianError(rightArm.wTog, rightArm.wTo);

        if norm(linL) < posTol && norm(linR) < posTol && norm(angL) < rotTol && norm(angR) < rotTol
            fprintf('reach goal: t = %.2f s\n',bimanualSystem.time);
            left_ActionManager.setCurrentAction("stop left", bimanualSystem.time);
            right_ActionManager.setCurrentAction("stop right", bimanualSystem.time);
            
            leftCoopTask.A  = zeros(6);   
            leftCoopTask.xdotbar  = zeros(6,1);
            rightCoopTask.A = zeros(6);   
            rightCoopTask.xdotbar = zeros(6,1);

            tStop = bimanualSystem.time;
            phase=3;
        end
        
    end
end

%% Review results and release communication resources
logger.plotAll();
logger.plotActivations(1:7, 8:14, tGrasp, tStop);
PlotCooperation(sig, tGrasp, tStop);
PlotRigidGrasp(sig, tGrasp, tStop);
delete(robotUDP);
end
