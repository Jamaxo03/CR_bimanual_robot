function BimanualMain_Es2()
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

% normal
% endTime = 10;
% minAltitude = 0.15;
% objectPosition = [0.5; 0; 0.59];
% objectOrientation = RPYToRotationMatrix(0, 0 , 0);
% wTog = [RPYToRotationMatrix(0, 0, 0) [0.65; -0.35; 0.28]; 0 0 0 1];

% stress
endTime = 15;
minAltitude = 0.15;
objectPosition = [0.5; 0; 0.59];
objectOrientation = RPYToRotationMatrix(0, 0, 0);
wTog = [RPYToRotationMatrix(-105*pi/180, 0, 0) [0.65; -0.3; 0.35]; 0 0 0 1];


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

toolGoalObjectPosition_left = objectPosition - objectOrientation * [lenght_object/2; 0; 0];
toolGoalObjectPosition_right = objectPosition + objectOrientation * [lenght_object/2; 0; 0];

leftArm.setGoal(objectPosition, objectOrientation, toolGoalObjectPosition_left, objectOrientation * leftArm.wTt(1:3,1:3) * RPYToRotationMatrix(0, 30*pi/180, 0));
rightArm.setGoal(objectPosition, objectOrientation, toolGoalObjectPosition_right, objectOrientation * rightArm.wTt(1:3,1:3) * RPYToRotationMatrix(0, 30*pi/180, 0));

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
robotStopTask = TaskStop(leftArm, rightArm, "left", "right", "robot stop task");

moveToTasks = {leftJointLimit, rightJointLimit, leftMinAltitude, rightMinAltitude, leftManipulabilityTask, rightManipulabilityTask, leftToolTask, rightToolTask};

bimanualRigidConstraint = TaskBimanualRigidConstraint(leftArm, rightArm, "left", "right", "bimanual rigid constraint task");

moveObjectTasks = {bimanualRigidConstraint, leftJointLimit, rightJointLimit,leftMinAltitude, rightMinAltitude,leftManipulabilityTask, rightManipulabilityTask,leftToolTask, rightToolTask};

stopTasks = {leftMinAltitude, rightMinAltitude, robotStopTask};

unifiedList = {bimanualRigidConstraint, leftJointLimit, rightJointLimit, leftMinAltitude, rightMinAltitude, leftManipulabilityTask, rightManipulabilityTask, robotStopTask, leftToolTask, rightToolTask};

actionManager = ActionManager(bimanualSystem);
actionManager.setUnifiedList(unifiedList, 2);
actionManager.addAction("move to", moveToTasks);
actionManager.addAction("move object", moveObjectTasks);
actionManager.addAction("stop robot", stopTasks);
actionManager.setCurrentAction("move to", bimanualSystem.time);

%% Initialize communication and logging
robotUDP = UDPInterface(realRobot);
logger = SimulationLogger(bimanualSystem, unifiedList);
posTol = 0.005;  
rotTol = 0.02;
phase = 1;
tGrasp = NaN;
tStop  = NaN;
N = bimanualSystem.maxSteps;
sig.t    = zeros(1,N);
sig.vDes = NaN(6,N);
sig.vL   = NaN(6,N);
sig.vR   = NaN(6,N);
sig.wTeL = zeros(4,4,N);
sig.wTeR = zeros(4,4,N);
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

    % Update the active tasks and solve their strict-priority hierarchy.
    q_dot = actionManager.computeICAT(bimanualSystem.time);

    if phase >= 2
        sig.vL(:,step) =  bimanualRigidConstraint.J(:,1:7)  * q_dot(1:7);
        sig.vR(:,step) = -bimanualRigidConstraint.J(:,8:14) * q_dot(8:14);
        if phase == 2
            w_r_to = leftArm.wTt(1:3,1:3) * left_tTo(1:3,4);
            S_to = [eye(3) zeros(3); -skew(w_r_to) eye(3)];
            sig.vDes(:,step) = S_to * leftToolTask.xdotbar;
        else
            sig.vDes(:,step) = zeros(6,1);   % after the stop
        end
    end

    % Integrate both arms and refresh their transforms and Jacobians.
    bimanualSystem.step(q_dot);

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
            bimanualRigidConstraint.computeTransform();
            left_tTo  = bimanualRigidConstraint.left_tTo;
            right_tTo = bimanualRigidConstraint.right_tTo;
            left_wTtg  = wTog / left_tTo;
            right_wTtg = wTog / right_tTo;
            leftArm.setGoal(objectPosition, objectOrientation, left_wTtg(1:3,4), left_wTtg(1:3,1:3));
            rightArm.setGoal(objectPosition, objectOrientation, right_wTtg(1:3,4), right_wTtg(1:3,1:3));

            actionManager.setCurrentAction("move object", bimanualSystem.time);
            fprintf('presa: t = %.2f s\n', bimanualSystem.time);
            tGrasp = bimanualSystem.time;
            phase = 2;
        end

    elseif phase == 2
        
        leftArm.wTo  = leftArm.wTt  * left_tTo;
        rightArm.wTo = rightArm.wTt * right_tTo;
        [angO, linO] = CartesianError(wTog, leftArm.wTo);

        if norm(linO) < posTol && norm(angO) < rotTol
            actionManager.setCurrentAction("stop robot", bimanualSystem.time);
            fprintf('stop: t = %.2f s\n', bimanualSystem.time);
            tStop = bimanualSystem.time;
            phase = 3;
        end
    end

end

%% Review results and release communication resources
A = leftArm.wTo;
fprintf('x = %.2f s\n', A(1,4));
fprintf('y = %.2f s\n', A(2,4));
fprintf('z = %.2f s\n', A(3,4));
fprintf('stop = %s \n', string(phase));
logger.plotAll();
logger.plotActivations([1 2 4 6 8 9], [1 3 5 7 8 10], tGrasp, tStop);
PlotRigidGrasp(sig, tGrasp, tStop);
delete(robotUDP);
end
