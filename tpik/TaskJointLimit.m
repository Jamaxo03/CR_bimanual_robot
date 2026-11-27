classdef TaskJointLimit < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        robot                     % PandaArm whose tool pose and Jacobian define this task.
        armID = ""                % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
        JointLimit = [-166, 166;
                      -101, 101;
                      -166, 166;
                      -176, -4 ;
                      -166, 166;
                       -1 , 215;
                      -166, 166;]*pi/180
        delta = 10*pi/180
        maxVelocity = [150; 150; 150; 150; 180; 180; 180]*pi/180 
    end

    methods
        function obj = TaskJointLimit(robot, armID, taskName)
            %TASKTOOL Construct a tool task for one side of the bimanual system.
            %
            % Inputs:
            %   robot    - PandaArm controlled by this task.
            %   armID    - String scalar equal to "left" or "right"; determines whether robot.wJt occupies columns 1:7 or 8:14 of obj.J.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(robot, 'PandaArm')
                error('TaskTool:InvalidRobot', 'robot must be a PandaArm handle.');
            end
            armID = string(armID);
            if ~isscalar(armID) || ~any(armID == ["left", "right"])
                error('TaskTool:InvalidArmID', 'armID must be either "left" or "right".');
            end
            obj.robot = robot;
            obj.armID = armID;
            obj.taskName = string(taskName);
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute a bounded Cartesian feedback velocity.
            %
            % Output:
            %   None. Updates obj.xdotbar in [angular; linear] order, expressed in the world frame.
            % CartesianError returns geometric errors. The feedback gain converts them into velocity references before angular and linear parts are bounded independently.
            obj.xdotbar = zeros(7,1);
            for i = 1:length(obj.robot.q) 
                obj.xdotbar(i) = Saturate(obj.feedbackGain * ((obj.JointLimit(i,1)+obj.JointLimit(i,2))/2 - obj.robot.q(i)), obj.maxVelocity(i)); 
            end

        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].
            if obj.armID == "left"
                obj.J = [eye(7) zeros(7,7)];
            else
                obj.J = [zeros(7,7) eye(7)];
            end
        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.
            
            A = eye(7);
            for i = 1:length(obj.robot.q)

                left = DecreasingBellShapedFunction(obj.JointLimit(i,1), obj.JointLimit(i,1) + obj.delta, 0, 1, obj.robot.q(i));
                right = IncreasingBellShapedFunction(obj.JointLimit(i,2) - obj.delta, obj.JointLimit(i,2), 0, 1, obj.robot.q(i));
                A(i,i) = left + right;
            end
            obj.A = A;
        end
    end
end
