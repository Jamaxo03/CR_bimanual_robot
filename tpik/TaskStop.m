classdef TaskStop < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        leftArm                     
        rightArm 
        armIDleft = ""                
        armIDright= ""                 
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
    end

    methods
        function obj = TaskStop(leftArm,rightArm, armIDleft, armIDright, taskName)
            %TASKTOOL Construct a tool task for one side of the bimanual system.
            %
            % Inputs:
            %   armID    - String scalar equal to "left" or "right"; determines whether robot.wJt occupies columns 1:7 or 8:14 of obj.J.
            %   taskName - Descriptive string used in plots and diagnostics.
            if ~isa(leftArm, 'PandaArm') || ~isa(rightArm, 'PandaArm')
                error('TaskTool:InvalidRobot', 'robot must be a PandaArm handle.');
            end

            armIDleft = string(armIDleft);
            armIDright = string(armIDright);
            if ~isscalar(armIDleft) || ~any(armIDleft == ["left", "right"]) || ~isscalar(armIDright) || ~any(armIDright == ["left", "right"])
                error('TaskTool:InvalidArmID', 'armID must be either "left" or "right".');
            end

            obj.leftArm = leftArm;
            obj.rightArm = rightArm;
            obj.armIDleft = armIDleft;
            obj.armIDright= armIDright;
            obj.taskName = string(taskName);
            obj.isBinary = true;
        end

        function updateReference(obj)

            obj.xdotbar = zeros(14,1);

        end

        function updateJacobian(obj)

            obj.J = eye(14);

        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.
            obj.A = eye(14);
        end
    end
end
