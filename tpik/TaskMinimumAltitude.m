classdef TaskMinimumAltitude < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        robot                     % PandaArm whose tool pose and Jacobian define this task.
        armID = ""                % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxLinearVelocity = 0.5    % Maximum absolute linear-velocity component [m/s].
        minAltitude = 0
        deltaAltitude = 0
        h = 0
    end

    methods
        function obj = TaskMinimumAltitude(robot, armID, taskName, minAltitude, deltaAltitude)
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
            obj.minAltitude = minAltitude;
            obj.deltaAltitude = deltaAltitude;
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute a bounded Cartesian feedback velocity.
            %
            % Output:
            %   None. Updates obj.xdotbar in [angular; linear] order, expressed in the world frame.
            % CartesianError returns geometric errors. The feedback gain converts them into velocity references before angular and linear parts are bounded independently.
            
            obj.h = obj.robot.wTe(3,4);
            obj.xdotbar = Saturate(obj.feedbackGain*(obj.minAltitude + obj.deltaAltitude - obj.h), obj.maxLinearVelocity);
     
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].
            if obj.armID == "left"
                obj.J = [obj.robot.wJt zeros(6,7)];
            else
                obj.J = [zeros(6,7) obj.robot.wJt];
            end

            w_r_et = obj.robot.wTe(1:3,1:3) * obj.robot.eTt(1:3,4);

            S_te = [eye(3), zeros(3);
                    -skew(w_r_et), eye(3)];
            J_e = S_te \ obj.J  ;
            obj.J = J_e(6,:); 
        end

        function updateActivation(obj)
            
            obj.A = DecreasingBellShapedFunction(obj.minAltitude, obj.minAltitude+obj.deltaAltitude, 0, 1, obj.h);
        end
    end
end