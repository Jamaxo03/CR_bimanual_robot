classdef TaskBimanualRigidConstraint < Task
    %TASKTOOL Six-dimensional Cartesian pose task for one Panda tool.
    %
    % The task is bound to one PandaArm when it is constructed. The arm identifier is retained only to embed the local [6x7] Jacobian in the correct half of the bimanual [6x14] Jacobian.

    properties
        leftArm                     % PandaArm whose tool pose and Jacobian define this task.
        rightArm 
        armIDleft = ""                % "left" or "right"; selects the Jacobian columns in the bimanual control vector.
        armIDright= "" 
        feedbackGain = 1           % Proportional gain converting Cartesian error into a velocity reference [1/s].
        maxAngularVelocity = 0.3   % Maximum absolute angular-velocity component [rad/s].
        maxLinearVelocity = 0.3    % Maximum absolute linear-velocity component [m/s].
        left_tTo = eye(4)
        right_tTo = eye(4)
    end

    methods
        function obj = TaskBimanualRigidConstraint(leftArm,rightArm, armIDleft, armIDright, taskName)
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

        function computeTransform(obj)
            obj.left_tTo = obj.leftArm.wTt \ obj.leftArm.wTo; 
            obj.right_tTo = obj.rightArm.wTt \ obj.rightArm.wTo;
        end

        function updateReference(obj)
            %UPDATEREFERENCE Compute a bounded Cartesian feedback velocity.
            %
            % Output:
            %   None. Updates obj.xdotbar in [angular; linear] order, expressed in the world frame.
            % CartesianError returns geometric errors. The feedback gain converts them into velocity references before angular and linear parts are bounded independently.
            
      
            obj.xdotbar = zeros(6,1);
        end

        function updateJacobian(obj)
            %UPDATEJACOBIAN Embed the selected arm Jacobian in the fourteen-dimensional control space.
            %
            % Output:
            %   None. Updates obj.J with columns ordered as [left arm; right arm].
            left_w_r_to = obj.leftArm.wTt(1:3,1:3) * obj.left_tTo(1:3,4);
            right_w_r_to = obj.rightArm.wTt(1:3,1:3) * obj.right_tTo(1:3,4);

            left_S_to = [eye(3)                     , zeros(3);
                         -skew(left_w_r_to) , eye(3)];
            right_S_to = [eye(3)                     , zeros(3);
                          -skew(right_w_r_to), eye(3)];
            left_J_o = left_S_to * obj.leftArm.wJt;
            right_J_o = right_S_to * obj.rightArm.wJt;

            obj.J(:,1:7) = left_J_o; 
            obj.J(:,8:14) = -right_J_o;

        end

        function updateActivation(obj)
            %UPDATEACTIVATION Keep all six Cartesian components fully active.
            obj.A = eye(6);
        end
    end
end
