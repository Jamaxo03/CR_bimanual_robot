classdef TaskObjectVelocity < Task

    properties
        robot
        armID = ""
        tTo = eye(4)               % oggetto rispetto al tool, fissato alla presa
        velocityRef = zeros(6,1)   % assegnata dal main
        Jo = zeros(6,7)            % Jacobiano nell'origine dell'oggetto
    end

    methods

        function obj = TaskObjectVelocity(robot, armID, taskName)
            obj.robot = robot;
            obj.armID = string(armID);
            obj.taskName = string(taskName);
            obj.isBinary = true;
            obj.xdotbar = zeros(6,1);   % NUOVA
            obj.A = zeros(6);           % NUOVA
        end

        function updateReference(obj)
            obj.xdotbar = obj.velocityRef;
        end
        
        function updateJacobian(obj)
            
            w_r_to = obj.robot.wTt(1:3,1:3) * obj.tTo(1:3,4);
            obj.Jo = [    eye(3)     zeros(3); 
                      -skew(w_r_to)    eye(3)] * obj.robot.wJt;

            if obj.armID == "left"
                obj.J = [obj.Jo zeros(6,7)];
            else
                obj.J = [zeros(6,7) obj.Jo];
            end

        end

        function updateActivation(obj)
            obj.A = eye(6);
        end

    end
end