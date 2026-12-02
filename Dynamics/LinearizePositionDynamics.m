function [A,B] = LinearizePositionDynamics()

    A = [zeros(3), eye(3);
         zeros(3), zeros(3)];

    B = [zeros(3);
         eye(3)];

end
