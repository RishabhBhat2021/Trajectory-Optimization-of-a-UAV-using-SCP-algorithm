% Obstacle shape and position 
classdef Ellipsoid
    properties
        H % Ellipsoid shape matrix
        c % Ellipsoid center
       
    end
    methods
        function obj = Ellipsoid(H, c)
            if size(H,2)~=length(c)
                error("ERROR: matrix size mismatch.")
            end
            obj.H = H;
            obj.c = c;
        end
    end
end
