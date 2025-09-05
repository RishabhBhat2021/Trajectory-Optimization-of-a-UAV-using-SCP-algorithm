% Obstacle shape and position 
classdef Ellipsoid_cylinder
    properties
        H % Ellipsoid shape matrix
        c % Ellipsoid center
        h % Cylinder height
       
    end
    methods
        function obj = Ellipsoid_cylinder(H, c,h)
            if size(H,2)~=length(c)
                error("ERROR: matrix size mismatch.")
            end
            obj.H = H;
            obj.c = c;
            obj.h = h;
        end
    end
end
