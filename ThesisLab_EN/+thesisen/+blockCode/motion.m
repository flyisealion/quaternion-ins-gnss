function [north, east, down, roll, pitch, heading] = motion(truth, fused)
    % The first trace is truth. The second is the fused estimate.
    north = [truth(4); fused(4)];
    east  = [truth(5); fused(5)];
    down  = [truth(6); fused(6)];

    % Convert angles only for the scopes. The model logs radians.
    roll    = rad2deg([truth(7); fused(7)]);
    pitch   = rad2deg([truth(8); fused(8)]);
    heading = rad2deg([truth(9); fused(9)]);
end
