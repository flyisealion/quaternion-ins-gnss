function [north, east, down, roll, pitch, heading] = motion(truth, fused)
    % The first trace is truth. The second is the fused estimate.
    % 1本目は真値、2本目は複合航法の推定値。
    north = [truth(4); fused(4)];
    east  = [truth(5); fused(5)];
    down  = [truth(6); fused(6)];

    % Convert angles only for the scopes. The model logs radians.
    % Scope 表示だけ度に変換する。記録する角度はラジアンのまま。
    roll    = rad2deg([truth(7); fused(7)]);
    pitch   = rad2deg([truth(8); fused(8)]);
    heading = rad2deg([truth(9); fused(9)]);
end
