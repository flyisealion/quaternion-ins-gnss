function [err, h] = compare(truth, ins, fused, gps)
    % Use instantaneous truth as the reference for horizontal error.
    % 水平誤差の基準はその時刻の真値。
    err = [
        distance(ins, truth)
        distance(fused, truth)
    ];

    gpsHeight = NaN;
    if gps(1) > 0
        gpsHeight = gps(4);
    end
    h = [gpsHeight; truth(3); fused(3)];
end


function d = distance(y, truth)
    [north, east] = thesis.offsetNE(y(1), y(2), truth(1), truth(2), truth(3));
    d = hypot(north, east);
end
