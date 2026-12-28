function [first, full] = tracks(truth, ins, fused, gps, t, ref)
    truthXY = pair(truth, ref);
    insXY   = pair(ins, ref);
    fusedXY = pair(fused, ref);

    % Leave a gap between fixes so the graph never plots a missing fix at zero.
    % GPS 欠測時に原点を描画しないよう、値を NaN にする。
    gpsXY = [NaN; NaN];
    if gps(1) > 0
        gpsXY = pair(gps(2:4), ref);
    end

    first = [insXY; truthXY; fusedXY];
    full  = [gpsXY; truthXY; fusedXY];

    turnPeriod = ref(4);
    if t > turnPeriod
        first(:) = NaN;
    end
end


function xy = pair(y, ref)
    % XY Graph expects east first, north second.
    % XY Graph は東、北の順で表示する。
    [north, east] = thesis.offsetNE(y(1), y(2), ref(1), ref(2), ref(3));
    xy = [east; north];
end
