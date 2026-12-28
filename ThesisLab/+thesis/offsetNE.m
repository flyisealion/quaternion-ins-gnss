function [north, east] = offsetNE(lat, lon, refLat, refLon, refHeight)
    % Local displacements in meters. Wrap longitude across the date line.
    % 基準点からの変位 [m] を求める。日付変更線をまたぐ経度差を折り返す。
    [M, N, ~] = thesis.Frames.earth(sin(refLat), refHeight);
    deltaLon = lon - refLon;
    wrappedLon = atan2(sin(deltaLon), cos(deltaLon));

    north = (M + refHeight) .* (lat - refLat);
    east  = (N + refHeight) .* cos(refLat) .* wrappedLon;
end
