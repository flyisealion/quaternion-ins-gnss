function [north, east] = offsetNE(lat, lon, refLat, refLon, refHeight)
    % Local displacements in meters. Wrap longitude across the date line.
    [M, N, ~] = thesisen.Frames.earth(sin(refLat), refHeight);
    deltaLon = lon - refLon;
    wrappedLon = atan2(sin(deltaLon), cos(deltaLon));

    north = (M + refHeight) .* (lat - refLat);
    east  = (N + refHeight) .* cos(refLat) .* wrappedLon;
end
