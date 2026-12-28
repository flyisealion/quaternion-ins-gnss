function [f, gyro] = channels(imu)
    % Skip the time step. The body axes point forward, right and down.
    f    = imu(2:4);
    gyro = imu(5:7);
end
