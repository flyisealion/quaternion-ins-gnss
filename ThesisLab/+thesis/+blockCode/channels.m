function [f, gyro] = channels(imu)
    % Skip the time step. The body axes point forward, right and down.
    % 先頭の時間刻みを除く。機体軸は前・右・下向き。
    f    = imu(2:4);
    gyro = imu(5:7);
end
