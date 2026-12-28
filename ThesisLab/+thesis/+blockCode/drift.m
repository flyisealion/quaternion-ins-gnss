function b = drift(old, eta, u, par)
    % (4.1.2-3). Exact decay over one IMU interval, then add the noise increment.
    % 式 (4.1.2-3)。IMU の1区間だけ厳密に減衰させてから、駆動雑音を加える。
    dt = u(1);
    accelBeta = par(12);
    gyroBeta  = par(14);

    accelMemory = exp(-accelBeta * dt) * old(1:3);
    gyroMemory  = exp(-gyroBeta  * dt) * old(4:6);
    b = [accelMemory; gyroMemory] + eta;
end
