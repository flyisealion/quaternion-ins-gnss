function imu = mix(u, w, b)
    % Preserve the time step. Only the six sensor channels carry noise and bias.
    dt = u(1);
    ideal = u(2:7);
    measured = ideal + w + b;
    imu = [dt; measured];
end
