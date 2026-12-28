function imu = mix(u, w, b)
    % Preserve the time step. Only the six sensor channels carry noise and bias.
    % 時間刻みは変えず、比力と角速度の6軸だけに白色雑音とバイアスを加える。
    dt = u(1);
    ideal = u(2:7);
    measured = ideal + w + b;
    imu = [dt; measured];
end
