function xp = propagate(x, imu, par)
    % Propagate the 18 nominal states using midpoint rates.
    % 区間中点の角速度を使って、公称状態の18成分を伝播する。
    [vMid, qbMid, wi, wt, g, gyro, f] = midpoint(x, imu, par);

    vp     = velocity(x, imu, vMid, qbMid, wi, wt, g, f);
    qeNext = position(x, imu, wt);
    hp     = height(x, imu, vMid);
    qbNext = attitude(x, imu, wi, wt, gyro);

    xp = assemble(x, imu, vp, qeNext, hp, qbNext, par);
end

function [vMid, qbMid, wi, wt, g, gyro, f] = midpoint(x, imu, par)
    % (3.3.19-35), (C.4.1). Use the same midpoint for force, rates and gravity.
    % 式 (3.3.19-35)、(C.4.1)。比力、角速度、重力を同じ時刻で評価する。
    dt = imu(1);
    halfStep = 0.5 * dt;

    v  = x(1:3);
    qe = x(4:7);
    h  = x(8);
    qb = x(9:12);

    % Decay the estimated biases to the time of the IMU sample.
    % IMU の測定時刻まで、推定したバイアスを半刻み分だけ減衰させる。
    gyroBeta  = par(4);
    accelBeta = par(12);
    gyroBiasMid  = exp(-gyroBeta  * dt / 2) * x(13:15);
    accelBiasMid = exp(-accelBeta * dt / 2) * x(16:18);

    f    = imu(2:4) - accelBiasMid;
    gyro = imu(5:7) - gyroBiasMid;

    % Start-of-step values predict the velocity and orientation at the midpoint.
    % 区間の始点での値から中点の速度と回転を予測する。
    E = thesis.Frames.matrix(qe);
    [~, earthRate, W, gravity] = thesis.Frames.rates(E(3,:), h);
    transportRate = W * v;
    forceNav = thesis.Frames.matrix(qb) * f;
    rotationTerm = cross(2 * earthRate + transportRate, v);
    acc = forceNav + [0; 0; gravity] - rotationTerm;

    vMid  = v + halfStep * acc;
    hMid  = h - halfStep * v(3);
    qeMid = thesis.Frames.mul(qe, thesis.Frames.rot(halfStep * transportRate));
    qbMid = advanceBody(qb, earthRate + transportRate, gyro, halfStep);

    % Only the rates evaluated here feed the full-step integration.
    % 1刻み分の積分には、ここで計算し直した中点の角速度を渡す。
    EMid = thesis.Frames.matrix(qeMid);
    [~, wi, WMid, g] = thesis.Frames.rates(EMid(3,:), hMid);
    wt = WMid * vMid;
end

function vp = velocity(x, imu, vMid, qbMid, wi, wt, g, f)
    % (3.3.18). Gravity is positive along the down axis in this frame.
    % 式 (3.3.18)。航法座標系では重力の向きである下向きが正。
    dt = imu(1);
    forceNav = thesis.Frames.matrix(qbMid) * f;
    gravityNav = [0; 0; g];
    rotationTerm = cross(2 * wi + wt, vMid);

    acc = forceNav + gravityNav - rotationTerm;
    vp = x(1:3) + dt * acc;
end

function qeNext = position(x, imu, wt)
    % (3.3.38). The transport rotation acts on the right of q_en.
    % 式 (3.3.38)。航法座標系の移動による回転を位置四元数の右から掛ける。
    transportRotation = thesis.Frames.rot(imu(1) * wt);
    q = thesis.Frames.mul(x(4:7), transportRotation);
    qeNext = q / norm(q);
end

function hp = height(x, imu, vMid)
    % (3.3.39). Positive down velocity decreases height.
    % 式 (3.3.39)。下向き速度が正のとき、高度は下がる。
    hp = x(8) - imu(1) * vMid(3);
end

function qbNext = attitude(x, imu, wi, wt, gyro)
    % (3.3.43). Remove navigation rotation on the left, apply gyro on the right.
    % 式 (3.3.43)。左から航法系の回転を除き、右から機体の回転を加える。
    navRate = wi + wt;
    q = advanceBody(x(9:12), navRate, gyro, imu(1));
    qbNext = q / norm(q);
end

function xp = assemble(x, imu, vp, qeNext, hp, qbNext, par)
    % (3.6.7). At initialization the first fix has already set the state.
    % 式 (3.6.7)。初回は最初の GPS 観測で初期状態が既に決まっている。
    dt = imu(1);
    if dt == 0
        xp = x;
        return
    end

    gyroBias  = exp(-par(4)  * dt) * x(13:15);
    accelBias = exp(-par(12) * dt) * x(16:18);

    % Keep the same order as data.x0. The two quaternions each occupy four slots.
    % data.x0 と同じ順序で格納する。位置と姿勢の四元数はそれぞれ4成分。
    xp = [
        vp
        qeNext
        hp
        qbNext
        gyroBias
        accelBias
    ];
end

function q = advanceBody(q0, navRate, bodyRate, dt)
    navRotation  = thesis.Frames.rot(-dt * navRate);
    bodyRotation = thesis.Frames.rot(dt * bodyRate);

    bodyAdvanced = thesis.Frames.mul(q0, bodyRotation);
    q = thesis.Frames.mul(navRotation, bodyAdvanced);
end
