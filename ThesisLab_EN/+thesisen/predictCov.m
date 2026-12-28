function [Pp, F, Q] = predictCov(x, P, imu, par)
    % Return F and Q as well so the continuous model can be checked separately.
    [F, Q] = errorDynamics(x, imu, par);
    [Phi, Qd] = discretizeModel(F, Q, imu);
    Pp = covariance(P, Phi, Qd);
end

function [F, Q] = errorDynamics(x, imu, par)
    % (3.5.29-50). A row is the affected error, a column is its cause.
    % Errors are true minus nominal. Position rotations are scaled by radius a.
    a = 6378137;
    v = x(1:3);
    h = x(8);

    E = thesisen.Frames.matrix(x(4:7));
    B = thesisen.Frames.matrix(x(9:12));
    z = E(3,:);
    [~, wi, W, ~] = thesisen.Frames.rates(z, h);
    wt = W * v;
    V = thesisen.Frames.skew(v);

    % Index groups in F, Q and P use the same 16 error coordinates.
    vel   = 1:3;
    pos   = 4:6;
    alt   = 7;
    att   = 8:10;
    gyro  = 11:13;
    accel = 14:16;

    linearizeAsPaper = par(10) ~= 0;
    estimateGyro  = par(3)  ~= 0;
    estimateAccel = par(11) ~= 0;
    forceNav = B * (imu(2:4) - x(16:18));

    F = zeros(16);
    F(vel, att) = -thesisen.Frames.skew(forceNav);
    F(alt, 3)   = -1;
    F(att, att) = -thesisen.Frames.skew(wi + wt);

    % Only the derivatives use the spherical approximation. Keep wt above.
    radius = a + h;
    if linearizeAsPaper
        rateGradient = [
             0,  1,  0
            -1,  0,  0
             0,  0,  0
        ] / radius;
    else
        rateGradient = W;
    end

    F(vel, vel) = -thesisen.Frames.skew(2 * wi + wt) + V * rateGradient;
    F(pos, vel) = a * E * rateGradient;
    F(att, vel) = -rateGradient;

    if linearizeAsPaper
        % (3.5.30-50). D is the passive direction cosine matrix.
        D = E';
        omega = 7.292115e-5;
        [~, N, ~] = thesisen.Frames.earth(-z(3), h);
        Ws = rateGradient;

        dI = omega * [D(:,2), -D(:,1), zeros(3,1)] / a;
        firstColumn  =  D(:,1) * D(3,3) + D(:,3) * D(3,1);
        secondColumn = -D(:,2) * D(3,3) - D(:,3) * D(3,2);
        M = [firstColumn, secondColumn, zeros(3,1)];

        rotationGradient = 2 * V * dI;
        centrifugalGradient = omega^2 * (N + h) / a * M;
        radialTerm = omega^2 * D(:,1:2) * D(3,1:2)';

        F(vel, pos) = rotationGradient + centrifugalGradient;
        F(vel, alt) = -V * Ws * v / radius - radialTerm;
        F(pos, alt) = -a * E * Ws * v / radius;
        F(att, pos) = -dI;
        F(att, alt) = Ws * v / radius;
    else
        % Perturb the three ECEF rotation coordinates, then height in meters.
        dz = [
             E(2,:)
            -E(1,:)
             zeros(1,3)
        ];
        for k = 1:4
            if k <= 3
                dr = dz(k,:) * 1e-6;
                dh = 0;
                span = 2e-6 * a;
            else
                dr = zeros(1,3);
                dh = 0.5;
                span = 2 * dh;
            end

            [~, wiPlus,  WPlus,  gPlus]  = thesisen.Frames.rates(z + dr, h + dh);
            [~, wiMinus, WMinus, gMinus] = thesisen.Frames.rates(z - dr, h - dh);

            earthSlope     = (wiPlus - wiMinus) / span;
            transportSlope = ((WPlus - WMinus) * v) / span;
            gravitySlope   = (gPlus - gMinus) / span;

            column = 3 + k;
            F(vel, column) = V * (2 * earthSlope + transportSlope) + [0; 0; gravitySlope];
            F(pos, column) = a * E * transportSlope;
            F(att, column) = -earthSlope - transportSlope;
        end
    end

    % (3.6.16). Disabled biases have no coupling or driving noise.
    if estimateGyro
        F(att, gyro)  = -B;
        F(gyro, gyro) = -par(4) * eye(3);
    end
    if estimateAccel
        F(vel, accel)   = -B;
        F(accel, accel) = -par(12) * eye(3);
    end

    % Continuous noise intensities. Position and height have no direct drive.
    intensity = zeros(1,16);
    intensity(vel)   = par(1)^2;
    intensity(att)   = par(2)^2;
    intensity(gyro)  = par(3)  * par(5)^2;
    intensity(accel) = par(11) * par(13)^2;

    Q = diag(intensity);
end

function [Phi, Qd] = discretizeModel(F, Q, imu)
    % (2.5.4-5). Second-order transition with midpoint noise mapping.
    dt = imu(1);
    D = dt * F;
    Phi = eye(16) + D + 0.5 * D * D;

    L = eye(16) + 0.5 * D;
    Qd = dt * (L * Q * L');
end

function Pp = covariance(P, Phi, Qd)
    % (2.4.13). Remove roundoff asymmetry before the measurement update.
    propagated = Phi * P * Phi';
    prior = propagated + Qd;
    Pp = (prior + prior') / 2;
end
