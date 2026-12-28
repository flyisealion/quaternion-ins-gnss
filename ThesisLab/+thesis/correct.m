function [xc, Pc, stats] = correct(x, P, fix, par)
    % Follow the same order as the seven GPS measurement update blocks.
    % GPS 観測更新の7ブロックと同じ順序で処理する。
    [dz, H8, L, R, valid] = receiver(x, fix, par);
    [r, H] = observation(dz, H8, L);

    [K, innov] = gain(P, H, R, r, valid);
    d = estimateError(K, r);

    xc = inject(x, d, valid);
    Pc = posterior(P, H, R, K, d, valid);
    stats = diagnostics(Pc, innov);
end

function [dz, H8, L, R, valid] = receiver(x, fix, par)
    % Flag 2 initializes the state. Only flag 1 supplies a new observation.
    % フラグ2は初期化専用。フラグ1のときだけ新しい観測を使う。
    valid = fix(1) == 1;
    dz = zeros(8,1);
    H8 = zeros(8,16);
    L  = zeros(6,8);
    R  = zeros(6);

    if ~valid
        return
    end

    % (3.4.1-5). Rotate GPS into the predicted wander frame.
    % 式 (3.4.1-5)。GPS 観測を予測したワンダー座標系に変換する。
    a = 6378137;
    q = x(4:7);
    h = x(8);
    E = thesis.Frames.matrix(q);
    [S, ~, ~, ~] = thesis.Frames.rates(E(3,:), h);

    alpha = atan2(S(2,1), S(1,1));
    location = thesis.Frames.location(fix(2), fix(3));
    wanderRotation = thesis.Frames.rot([0; 0; alpha]);
    qGPS = thesis.Frames.mul(location, wanderRotation);

    % Choose the nearer sign because q and -q represent the same rotation.
    % q と -q は同じ回転。差を取る前に予測値に近い符号を選ぶ。
    if qGPS' * q < 0
        qGPS = -qGPS;
    end

    % (3.5.53-56). Three velocities, four quaternion entries and height.
    % 式 (3.5.53-56)。速度3成分、位置四元数4成分、高度の順に並べる。
    velocityResidual = S' * fix(5:7) - x(1:3);
    positionResidual = qGPS - q;
    heightResidual   = fix(4) - h;
    dz = [
        velocityResidual
        positionResidual
        heightResidual
    ];

    vectorPart = q(2:4);
    G = [
        -vectorPart'
         q(1) * eye(3) - thesis.Frames.skew(vectorPart)
    ];
    H8(1:3, 1:3) = eye(3);
    H8(4:7, 4:6) = G / (2 * a);
    H8(8, 7) = 1;

    % Convert quaternion differences to north and east displacements in meters.
    % 位置四元数の差を北・東の変位 [m] に変換する。
    up = -E(:,3);
    lon = atan2(up(2), up(1));
    east = [-sin(lon); cos(lon); 0];
    north = cross(up, east);

    [M, N, ~] = thesis.Frames.earth(up(3), h);
    tangentAxes = [
        (M + h) * north'
        (N + h) * east'
    ];
    J = -tangentAxes * thesis.Frames.skew(up);

    L(1:3, 1:3) = eye(3);
    L(4:5, 4:7) = 2 * J * G';
    L(6, 8) = 1;

    % Columns of U correspond to speed, course and elevation errors in NED.
    % U の列は速さ、進行方位、仰角の誤差が NED 速度に現れる向き。
    v = S * x(1:3);
    speed = norm(v);
    course = atan2(v(2), v(1));
    elevation = atan2(-v(3), hypot(v(1), v(2)));

    cc = cos(course);
    sc = sin(course);
    ce = cos(elevation);
    se = sin(elevation);
    U = [
        ce * cc,  -sc,  -se * cc
        ce * sc,   cc,  -se * sc
            -se,    0,       -ce
    ];

    % Floors limit the effect of near-zero noise and integration roundoff.
    % 標準偏差に下限を設け、雑音がほぼゼロでも積分誤差の影響を抑える。
    angleStd = par(9);
    sig = [
        max(par(8), 1e-5)
        max(0.01, speed * ce * angleStd)
        max(0.01, speed * angleStd)
    ];
    positionStd = max([par(6), par(6), par(7)], 1e-4);

    R(1:3, 1:3) = S' * U * diag(sig.^2) * U' * S;
    R(4:6, 4:6) = diag(positionStd.^2);
end

function [r, H] = observation(dz, H8, L)
    % (3.5.54). Project both arrays onto the same six independent components.
    % 式 (3.5.54)。残差と観測行列を同じ独立な6成分に射影する。
    r = L * dz;
    H = L * H8;
end

function [K, innov] = gain(P, H, R, r, valid)
    % (3.5.57). A missing fix leaves the 16-by-6 gain and update flag at zero.
    % 式 (3.5.57)。観測がなければ16行6列のゲインと更新フラグをゼロに保つ。
    K = zeros(16,6);
    innov = zeros(14,1);

    if ~valid
        return
    end

    % V is the predicted residual covariance. Check it before solving.
    % V は予測した残差共分散。連立方程式を解く前に条件を確認する。
    V = H * P * H' + R;
    crossCovariance = P * H';

    if rcond(V) < 1e-14
        % A perfectly known direction can make V singular.
        % 不確かさがゼロの方向を含むと、V が特異になる場合がある。
        pseudoInverse = pinv(V);
        K = crossCovariance * pseudoInverse;
        nis = r' * pseudoInverse * r;
    else
        K = crossCovariance / V;
        weightedResidual = V \ r;
        nis = r' * weightedResidual;
    end

    residualStd = sqrt(max(diag(V), 0));
    innov = [
        1
        nis
        r
        residualStd
    ];
end

function d = estimateError(K, r)
    % (3.5.58). Estimate truth minus prediction. Height is d(7).
    % 式 (3.5.58)。真値から予測値を引いた量を推定する。高度補正量は d(7)。
    d = K * r;
end

function xc = inject(x, d, valid)
    % (3.5.60). Keep the prediction intact between GPS fixes.
    % 式 (3.5.60)。GPS 観測のない時刻は予測値をそのまま使う。
    xc = x;
    if ~valid
        return
    end

    % Linear corrections use different indices in the state and error vectors.
    % 公称状態と誤差状態では、高度とバイアスの添字が異なる。
    xc(1:3)   = x(1:3)   + d(1:3);
    xc(8)     = x(8)     + d(7);
    xc(13:18) = x(13:18) + d(11:16);

    % Only the position rotation is scaled by the equatorial radius.
    % 位置の回転補正量だけ赤道半径で割り、長さを角度に戻す。
    a = 6378137;
    positionRotation = thesis.Frames.rot(d(4:6) / a);
    attitudeRotation = thesis.Frames.rot(d(8:10));

    qe = thesis.Frames.mul(positionRotation, x(4:7));
    qb = thesis.Frames.mul(attitudeRotation, x(9:12));
    xc(4:7)  = qe / norm(qe);
    xc(9:12) = qb / norm(qb);
end

function Pc = posterior(P, H, R, K, d, valid)
    % (3.5.61). A missing observation leaves P unchanged.
    % 式 (3.5.61)。観測がなければ予測共分散をそのまま返す。
    Pc = P;
    if ~valid
        return
    end

    % Joseph form (2.4.22). Inspect the two uncertainty contributions separately.
    % 式 (2.4.22) のジョセフ形式。予測と観測の寄与を別々に確認できる。
    L = eye(16) - K * H;
    retainedPrior = L * P * L';
    measurementNoise = K * R * K';
    josephCovariance = retainedPrior + measurementNoise;

    % Re-express rotation uncertainty about the corrected nominal state.
    % 補正後の公称状態を基準にして、回転の不確かさを表し直す。
    a = 6378137;
    J = eye(16);
    J(4:6, 4:6)   = resetJacobian(d(4:6) / a);
    J(8:10, 8:10) = resetJacobian(d(8:10));

    resetCovariance = J * josephCovariance * J';
    Pc = (resetCovariance + resetCovariance') / 2;
end

function J = resetJacobian(v)
    A = thesis.Frames.skew(v);
    t = norm(v);

    % Use a series near zero to avoid subtracting nearly equal numbers.
    % ゼロ付近は桁落ちを避けるために級数展開を使う。
    if t < 1e-4
        J = eye(3) + 0.5 * A + (A * A) / 6;
    else
        firstOrder  = (1 - cos(t)) / t^2;
        secondOrder = (t - sin(t)) / t^3;
        J = eye(3) + firstOrder * A + secondOrder * (A * A);
    end
end

function stats = diagnostics(Pc, innov)
    % Entries 15:30 contain the 16 posterior standard deviations.
    % 15～30番目に、補正後の誤差16成分の標準偏差を格納する。
    posteriorStd = sqrt(max(diag(Pc), 0));
    stats = [innov; posteriorStd];
end
