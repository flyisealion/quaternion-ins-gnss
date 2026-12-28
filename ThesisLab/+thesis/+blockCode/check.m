function [nis, sig, wn] = check(z)
    % Only the bias uncertainty is defined between GPS updates.
    % GPS 更新の間もバイアスの標準偏差を出力する。残差と NIS は更新時のみ。
    nis = NaN;
    sig = z(25:27);
    wn = NaN(3,1);

    if z(1) > 0
        nis = z(2);
        positionResidual = z(6:8);
        positionStd = max(z(12:14), 1e-12);
        wn = positionResidual ./ positionStd;
    end
end
