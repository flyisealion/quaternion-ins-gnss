function y = output(x)
    % Convert the 18 nominal states to the 17 logged channels.
    % 公称状態の18成分を記録用の17成分に変換する。
    y = thesis.Frames.output(x);
end
