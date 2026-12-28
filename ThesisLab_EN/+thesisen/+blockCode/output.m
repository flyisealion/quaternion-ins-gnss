function y = output(x)
    % Convert the 18 nominal states to the 17 logged channels.
    y = thesisen.Frames.output(x);
end
