function check_bias_heading()
% Central differences, covariance and angle wrap / 方位観測の微分・共分散・角度折り返しを検査
c=thesis_config(); c.duration=2; c.rollDeg=22;c.pitchDeg=-9;
d=thesis_scenario(c); x=d.x0;
x(9:12)=thesis.Frames.mul(thesis.Frames.rot([0;0;deg2rad(179.9)]),x(9:12));
P=d.P0;
[x2,P2,H]=bias_heading_fix(x,P,deg2rad(-179.9),deg2rad(2));
y=thesis.Frames.output(x2);
assert(abs(abs(rad2deg(y(9)))-180)<.01 && min(eig(P2))>-1e-9);
for j=[4 8]
    q=(j:j+3)+(j==8); scale=1;
    if j==4,scale=6378137;end
    for k=1:3
        v=zeros(3,1); v(k)=1e-6;
        a=x;b=x;
        a(q)=thesis.Frames.mul(thesis.Frames.rot(v),x(q));
        b(q)=thesis.Frames.mul(thesis.Frames.rot(-v),x(q));
        u=thesis.Frames.output(a);w=thesis.Frames.output(b);
        dy=atan2(sin(u(9)-w(9)),cos(u(9)-w(9)))/2e-6;
        assert(abs(dy-H(j+k-1)*scale)<1e-7);
    end
end
fprintf('PASS heading derivative, PSD and wrap.\n')
end
