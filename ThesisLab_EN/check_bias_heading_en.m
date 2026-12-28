function check_bias_heading_en()
% Central differences, covariance and angle wrap
c=thesis_config_en(); c.duration=2; c.rollDeg=22;c.pitchDeg=-9;
d=thesis_scenario_en(c); x=d.x0;
x(9:12)=thesisen.Frames.mul(thesisen.Frames.rot([0;0;deg2rad(179.9)]),x(9:12));
P=d.P0;
[x2,P2,H]=bias_heading_fix_en(x,P,deg2rad(-179.9),deg2rad(2));
y=thesisen.Frames.output(x2);
assert(abs(abs(rad2deg(y(9)))-180)<.01 && min(eig(P2))>-1e-9);
for j=[4 8]
    q=(j:j+3)+(j==8); scale=1;
    if j==4,scale=6378137;end
    for k=1:3
        v=zeros(3,1); v(k)=1e-6;
        a=x;b=x;
        a(q)=thesisen.Frames.mul(thesisen.Frames.rot(v),x(q));
        b(q)=thesisen.Frames.mul(thesisen.Frames.rot(-v),x(q));
        u=thesisen.Frames.output(a);w=thesisen.Frames.output(b);
        dy=atan2(sin(u(9)-w(9)),cos(u(9)-w(9)))/2e-6;
        assert(abs(dy-H(j+k-1)*scale)<1e-7);
    end
end
fprintf('PASS heading derivative, PSD and wrap.\n')
end
