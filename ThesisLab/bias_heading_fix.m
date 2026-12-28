function [x,P,H] = bias_heading_fix(x,P,psi,sigma)
% Optional scalar observation in MATLAB only / 追加実験専用の独立な機首方位観測
% The 16 errors and left corrections are those used in +thesis/correct.m.
% 誤差16成分の定義、左乗算、事後共分散のリセットは +thesis/correct.m と同じ。
assert(isscalar(sigma) && isfinite(sigma) && sigma>0);
a=6378137;
E=thesis.Frames.matrix(x(4:7)); z=E(3,:);
B=thesis.Frames.matrix(x(9:12)); b=B(:,1);
assert(norm(z(1:2))>1e-5 && norm(b(1:2))>1e-5,'方位の特異点です。');
% psi = alpha + yaw_wander. The infinitesimal position rotation is scaled by a.
% 位置の微小回転からワンダー角、姿勢の微小回転から機首方向への感度を求める。
H=zeros(1,16);
H(4:6)=[z(2) -z(1) 0]*[E(2,:);-E(1,:);zeros(1,3)]'/(a*sum(z(1:2).^2));
H(8:10)=[-b(2) b(1) 0]*(-thesis.Frames.skew(b))/sum(b(1:2).^2);
y=thesis.Frames.output(x);
r=atan2(sin(psi-y(9)),cos(psi-y(9)));
K=P*H'/(H*P*H'+sigma^2);
delta=K*r;
x(1:3)=x(1:3)+delta(1:3);
x(8)=x(8)+delta(7);
x(13:18)=x(13:18)+delta(11:16);
L=eye(16)-K*H;
P=L*P*L'+sigma^2*(K*K');
J=eye(16);
for j=[4 8]
    span=(j:j+3)+(j==8); % x contains height at 8 / x(8)は高度
    ind=j:j+2;
    v=delta(ind);
    if j==4,v=v/a;end
    q=thesis.Frames.mul(thesis.Frames.rot(v),x(span));
    x(span)=q/norm(q);
    A=thesis.Frames.skew(v); t=norm(v);
    if t<1e-4
        J(ind,ind)=eye(3)+A/2+(A*A)/6;
    else
        J(ind,ind)=eye(3)+(1-cos(t))/t^2*A+(t-sin(t))/t^3*(A*A);
    end
end
P=J*P*J';
P=(P+P')/2;
end
