function ad_V = adjoint_se3(V)

omega = V(1:3);
v = V(4:6);
ad_V = [VecToso3(omega) zeros(3,3); VecToso3(v) VecToso3(omega)];
end