function J=jacobian(p)
% Four ideal omni wheel rolling axes: FL(+,-),FR(+,+),RL(+,+),RR(+,-).
% omega_wheels=J*[vx;vy;wz], not the four-Mecanum-wheel Jacobian.
d=p.a+p.b;
J=(1/sqrt(2)/p.r)*[1,-1,-d;1,1,d;1,1,-d;1,-1,d];
end
