function test_omni4()
p=omni4.params();J=omni4.jacobian(p);
assert(rank(J)==3,'Omni X-drive must be full rank 3');
for k=1:100
  x=randn(3,1);
  assert(norm(pinv(J)*(J*x)-x)<1e-10,'Wheel/body kinematics mismatch');
end
x=zeros(6,1);
for k=1:120
  x=omni4.rk4(x,[0;.4;0],p,.04);
end
assert(x(2)>.4,'Must move sideways under vy reference');
assert(abs(x(1))<.05 && abs(x(3))<.05,'Sideways drive must not induce yaw');
fprintf('PASS: Omni4 kinematics and sideways motion\n');
end
