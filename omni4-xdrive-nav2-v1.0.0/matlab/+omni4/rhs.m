function [dx,out]=rhs(x,ref,p)
% x=[world x; world y; yaw; body vx; body vy; yaw rate].
% Ideal X-drive body wrench; bounded wheel torques, rigid-body Coriolis.
J=omni4.jacobian(p);
a=[max(-p.a_max,min(p.a_max,p.kp_v*(ref(1)-x(4)))); ...
   max(-p.a_max,min(p.a_max,p.kp_v*(ref(2)-x(5)))); ...
   max(-p.wacc_max,min(p.wacc_max,p.kp_w*(ref(3)-x(6))))];
F=[p.m*(a(1)-x(6)*x(5))+p.drag*x(4); ...
   p.m*(a(2)+x(6)*x(4))+p.drag*x(5); ...
   p.I*a(3)+p.drag_yaw*x(6)];
R=[cos(x(3)) sin(x(3));-sin(x(3)) cos(x(3))];
grad=[0;0];
if p.terrain
  [~,hx,hy]=omni4.height(x(1),x(2));
  grad=R*[hx;hy];F(1:2)=F(1:2)+p.m*p.gravity*grad;
end
tau=J*((J'*J)\F); % minimum-norm inverse dynamics: W=J'*tau
tau=tau/max(1,max(abs(tau))/p.tau_max);
W=J'*tau;
if p.terrain,W(1:2)=W(1:2)-p.m*p.gravity*grad;end
dx=[cos(x(3))*x(4)-sin(x(3))*x(5); ...
    sin(x(3))*x(4)+cos(x(3))*x(5); x(6); ...
    W(1)/p.m+x(6)*x(5)-p.drag*x(4)/p.m; ...
    W(2)/p.m-x(6)*x(4)-p.drag*x(5)/p.m; ...
    W(3)/p.I-p.drag_yaw*x(6)/p.I];
if nargout>1
  out=struct('tau',tau,'omega_wheel',J*x(4:6), ...
             'wrench',W,'acceleration_command',a);
end
end
