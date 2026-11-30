function y=rk4(x,ref,p,dt)
k1=omni4.rhs(x,ref,p);
k2=omni4.rhs(x+dt*k1/2,ref,p);
k3=omni4.rhs(x+dt*k2/2,ref,p);
k4=omni4.rhs(x+dt*k3,ref,p);
y=x+dt*(k1+2*k2+2*k3+k4)/6;
y(3)=atan2(sin(y(3)),cos(y(3)));
end
