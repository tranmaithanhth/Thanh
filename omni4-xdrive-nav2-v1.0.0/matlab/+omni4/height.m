function [z,hx,hy]=height(x,y)
% Optional terrain from Ackermann Terrain3D idea, flat world by default.
u=max(0,min(1,(x-2.5)/4));v=max(0,min(1,(x-10.6)/4));
q=@(t) t.^2.*(3-2*t);
dq=@(t) 6*t.*(1-t);
z=1.05*(q(u)-q(v))+.07*sin(.8*y).*sin(.28*x);
hx=1.05*(dq(u).*(x>2.5 & x<6.5)/4- ...
           dq(v).*(x>10.6 & x<14.6)/4)+.0196*cos(.28*x).*sin(.8*y);
hy=.056*cos(.8*y).*sin(.28*x);
end
