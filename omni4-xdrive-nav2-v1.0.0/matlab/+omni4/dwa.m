function [ref,band,cost]=dwa(x,path,p)
% Holonomic DWA: sample reachable body-frame vx,vy,wz separately.
[target,~]=omni4.target(x,path,p);
dt=p.plan_dt;
vrx=linspace(max(-p.v_max,x(4)-p.a_max*dt), ...
             min(p.v_max,x(4)+p.a_max*dt),5);
vry=linspace(max(-p.v_max,x(5)-p.a_max*dt), ...
             min(p.v_max,x(5)+p.a_max*dt),5);
wr=linspace(max(-p.w_max,x(6)-p.wacc_max*dt), ...
            min(p.w_max,x(6)+p.wacc_max*dt),7);
cost=inf;ref=zeros(3,1);band=x(1:3)';
for vx=vrx
 for vy=vry
  for wz=wr
    cmd=[vx;vy;wz];pred=x;
    points=zeros(ceil(p.dwa_horizon/p.dwa_dt)+1,3);
    points(1,:)=pred(1:3)';
    ok=true;clearance=inf;
    for k=2:size(points,1)
      pred=omni4.rk4(pred,cmd,p,p.dwa_dt);
      clear=omni4.clearance(pred(1:2),p);
      if clear<=0,ok=false;break;end
      clearance=min(clearance,clear);
      points(k,:)=pred(1:3)';
    end
    if ~ok,continue;end
    endpoint=pred(1:2);
    J=2.6*norm(endpoint-target)+.42*norm(endpoint-p.goal(1:2))+ ...
      .25/(clearance+.1)+.24*norm(cmd-x(4:6))^2+.12*abs(pred(6))+ ...
      .08*abs(norm(pred(4:5))-p.v_max);
    if J<cost,ref=cmd;cost=J;band=points;end
  end
 end
end
if ~isfinite(cost),ref=zeros(3,1);band=x(1:3)';end
end
