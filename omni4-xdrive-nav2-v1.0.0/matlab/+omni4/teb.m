function [ref,band,cost]=teb(x,path,p)
% Simplified TEB-inspired optimizer: positions + positive time segments.
% Uses base MATLAB fminsearch and safety check; not official g2o/TEB.
N=p.teb_nodes;initial=zeros(N,2);initial(1,:)=x(1:2)';
for k=2:N
    q=p;q.lookahead=(k-1)*2.3/(N-1);
    next=omni4.target(x,path,q);initial(k,:)=next';
end
d=vecnorm(diff(initial),2,2);
dt=max(.17,d/max(p.v_max,.1));
z=[reshape(initial(2:end-1,:),[],1);log(dt)];
opts=optimset('Display','off','MaxIter',38,'MaxFunEvals',85,'TolX',.02);
try
  [z,cost]=fminsearch(@(a)objective(a,initial,p),z,opts);
catch
  [ref,band,cost]=omni4.dwa(x,path,p);return
end
[pts,segdt]=unpack(z,initial);
for k=1:N-1
  for alpha=[0,.25,.5,.75,1]
    pt=(1-alpha)*pts(k,:)'+alpha*pts(k+1,:)';
    if omni4.clearance(pt,p)<=0
      [ref,band,cost]=omni4.dwa(x,path,p);return
    end
  end
end
% Holonomic commanded velocity in body frame from optimized local band.
velWorld=(pts(2,:)'-x(1:2))/max(segdt(1),.16);
theta=x(3);R=[cos(theta),sin(theta);-sin(theta),cos(theta)];
vBody=R*velWorld;vBody=max(-p.v_max,min(p.v_max,vBody));
w=max(-p.w_max,min(p.w_max,1.6*atan2( ...
  sin(p.goal(3)-theta),cos(p.goal(3)-theta))));
ref=[vBody;w];band=[pts,zeros(N,1)];
end
function [pts,dt]=unpack(z,initial)
    N=size(initial,1);
    pts=[initial(1,:);reshape(z(1:2*(N-2)),N-2,2);initial(end,:)];
    dt=exp(max(-2,min(2,z(2*(N-2)+1:end))));
end
function J=objective(z,initial,p)
    [pts,dt]=unpack(z,initial);
    d=vecnorm(diff(pts),2,2)+1e-8;v=d./dt;
    accel=diff(v)./max(.5*(dt(1:end-1)+dt(2:end)),.1);
    smooth=diff(pts,2,1);
    J=.35*sum(dt)+.65*sum(smooth(:).^2)+ ...
      12*sum(max(0,v-p.v_max).^2)+3*sum(max(0,abs(accel)-p.a_max).^2);
    for k=1:size(pts,1)
      clearance=omni4.clearance(pts(k,:)',p);
      J=J+120*max(0,.2-clearance)^2+.20*sum((pts(k,:)-initial(k,:)).^2);
    end
    for k=1:size(pts,1)-1
      mid=(pts(k,:)+pts(k+1,:))'/2;
      J=J+120*max(0,.2-omni4.clearance(mid,p))^2;
    end
end
