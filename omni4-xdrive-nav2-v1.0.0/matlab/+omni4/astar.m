function path=astar(p)
% A* with obstacle inflation, 8-neighbor grid and no corner cutting.
xs=p.bounds(1):p.res:p.bounds(2);
ys=p.bounds(3):p.res:p.bounds(4);
nx=numel(xs);ny=numel(ys);
[X,Y]=meshgrid(xs,ys);blocked=false(ny,nx);
for row=1:ny
  for col=1:nx
    blocked(row,col)=omni4.clearance([X(row,col);Y(row,col)],p)<=0;
  end
end
[~,sx]=min(abs(xs-p.start(1)));[~,sy]=min(abs(ys-p.start(2)));
[~,gx]=min(abs(xs-p.goal(1)));[~,gy]=min(abs(ys-p.goal(2)));
start=sub2ind([ny nx],sy,sx);goal=sub2ind([ny nx],gy,gx);
assert(~blocked(start)&&~blocked(goal),'Blocked starting position or destination');
g=inf(nx*ny,1);f=g;prev=zeros(nx*ny,1);
open=false(nx*ny,1);closed=open;
g(start)=0;f(start)=norm(p.start(1:2)-p.goal(1:2));open(start)=true;
adj=[-1 -1;-1 0;-1 1;0 -1;0 1;1 -1;1 0;1 1];
while any(open)
  ids=find(open);[~,k]=min(f(ids));u=ids(k);
  if u==goal,break;end
  open(u)=false;closed(u)=true;[row,col]=ind2sub([ny nx],u);
  for z=1:8
    rr=row+adj(z,1);cc=col+adj(z,2);
    if rr<1||rr>ny||cc<1||cc>nx,continue;end
    v=sub2ind([ny nx],rr,cc);
    if blocked(v)||closed(v),continue;end
    if rr~=row&&cc~=col&&(blocked(rr,col)||blocked(row,cc)),continue;end
    ng=g(u)+p.res*hypot(cc-col,rr-row);
    if ng<g(v)
      g(v)=ng;prev(v)=u;
      f(v)=ng+hypot(xs(cc)-p.goal(1),ys(rr)-p.goal(2));open(v)=true;
    end
  end
end
assert(isfinite(g(goal)),'No A* route');
ids=goal;
while ids(1)~=start
  ids=[prev(ids(1));ids]; %#ok<AGROW>
end
[rows,cols]=ind2sub([ny nx],ids);
ptsx=xs(cols);ptsy=ys(rows);
path=[ptsx(:),ptsy(:)];
path=[p.start(1:2)';path;p.goal(1:2)'];
path=path([true;vecnorm(diff(path),2,2)>1e-8],:);
end
