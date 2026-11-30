function animate3d(log,p,globalPath)
% MATLAB base graphics: Omni4 X-drive 3D animation on flat/optional heightmap.
% The animation only visualizes planar x/y/yaw model; it does NOT add pitch,
% roll, roller-wheel contact dynamics, or experimentally validated suspension.
figure('Name','OMNI4 X-drive | 3D MATLAB visualization','Color','w');
hold on;axis equal;grid on;
xlabel('X (m)');ylabel('Y (m)');zlabel('Z (m)');
xlim(p.bounds(1:2));ylim(p.bounds(3:4));zlim([0,1.8]);
view(34,30);
[xx,yy]=meshgrid(linspace(p.bounds(1),p.bounds(2),55), ...
                 linspace(p.bounds(3),p.bounds(4),55));
if p.terrain
  [zz,~,~]=omni4.height(xx,yy);
else
  zz=zeros(size(xx));
end
surf(xx,yy,zz,'EdgeColor','none','FaceAlpha',.8);
for i=1:size(p.obstacles,1)
  radius=p.obstacles(i,3);
  angle=linspace(0,2*pi,35);
  H=.8;
  xc=p.obstacles(i,1)+radius*cos(angle);
  yc=p.obstacles(i,2)+radius*sin(angle);
  [bottom,~,~]=omni4.height(p.obstacles(i,1),p.obstacles(i,2));
  if ~p.terrain,bottom=0;end
  surf([xc;xc],[yc;yc],[bottom*ones(size(angle)); ...
        (bottom+H)*ones(size(angle))], ...
       'FaceColor',[.82 .50 .32],'FaceAlpha',.9,'EdgeColor','none');
end
plot3(globalPath(:,1),globalPath(:,2),.04*ones(size(globalPath,1),1), ...
      'k--','LineWidth',1.3,'DisplayName','A*');
plot3(p.start(1),p.start(2),.13,'go','MarkerSize',7);
plot3(p.goal(1),p.goal(2),.13,'rx','MarkerSize',9);
% Rectangle of the body chassis, centered at its geometric origin.
body=[-.30,-.23;.30,-.23;.30,.23;-.30,.23];
patchHandle=patch('XData',nan(1,4),'YData',nan(1,4), ...
                  'ZData',nan(1,4),'FaceColor',[.10 .44 .74], ...
                  'EdgeColor',[.05 .16 .28],'FaceAlpha',.85);
wheelOffsets=[p.a p.b;p.a -p.b;-p.a p.b;-p.a -p.b];
wheelR=p.r;
th=linspace(0,2*pi,24);
wheels=gobjects(4,1);
for i=1:4
  wheels(i)=plot3(nan(size(th)),nan(size(th)),nan(size(th)), ...
                  'k-','LineWidth',3);
end
route=plot3(nan,nan,nan,'b-','LineWidth',1.1,'DisplayName','Robot path');
for k=1:12:size(log,1)
  x=log(k,2);y=log(k,3);yaw=log(k,4);
  R=[cos(yaw),-sin(yaw);sin(yaw),cos(yaw)];
  if p.terrain
    [z,~,~]=omni4.height(x,y);
  else
    z=0;
  end
  shape=(R*body')'+[x y];
  set(patchHandle,'XData',shape(:,1),'YData',shape(:,2), ...
                  'ZData',(z+.22)*ones(4,1));
  for w=1:4
    center=R*wheelOffsets(w,:)'+[x;y];
    px=center(1)+wheelR*cos(th);
    py=center(2)+wheelR*sin(th);
    set(wheels(w),'XData',px,'YData',py, ...
                  'ZData',(z+wheelR)*ones(size(th)));
  end
  set(route,'XData',log(1:k,2),'YData',log(1:k,3), ...
            'ZData',.08*ones(k,1));
  title(sprintf('Omni4 X-drive planar model rendered in 3D | t = %.2f s',log(k,1)));
  drawnow limitrate;
end
if ~exist('results','dir'),mkdir('results');end
saveas(gcf,fullfile('results','omni4_3d_view.png'));
end
