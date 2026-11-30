function d=clearance(xy,p)
d=min([xy(1)-p.bounds(1),p.bounds(2)-xy(1), ...
       xy(2)-p.bounds(3),p.bounds(4)-xy(2)])-p.radius-p.margin;
for i=1:size(p.obstacles,1)
  d=min(d,norm(xy(1:2)-p.obstacles(i,1:2)')- ...
        p.obstacles(i,3)-p.radius-p.margin);
end
end
