function [point,remain]=target(x,path,p)
% Project current position onto polyline and look ahead by arc length.
segments=diff(path);lengths=vecnorm(segments,2,2);
cum=[0;cumsum(lengths)];best=inf;at=0;
for k=1:size(segments,1)
   t=max(0,min(1,dot(x(1:2)'-path(k,:),segments(k,:))/max(lengths(k)^2,eps)));
   q=path(k,:)+t*segments(k,:);d=norm(q-x(1:2)');
   if d<best,best=d;at=cum(k)+t*lengths(k);end
end
look=min(cum(end),at+p.lookahead);k=find(cum<=look,1,'last');
k=min(k,size(segments,1));t=(look-cum(k))/max(lengths(k),eps);
point=(path(k,:)+t*segments(k,:))';
remain=norm(x(1:2)-p.goal(1:2));
end
