function run_demo()
% Run global A* + DWA and TEB-like on the same wheel-level plant.
p=omni4.params();globalPath=omni4.astar(p);
if ~exist('results','dir'),mkdir('results');end
names={'DWA','TEB'};logs=cell(1,2);
figure('Name','Omni 4-wheel X-drive | A* DWA TEB','Color','w');
subplot(2,2,1);hold on;grid on;axis equal;
plot(globalPath(:,1),globalPath(:,2),'k--','LineWidth',1.3,'DisplayName','A*');
for o=1:size(p.obstacles,1)
 t=linspace(0,2*pi,90);
 fill(p.obstacles(o,1)+p.obstacles(o,3)*cos(t), ...
      p.obstacles(o,2)+p.obstacles(o,3)*sin(t),[.95 .75 .60], ...
      'FaceAlpha',.45,'HandleVisibility','off');
end
for run=1:2
 mode=names{run};x=[p.start;0;0;0];ref=zeros(3,1);
 output=zeros(ceil(p.duration/p.dt)+1,14);t=0;n=0;
 nextPlan=0;
 while t<=p.duration
   n=n+1;
   if t>=nextPlan-1e-8
     if strcmp(mode,'DWA')
       [ref,~,~]=omni4.dwa(x,globalPath,p);
     else
       [ref,~,~]=omni4.teb(x,globalPath,p);
     end
     nextPlan=nextPlan+p.plan_dt;
   end
   [~,diagnostic]=omni4.rhs(x,ref,p);
   output(n,:)=[t,x',ref',diagnostic.tau'];
   if norm(x(1:2)-p.goal(1:2))<p.goal_tol && norm(x(4:5))<.17,break;end
   x=omni4.rk4(x,ref,p,p.dt);t=t+p.dt;
 end
 output=output(1:n,:);logs{run}=output;
 T=array2table(output,'VariableNames',{'time_s','x_m','y_m','yaw_rad', ...
   'vx_m_s','vy_m_s','wz_rad_s','vx_ref','vy_ref','wz_ref', ...
   'tau_fl_nm','tau_fr_nm','tau_rl_nm','tau_rr_nm'});
 writetable(T,fullfile('results',['omni4_',lower(mode),'.csv']));
 subplot(2,2,1);plot(output(:,2),output(:,3),'LineWidth',1.5,'DisplayName',mode);
 fprintf('%s: t %.2f s; endpoint error %.3f m; path %.3f m\n', ...
    mode,output(end,1),norm(output(end,2:3)'-p.goal(1:2)), ...
    sum(vecnorm(diff(output(:,2:3)),2,2)));
end
subplot(2,2,1);plot(p.start(1),p.start(2),'go',p.goal(1),p.goal(2),'rx');
title('Route and trajectories');legend('Location','best');
for run=1:2
 y=logs{run};
 subplot(2,2,2);hold on;plot(y(:,1),hypot(y(:,5),y(:,6)),'DisplayName',names{run});
 subplot(2,2,3);hold on;plot(y(:,1),y(:,7),'DisplayName',names{run});
 subplot(2,2,4);hold on;
 plot(y(:,1),y(:,8),'DisplayName',[names{run},' vx']);
 plot(y(:,1),y(:,9),'--','DisplayName',[names{run},' vy']);
end
for a=2:4,subplot(2,2,a);grid on;legend('Location','best');end
subplot(2,2,2);title('Linear speed [m/s]');
subplot(2,2,3);title('Yaw rate [rad/s]');
subplot(2,2,4);title('Holonomic velocity commands [m/s]');
saveas(gcf,fullfile('results','omni4_DWA_TEB.png'));
% Export six matching 300-dpi report figures, with obstacles read from scenario.json.
omni4.plot_report(logs,p,globalPath);
% Display a separate 3D animation of the DWA run; kinematics remain planar.
omni4.animate3d(logs{1},p,globalPath);
end
