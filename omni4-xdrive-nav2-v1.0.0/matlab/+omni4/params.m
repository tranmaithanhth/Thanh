function p=params()
% Four conventional omni wheels with X-drive, body x forward, y left.
p.m=18; p.I=1.45; p.a=.26; p.b=.22; p.r=.075;
p.tau_max=1.8; p.drag=2.2; p.drag_yaw=.20;
p.kp_v=2.6; p.kp_w=3.0; p.a_max=.85; p.wacc_max=1.4;
p.v_max=.85; p.w_max=1.2; p.dt=.04; p.plan_dt=.20;
p.duration=45; p.radius=.32; p.margin=.08;
p.dwa_horizon=1.2; p.dwa_dt=.2; p.teb_nodes=7;
p.bounds=[-5,5,-5,5]; p.res=.20;
p.obstacles=[-1,.4,.66;.7,-.8,.68;1.6,1.5,.64];
p.start=[-4;-3.3;0]; p.goal=[4;3.4;0];
p.goal_tol=.3; p.lookahead=.8;
% One geometry source for MATLAB, Gazebo, HMI and Nav2 occupancy map.
projectRoot=fileparts(fileparts(fileparts(mfilename('fullpath'))));
scenarioPath=fullfile(projectRoot,'ros2_ws','src','omni4_nav','config','scenario.json');
if ~isfile(scenarioPath)
  error('Omni4:MissingScenario','Missing shared config/scenario.json: %s',scenarioPath);
end
scenario=jsondecode(fileread(scenarioPath));
p.bounds=reshape(scenario.bounds,1,[]);
p.res=0.20; % MATLAB A* uses a coarser grid than the ROS occupancy map.
p.start=reshape(scenario.start,[],1);
p.goal=reshape(scenario.goal,[],1);
p.radius=scenario.robot_radius_m;
p.margin=scenario.safety_margin_m;
p.obstacles=zeros(numel(scenario.obstacles),3);
for i=1:numel(scenario.obstacles)
  o=scenario.obstacles(i);
  p.obstacles(i,:)=[o.x,o.y,o.radius];
end
p.terrain=false; p.mu=.8; p.gravity=9.81;
end
