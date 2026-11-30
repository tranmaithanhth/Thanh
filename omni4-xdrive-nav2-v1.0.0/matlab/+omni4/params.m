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
p.terrain=false; p.mu=.8; p.gravity=9.81;
end
