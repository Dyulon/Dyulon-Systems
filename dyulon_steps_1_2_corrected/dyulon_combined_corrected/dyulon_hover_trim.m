function r=dyulon_hover_trim(p,verbose)
% Constrained 6-axis hover trim using 4 RPMs and 4 MECHANICAL joint angles.
% fmincon (Optimization Toolbox). Equilibrium at zero airspeed/body rates.
if nargin<2,verbose=true;end
if exist('fmincon','file')~=2
    error('dyulon_hover_trim requires Optimization Toolbox (fmincon).');
end
lim=p.omega_max(:); blo=p.joint_min(:); bhi=p.joint_max(:);
lo=[zeros(4,1);blo]; hi=[ones(4,1);bhi];
% Analytical vertical-force/pitch-moment equilibrium as starting point.
xf=p.r_motor(1,1);xr=p.r_motor(3,1);
pair=[1 1;xf xr]\[p.mass*p.g;0];
T0=max(0,[pair(1);pair(1);pair(2);pair(2)]/2);
w0=sqrt(T0./p.Kt0(:));
x0=[min(w0./lim,1);p.joint_hover(:)];
x0=max(lo,min(hi,x0));
opts=optimoptions('fmincon','Display','off','Algorithm','sqp', ...
    'MaxIterations',1500,'MaxFunctionEvaluations',25000, ...
    'ConstraintTolerance',1e-9,'OptimalityTolerance',1e-9);
% Prefer low rotor usage and hover-near-zero mechanical angles.
fun=@(x) sum(x(1:4).^2)+0.2*sum((x(5:8)-p.joint_hover(:)).^2);
[x,~,exitflag,output]=fmincon(fun,x0,[],[],[],[],lo,hi, ...
    @(x) trim_constraints(x,p,lim),opts);
w=x(1:4).*lim; beta=x(5:8);
[F,M,aux]=dyulon_wrench(w,beta,p);
res=[F+[0;0;p.mass*p.g];M];
r.omega=w;r.rpm=w*60/(2*pi);r.beta_joint=beta;
r.beta_joint_deg=rad2deg(beta);r.tilt=aux.theta;
r.tilt_deg=aux.theta_deg;r.thrust=aux.T;
r.force_residual=res(1:3);r.moment_residual=res(4:6);
r.residual_norm=norm([res(1:3)/(p.mass*p.g);res(4:6)/(p.mass*p.g*p.b)]);
r.success=(r.residual_norm<1e-6) && exitflag>0;
r.exitflag=exitflag;r.solver_message=output.message;
r.rpm_headroom=p.rpm_max(:)-r.rpm;
r.joint_lower_headroom_deg=rad2deg(beta-blo);
r.joint_upper_headroom_deg=rad2deg(bhi-beta);
% Backward-compatible field names, now explicitly MECHANICAL joint margins.
r.tilt_lower_headroom_deg=r.joint_lower_headroom_deg;
r.tilt_upper_headroom_deg=r.joint_upper_headroom_deg;
if verbose
 fprintf('Hover trim feasible: %d (exitflag %d), normalized residual %.3g\n',r.success,exitflag,r.residual_norm);
 fprintf('RPM [FL FR RL RR]: %s\n',mat2str(r.rpm',5));
 fprintf('Joint angles deg [front + toward cruise; rear - toward cruise]: %s\n',mat2str(r.beta_joint_deg',4));
 fprintf('Physical thrust angles deg: %s\n',mat2str(r.tilt_deg',4));
 fprintf('Thrust N: %s\n',mat2str(r.thrust',5));
 fprintf('Residual [Fx Fy Fz Mx My Mz]: %s\n',mat2str(res',4));
end
end
function [c,ceq]=trim_constraints(x,p,lim)
[F,M]=dyulon_wrench(x(1:4).*lim,x(5:8),p);
ceq=[(F+[0;0;p.mass*p.g])/(p.mass*p.g);M/(p.mass*p.g*p.b)];
c=[];
end
