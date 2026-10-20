function r = dyulon_hover_check(p)
% DYULON_HOVER_CHECK  Analytic symmetric hover with all thrust axes vertical.
% Enforces Fz=-mg and My=0. This is NOT full 6-DOF hover trim.
xf=p.r_motor(1,1); xr=p.r_motor(3,1);
W=p.mass*p.g;
A=[1 1;xf xr]; b=[W;0];
vertical=A\b;  % [front pair; rear pair] thrust
T=[vertical(1)/2;vertical(1)/2;vertical(2)/2;vertical(2)/2];
assert(all(T>0),'CG outside support geometry: negative thrust required');
omega=sqrt(T./p.Kt0(:));
[F,M,out]=dyulon_wrench(omega,p.joint_hover(:),p);
r.T=T; r.rpm=omega*60/(2*pi);
r.F=F; r.M=M;
r.rpm_margin=p.rpm_max(:)-r.rpm;
r.within_provisional_rpm=all(r.rpm_margin>=0);
r.force_residual=F+[0;0;W];
r.moment_residual=M;
r.full_hover_trim=norm(r.force_residual)<1e-6 && norm(M)<1e-6;
fprintf('Front pair %.1f N, rear pair %.1f N\n',sum(T(1:2)),sum(T(3:4)));
fprintf('RPM: FL %.0f FR %.0f RL %.0f RR %.0f\n',r.rpm);
fprintf('Force residual [N]: [%.3g %.3g %.3g]\n',r.force_residual);
fprintf('Moment residual [N m]: [%.3g %.3g %.3g]\n',r.moment_residual);
fprintf('Within provisional RPM limits: %d\n',r.within_provisional_rpm);
fprintf('Symmetric hover wrench balanced (not constrained trim): %d\n',r.full_hover_trim);
fprintf('WARNING: static prop coefficients and RPM limits are assumptions.\n');
end
