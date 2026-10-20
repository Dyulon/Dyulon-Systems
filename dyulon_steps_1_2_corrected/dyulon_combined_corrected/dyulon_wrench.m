function [F,M,out] = dyulon_wrench(omega,beta_joint,p)
% DYULON_WRENCH  Four-rotor wrench in body FRD axes.
% omega: [FL FR RL RR] rad/s; beta_joint: MECHANICAL joint angles rad.
% Front joints rotate positive toward cruise, rear joints negative.
% Both groups thrust upward at joint zero, forward at their cruise stops.
omega=omega(:); beta_joint=beta_joint(:);
assert(numel(omega)==4 && numel(beta_joint)==4);
assert(all(isfinite(omega)) && all(omega>=0));
assert(all(isfinite(beta_joint)));
theta=p.joint_sign(:).*(beta_joint-p.joint_zero(:));
T=p.Kt0(:).*omega.^2; Q=p.Kq0(:).*omega.^2;
F=zeros(3,1); M=zeros(3,1);
for i=1:4
    axis_i=[sin(theta(i));0;-cos(theta(i))];
    fi=T(i)*axis_i;
    mi=cross(p.r_motor(i,:)',fi)+p.spin(i)*Q(i)*axis_i;
    F=F+fi; M=M+mi;
end
out.T=T; out.Q=Q; out.theta=theta; out.theta_deg=rad2deg(theta);
out.joint_angle=beta_joint;
end
