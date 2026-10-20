% DYULON_SMOKE_TEST  Run in MATLAB R2024b after adding this folder to path.
p=dyulon_params();
assert(abs(sum(p.Kt0)-sum(p.Kt0))<1e-12);
[F0,M0]=dyulon_wrench(zeros(4,1),p.joint_hover(:),p);
assert(norm(F0)+norm(M0)<1e-12);
[Fu,~,~]=dyulon_wrench(ones(4,1)*100,p.joint_hover(:),p);
assert(Fu(3)<0 && abs(Fu(1))<1e-10);
[Ff,~,~]=dyulon_wrench(ones(4,1)*100,p.joint_cruise(:),p);
assert(Ff(1)>0 && abs(Ff(3))<1e-10);
assert(all(p.joint_sign(1:2)==1) && all(p.joint_sign(3:4)==-1));
assert(all(p.joint_cruise(1:2)>0) && all(p.joint_cruise(3:4)<0));
[~,~,out]=dyulon_wrench(ones(4,1)*100,p.joint_cruise(:),p);
assert(all(abs(out.theta_deg-90)<1e-9));
r=dyulon_hover_check(p);
assert(norm(r.force_residual)<1e-7);
assert(abs(r.M(2))<1e-7);
fprintf('\nBasic force-direction and symmetric-hover checks passed.\n');
