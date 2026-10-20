function a=dyulon_control_authority(p,r,verbose)
% Linearized 6-axis wrench effectiveness about hover trim.
% Inputs: 4 rotor speeds [rad/s], 4 MECHANICAL joint angles [rad].
if nargin<3,verbose=true;end
w=r.omega(:);beta=r.beta_joint(:);lim=p.omega_max(:);
[F0,M0]=dyulon_wrench(w,beta,p);y0=[F0;M0];
J=zeros(6,8);h=1e-5;
for i=1:8
 wp=w;wm=w;bp=beta;bm=beta;
 if i<=4
  step=max(1e-4,1e-4*lim(i));
  wp(i)=min(lim(i),w(i)+step);wm(i)=max(0,w(i)-step);
  [Fp,Mp]=dyulon_wrench(wp,beta,p);[Fm,Mm]=dyulon_wrench(wm,beta,p);
  J(:,i)=([Fp;Mp]-[Fm;Mm])/max(wp(i)-wm(i),eps);
 else
  k=i-4;
  bp(k)=min(p.joint_max(k),beta(k)+h);
  bm(k)=max(p.joint_min(k),beta(k)-h);
  [Fp,Mp]=dyulon_wrench(w,bp,p);[Fm,Mm]=dyulon_wrench(w,bm,p);
  J(:,i)=([Fp;Mp]-[Fm;Mm])/max(bp(k)-bm(k),eps);
 end
end
lo=[-w;p.joint_min(:)-beta];hi=[lim-w;p.joint_max(:)-beta];
min_delta=sum(min(J.*lo',J.*hi'),2);
max_delta=sum(max(J.*lo',J.*hi'),2);
Jn=diag([ones(1,3)/(p.mass*p.g),ones(1,3)/(p.mass*p.g*p.b)])*J;
a.J=J;a.J_normalized=Jn;a.rank=rank(Jn,1e-9);
a.singular_values=svd(Jn);a.baseline_wrench=y0;
a.coupled_wrench_min=min_delta;a.coupled_wrench_max=max_delta;
a.input_lower_delta=lo;a.input_upper_delta=hi;
a.moment_max_coupled=max_delta(4:6);a.moment_min_coupled=min_delta(4:6);
if verbose
 fprintf('Local 6-axis effectiveness rank: %d/6\n',a.rank);
 fprintf('Normalized singular values: %s\n',mat2str(a.singular_values',4));
 fprintf('Coupled moment delta ranges [roll pitch yaw] N m:\n');
 disp([a.moment_min_coupled,a.moment_max_coupled]);
 fprintf('CAUTION: bounds allow unwanted forces/moments; not isolated authority.\n');
end
end
