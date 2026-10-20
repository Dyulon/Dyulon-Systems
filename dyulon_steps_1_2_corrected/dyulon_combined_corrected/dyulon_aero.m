function [F,M,out] = dyulon_aero(V,alpha,beta,rates,delta_a,p)
% DYULON_AERO  Provisional complete-aircraft aero in FRD body axes.
% alpha/beta in radians, rates=[p;q;r] rad/s, delta_a differential elevon rad.
% Does not model pitch elevon until Cm_de is measured/estimated.
rates=rates(:); assert(numel(rates)==3);
if V<0 || ~isfinite(V), error('Invalid airspeed'); end
if V<2
    F=zeros(3,1); M=zeros(3,1);
    out=struct('CL',0,'CD',0,'Cm',0); return
end
ad = rad2deg(alpha);
if ad<p.alpha_deg(1) || ad>p.alpha_deg(end)
    error('AoA outside aero LUT. No extrapolation permitted.');
end
CL=interp1(p.alpha_deg,p.CL,ad,'linear');
CD=interp1(p.alpha_deg,p.CD,ad,'linear');
Cm=interp1(p.alpha_deg,p.Cm,ad,'linear');
qbar=.5*p.rho*V^2;
L=qbar*p.S*CL; D=qbar*p.S*CD;
F=[L*sin(alpha)-D*cos(alpha);
   qbar*p.S*p.Cy_beta*beta;
  -L*cos(alpha)-D*sin(alpha)];
Cm_tot=Cm+p.Cm_q*rates(2)*p.cbar/(2*V);
Cl_tot=p.Cl_beta*beta+p.Cl_p*rates(1)*p.b/(2*V)+p.Cl_da*delta_a;
Cn_tot=p.Cn_beta*beta+p.Cn_r*rates(3)*p.b/(2*V);
M=qbar*p.S*[p.b*Cl_tot;p.cbar*Cm_tot;p.b*Cn_tot];
out=struct('CL',CL,'CD',CD,'Cm',Cm,'L',L,'D',D);
end
