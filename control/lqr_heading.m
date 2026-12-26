% ANVIL SUMO - LQR heading controller design. Runs in MATLAB or Octave, no toolboxes.
% States: x = [heading error (rad); yaw-rate error (rad/s)]
% Input:  u = differential motor voltage. right = drive + u, left = drive - u
% Values marked MEASURE are estimates. Replace them once the robot is built.
clear; clc;

% Titan 12 V 1000 RPM HP, supplier figures
Vn = 12;  Ts = 7.5*0.0980665;  w0 = 1000*2*pi/60;
kt = Ts/Vn;  kw = Ts/w0;             % wheel torque = kt*V - kw*wheel_speed

r = 0.026;                           % wheel radius, m
b = 0.141;                           % wheel centre distance, m (repo model)
m = 2.0;                             % MEASURE: robot mass, kg (rule limit 3)
J = m*(0.198^2 + 0.174^2)/12;        % MEASURE: yaw inertia, solid-box estimate

% J*dw = (b/r)*(kt*u - kw*w*b/(2*r))
A = [0 1; 0 -kw*b^2/(2*r^2*J)];
B = [0; kt*b/(r*J)];

h = 0.005;                           % 200 Hz loop
M = expm([A B; zeros(1,3)]*h);
Ad = M(1:2,1:2);  Bd = M(1:2,3);

% Bryson weights: acceptable heading error, yaw-rate error, control voltage
Q = diag([1/(12*pi/180)^2, 1/3^2]);
R = 1/8^2;

P = Q;                               % solve the Riccati equation by iteration
for k = 1:20000
  Pn = Q + Ad'*P*Ad - Ad'*P*Bd/(R + Bd'*P*Bd)*Bd'*P*Ad;
  if norm(Pn-P,'fro') < 1e-10*norm(Pn,'fro'), P = Pn; break; end
  P = Pn;
end
K = (R + Bd'*P*Bd)\(Bd'*P*Ad);

fprintf('A = [%g %g; %g %g]\nB = [%g; %g]\n', A', B);
fprintf('Closed-loop |poles| = %.4f %.4f (must be < 1)\n', abs(eig(Ad-Bd*K)));
fprintf('\nPaste into firmware/anvil_robot/heading_lqr.h:\n');
fprintf('const float K_HEADING = %.2ff;  // V per rad\n', K(1));
fprintf('const float K_RATE    = %.3ff;  // V per rad/s\n', K(2));
