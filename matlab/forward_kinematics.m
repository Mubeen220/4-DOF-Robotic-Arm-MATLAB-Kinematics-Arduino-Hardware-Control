% Forward kinematics and position Jacobian of the 4-DOF robotic arm.
% Standard Denavit-Hartenberg convention. All joint angles are in DEGREES.
% Sections 1-3 need only base MATLAB. Section 4 needs Peter Corke's
% Robotics Toolbox and is skipped if it is not installed.

clc; clear; close all;

%% 1. Robot parameters (lengths in mm)
a     = [0 90 108 65];     % link lengths
alpha = [90 0 0 0];        % link twists (deg)
d     = [145 0 0 0];       % link offsets
theta = [10 15 20 25];     % joint angles (deg): change these to move the arm

%% 2. Forward kinematics: T = T1*T2*T3*T4
T = eye(4);
for i = 1:4
    T = T * dh(theta(i), d(i), a(i), alpha(i));
end
disp('End-effector pose (base to tool):'); disp(T);
fprintf('Position: x = %.2f, y = %.2f, z = %.2f mm\n\n', T(1,4), T(2,4), T(3,4));

%% 3. Position Jacobian (mm per radian)
t1 = theta(1); t2 = theta(2); t23 = t2 + theta(3); t234 = t23 + theta(4);
r  = a(2)*cosd(t2) + a(3)*cosd(t23) + a(4)*cosd(t234);   % horizontal reach
r3 = a(3)*cosd(t23) + a(4)*cosd(t234);
r4 = a(4)*cosd(t234);
h  = a(2)*sind(t2) + a(3)*sind(t23) + a(4)*sind(t234);   % height above shoulder
h3 = a(3)*sind(t23) + a(4)*sind(t234);
h4 = a(4)*sind(t234);
J = [-sind(t1)*r, -cosd(t1)*h, -cosd(t1)*h3, -cosd(t1)*h4;
      cosd(t1)*r, -sind(t1)*h, -sind(t1)*h3, -sind(t1)*h4;
      0,           r,           r3,           r4];
disp('Position Jacobian:'); disp(J);

%% 4. Check and plot with the Robotics Toolbox (expects RADIANS)
if exist('SerialLink', 'class') == 8 || exist('SerialLink', 'file') == 2
    q = deg2rad(theta);
    for i = 1:4
        L(i) = Link([0 d(i) a(i) deg2rad(alpha(i))]); %#ok<SAGROW>
    end
    arm = SerialLink(L, 'name', '4-DOF arm');
    disp('Robotics Toolbox result:'); disp(arm.fkine(q));
    arm.plot(q);
    title('4-DOF robotic arm');
else
    disp('Robotics Toolbox not found: skipping the 3D plot.');
end

%% Standard DH transform (angles in degrees)
function T = dh(theta, d, a, alpha)
    ct = cosd(theta); st = sind(theta);
    ca = cosd(alpha); sa = sind(alpha);
    T = [ct, -st*ca,  st*sa, a*ct;
         st,  ct*ca, -ct*sa, a*st;
          0,     sa,     ca,    d;
          0,      0,      0,    1];
end
