% inverse kinematics gen3
%
% Robotic systems practice: differential kinematic inversion
%
% Gianluca Antonelli - Introduction to robotics/Sistemi robotici, 2023/2024

% clean workspace
clear
close all
clc

addpath('../functions_matlab/');

% DH table initialization
fprintf('\n Kinova Gen3 7 links \n')
% parameters
a     = [0 0 0 0 0 0 0]';
alpha = [pi/2 pi/2 pi/2 pi/2 pi/2 pi/2 0]';
d     = [0.2848 -0.0054 -0.4208 0.0128 -0.3143 0 0.1674]';
%theta = [pi/2 0 0 pi 0 0 0]'; % vertical
theta = [0 pi/8 0 pi/2 pi/8 -pi/6 -pi/4]'; % 
DH = [a alpha d theta];

robot = loadrobot('kinovaGen3','DataFormat','row','Gravity',[0 0 -9.81]);

algorithm = 'inverse';%'transpose';

if strcmp(algorithm,'inverse')
    K = diag([10*[1 1 1], 10*[1 1 1]]);
    fprintf('\n algorithm: inverse of the jacobian \n')
else
    K = diag([50*[1 1 1], 30*[1 1 1]]);
    fprintf('\n algorithm: transpose of the jacobian \n')
end

% inizialite simulation variables
tf = 2;
Ts = 1e-2;
n = 7;
t = 0:Ts:tf;
N = length(t);
xd  = zeros(3,N);
x   = zeros(3,N);
q   = zeros(n,N);
q(:,1) = [0 pi/8 0 pi/2 pi/8 -pi/6 -pi/4]'; % 
dq  = zeros(n,N);
quat = zeros(4,N);
quat_d = zeros(4,N);
error_pos = zeros(3,N);
error_quat = zeros(3,N);
error = zeros(6,N);
condJ = zeros(1,N);

for i=1:N
    % desired task trajectory
    xd(:,i) = [0.2 -0.15 .8]';
    %xd(:,i) = [0.2 1.15 1]';
    quat_d(:,i) = [0 0 0 1]';
    % direct kinematics
    DH(:,4) = q(:,i);
    T = DirectKinematics(DH);
    x(:,i) = T(1:3,4,n);
    quat(:,i) = Rot2Quat(T(1:3,1:3,n));
    % Jacobian
    J = Jacobian(DH);
    condJ(i) = cond(J);
    % Inverse kinematics algorithm
    error_pos(:,i) = xd(:,i) - x(:,i);
    error_quat(:,i) = QuatError(quat_d(:,i),quat(:,i));
    error(:,i) = [error_pos(:,i);error_quat(:,i)];
        
    if strcmp(algorithm,'transpose')
        dq(:,i) = J'*K*error(:,i);
    else
        dq(:,i) = pinv_damped(J,eye(n))*K*error(:,i);
        %dq(:,i) = pinv(J)*K*error(:,i);
    end
    if i<N
        q(:,i+1) = q(:,i) + Ts*dq(:,i);
    end
    % mask DH2Gen
    q_gen = mask_q_DH2Gen(q(:,i));
    show(robot,q_gen,'PreservePlot',true,'Frames','off');hold on
    plot3(x(1,1:i),x(2,1:i),x(3,1:i),'color',[1 .5 0])
    axis([-.6 .6 -.6 .6 0 1])
    view(45,35)
    hold off;drawnow
end


figure
subplot(231)
plot(t,q),grid
ylabel('q [rad]')
subplot(234)
plot(t,dq),grid
ylabel('dq [rad/s]')
subplot(232)
plot(t,error(1:3,:)),grid
ylabel('p err [m]')
subplot(235)
plot(t,error(4:6,:)),grid
ylabel('o err [-]')
xlabel('time [s]')
subplot(233)
plot(t,condJ),grid
ylabel('cond J')
xlabel('time [s]')

figure
hold on
DH(:,4) = q(:,1);
DrawRobot(DH);
DH(:,4) = q(:,N);
DrawRobot(DH);

