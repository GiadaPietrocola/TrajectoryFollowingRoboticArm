echo on
% Sample file to use the Matlab "show" command for a graphical rendering
% of the Kinova Gen3 robot
% Matlab uses DH2 while in the class we use DH1, a mask is introduced.
% command show: Do not use the option 'frames' with 'on' since it shows DH2 frames
echo off

FLAG.debug = 0;

addpath('../functions_matlab/');

a     = [0 0 0 0 0 0 0]';
alpha = [pi/2 pi/2 pi/2 pi/2 pi/2 pi/2 0]';
d     = [0.2848 -0.0054 -0.4208 0.0128 -0.3143 0 0.1674]';
%theta = [pi/2 0 0 pi 0 0 0]'; % vertical
theta = [77  -17 0  43 -94 77 71]'/180*pi; % approximated home configuration
%theta = [pi/4 pi/8 pi/3 pi/2 pi/8 0 pi/12]'; % 
DH = [a alpha d theta];

robot = loadrobot('kinovaGen3','DataFormat','row','Gravity',[0 0 -9.81]);

% mask DH2Gen
q_Gen = mask_q_DH2Gen(theta);

if FLAG.debug==0
    show(robot,q_Gen,'PreservePlot',true,'Frames','off');
    axis([-.5 .5 -.5 .5 -.1 1])
    view(45,35)
    title('use of show')
else
    subplot(131)
    show(robot,q_Gen,'PreservePlot',true,'Frames','off');
    axis([-.6 .6 -.6 .6 -.1 1])
    view(45,35)
    title('use of show')
    
    subplot(132)
    DrawRobot(DH(1:7,:))
    view(45,35)
    title('use of DrawRobot')
    
    subplot(133)
    show(robot,q_Gen,'PreservePlot',true,'Frames','on');
    DrawRobot(DH(1:7,:))
    view(45,35)
    title('show vs DrawRobot')
end