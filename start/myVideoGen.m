echo on
% Sample file to use the Matlab "show" command for a graphical rendering
% of the Kinova Gen3 robot
% Matlab uses DH2 while in the class we use DH1, a mask is introduced.
% command show: Do not use the option 'frames' with 'on' since it shows DH2 frames
echo off

addpath('../functions_matlab/');

a     = [0 0 0 0 0 0 0]';
alpha = [pi/2 pi/2 pi/2 pi/2 pi/2 pi/2 0]';
d     = [0.2848 -0.0054 -0.4208 0.0128 -0.3143 0 0.1674]';
%theta = [pi/2 0 0 pi 0 0 0]'; % vertical
theta = [0 pi/8 0 pi/2 pi/8 -pi/6 -pi/4]'; % 
DH = [a alpha d theta];

robot = loadrobot('kinovaGen3','DataFormat','row','Gravity',[0 0 -9.81]);

% mask DH2Gen
q_Gen = mask_q_DH2Gen(theta);

% dati animazione
hf = figure(1);
set(hf,'Position',[100 50 1000 750]);
FileName  = ['sim_video' datestr(now,'yyyy-mm-dd-HH-MM') '.avi'];
myvideo = VideoWriter(FileName);
myvideo.Quality = 50;
myvideo.FrameRate = 10;
open(myvideo);


for i=1:100
    show(robot,q_Gen,'PreservePlot',true,'Frames','off');
    axis([-.6 .6 -.6 .6 -.1 1])
    view(45,35)
    writeVideo(myvideo, getframe(gcf));
    hold off;
    % move a little bit the joints
    q_Gen(1)=q_Gen(1)-2/180*pi;
    q_Gen(2)=q_Gen(2)-.5/180*pi;
    q_Gen(4)=q_Gen(4)+.5/180*pi;
    q_Gen(7)=q_Gen(7)-1/180*pi;
end

close(myvideo);
fprintf('\n The video %s has been created \n', FileName)