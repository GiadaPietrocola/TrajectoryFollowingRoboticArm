function [t,q, q_act, dq, x, xd, error] = main
    close all
    clc

    FLAG.experiment = 0;    % if 0 kinematics simulation only without graphics
    FLAG.graphics = 1;      % if 1 without exp robot graphical rendering during movement
    
    % first run = position only
    % second run = position and orientation with constant orientation
    % third run = position and orientation with Ze pointing toward the center
    % fourth run = come back to home configuration

    FLAG.run = 1;

    if (FLAG.graphics==1 && FLAG.experiment == 0)
        robot = loadrobot('kinovaGen3','DataFormat','row','Gravity',[0 0 -9.81]);
    end

    addpath('functions_matlab/');
    tf = 45;                % final time
    Ts = 0.01;              % sampling time
    t  = 0:Ts:tf;           % time vector
    N  = length(t);         % number of points
    condJ = zeros(1,N);     % numero di condizionamento della matrice jacobiana


    % parameters
    a     = zeros(7,1);
    alpha = [pi/2 pi/2 pi/2 pi/2 pi/2 pi/2 0]';
    if FLAG.experiment
        fprintf('\n Kinova jaco2 7 links')
        d = [0.2755 0 -0.410 -0.0098 -0.3072 0 0.25]';
    else
        fprintf('\n Kinova gen3 7 links');
        d = [0.2848 -0.0054 -0.4208 0.0128 -0.3143 0 0.1674]';
    end

    theta = [77  -17 0  43 -94 77 71]'/180*pi; % approximated home configuration in DH
    DH = [a alpha d theta];
    n = size(DH,1);         % joint number
    q      = zeros(n,N);    % q(:,i) collects the joint position for t(i) in DH
    dq     = zeros(n,N);    % dq(:,i) collects the joint velocity for t(i) in DH
    q(:,1) = DH(:,4);       % initial configuration set in Dh definition

    % Selezione algoritmo di controllo
    flag_algorithm = 1;
    % 1 = Jacobian Inverse
    % 2 = Jacobian Transpose

    if FLAG.run==1
        % Guadagno K (sulla base dell'algoritmo scelto)
        if flag_algorithm == 1
            K=4*diag([10,10,10]);
        else  
            K=4*diag([8,8,8]);
        end    
    else
        % Guadagno K (sulla base dell'algoritmo scelto)
        if flag_algorithm == 1
            K=4*diag([10,10,10,5,5,5]);
        else  
            K=4*diag([10,10,10,6,6,6]);
        end
    end

    
    qd = zeros(n,N);        % Posizione desiderata nello spazio dei giunti
    dqd = zeros(n,N);       % Velocità desiderata nello spazio dei giunti
    xd=zeros(3,N);          % Posizione desiderata nello spazio operativo
    quatd=zeros(4,N);       % Orientamento desiderato
    x=zeros(3,N);           % Posizione effettiva
    quat=zeros(4,N);        % Quaternione orientamento

 
    T= DirectKinematics(DH); 

    fprintf('\n----------------------\n');
    if (FLAG.experiment == 1) 
        rosinit
        global q_app CB_init;
        q_app = zeros(7,1);
        CB_init = false;
        joint_vel_pub = rospublisher("/j2s7s300_driver/in/joint_velocity","kinova_msgs/JointVelocity");
        joint_vel_msg = rosmessage(joint_vel_pub);
        rossubscriber('/j2s7s300_driver/out/joint_state',@jointPositionCB,'sensor_msgs/JointState','DataFormat','struct');
        while (CB_init==false)
            pause(1);
        end
        fprintf('\n experiment started \n');
    else
        fprintf('\n simulation started \n');
    end
   
    % read real initial robot position
    if FLAG.experiment==1
        q_act(:,1) = mask_q_Jaco2DH(q_app);
        q(:,1) = q_act(:,1); 
    else 
        q_act(:,1) = q(:,1); 
    end
   
    t_posizione = 10;     % Tempo impiegato per arrivare alla posizione iniziale
    t_traiettoria = 20;   % Tempo impiegato per percorrere la traiettoria
    t_rientro = 10;       % Tempo impiegato per tornare alla posizione di home

    centro = [.3, -.2, .4]';              % Centro della circonferenza
    raggio = 0.1;                         % Raggio della circonferenza
    x_posizione= centro - [0 raggio 0]';  % Posizione da cui iniziare la traiettroia

    x(:,1)=T(1:3,4,n)';                               % Posizione iniziale dell'end effector
    quat(:,1)=Rot2Quat(T(1:3,1:3,n))';                % Orientamento iniziale dell'end effector
    Ri=T(1:3,1:3,n);                                  % Matrice di rotazione iniziale dell'end effector
    z_iniziale=T(1:3, 3, n);                          % Asse z iniziale dell'end effector

    q_home=[77  -17 0  43 -94 77 71]'/180*pi; % Angoli giunti in posizione home
    dq_c=[.3 .1 .04 .02 .3 .08 .7]';          % Velocità giunti

    %% main simulation/control loop
    for i=1:N
    tic

    if FLAG.run==1
        % Posizionamento iniziale verso x_posizione
        if t(i) < t_posizione      
            % Generazione traiettoria lineare
            lambda = trapezoidal(0, 1, 0.12, t_posizione, t(i)); 
            xd(:,i) = x_posizione * lambda + x(:,1) * (1 - lambda);
    
        % Traiettoria circolare  
        elseif t(i)<t_traiettoria+t_posizione
        
            % Tempo effettivo dall'inizio della traiettoria circolare
            t_eff = t(i) - t_posizione;
    
            % Angolo theta per il movimento circolare
            theta = trapezoidal(0, pi, .16, t_traiettoria, t_eff); 
        
            % Coordinate circolari
            xd(1,i) = x_posizione(1); % X resta fissa (circonferenza sul piano YZ)
            xd(2,i) = centro(2) - raggio * cos(theta); % Movimento lungo Y
            xd(3,i) = centro(3) + raggio * sin(theta); % Movimento lungo Z
      
        else
            
            % Calcolo del tempo effettivo per la fase di rientro
            t_eff= t(i)-t_posizione-t_traiettoria;
    
            % Inizializzazione della posizione di partenza per il rientro
            if(t_eff==0)
               x_start=T(1:3, 4, n);
            end

            lambda = trapezoidal(0, 1, .15, t_rientro, t_eff); 
            xd(:,i) = x(:,1) * lambda + x_start * (1 - lambda);
  
        end

    elseif FLAG.run==2

        quatd(:,i)=quat(:,1);

        % Posizionamento iniziale verso x_posizione
        if t(i) < t_posizione      
            % Generazione traiettoria lineare
            lambda = trapezoidal(0, 1, 0.12, t_posizione, t(i)); 
            xd(:,i) = x_posizione * lambda + x(:,1) * (1 - lambda);
    
        % Traiettoria circolare  
        elseif t(i)<t_traiettoria+t_posizione
        
            % Tempo effettivo dall'inizio della traiettoria circolare
            t_eff = t(i) - t_posizione;
    
            % Angolo theta per il movimento circolare
            theta = trapezoidal(0, pi, .16, t_traiettoria, t_eff); 
        
            % Coordinate circolari
            xd(1,i) = x_posizione(1); % X resta fissa (circonferenza sul piano YZ)
            xd(2,i) = centro(2) - raggio * cos(theta); % Movimento lungo Y
            xd(3,i) = centro(3) + raggio * sin(theta); % Movimento lungo Z
   
    
        else
            
            % Calcolo del tempo effettivo per la fase di rientro
            t_eff= t(i)-t_posizione-t_traiettoria;
    
            % Inizializzazione della posizione di partenza per il rientro
            if(t_eff==0)
               x_start=T(1:3, 4, n);
            end

            lambda = trapezoidal(0, 1, .15, t_rientro, t_eff); 
            xd(:,i) = x(:,1) * lambda + x_start * (1 - lambda);
  
        end
        elseif FLAG.run==3

        % Posizionamento iniziale verso x_posizione
        if t(i) < t_posizione      
            % Generazione traiettoria lineare
            lambda = trapezoidal(0, 1, 0.12, t_posizione, t(i)); 
            xd(:,i) = x_posizione * lambda + x(:,1) * (1 - lambda);
    
                        % Direzione finale verso il centro della circonferenza
            direzione_finale = centro - x_posizione;
            % Angolo tra il vettore iniziale z_iniziale e direzione_finale
            angolo_finale = acos(dot(z_iniziale, direzione_finale) / norm(direzione_finale));
    
            % Calcolo della rotazione progressiva tramite un profilo trapezoidale
            rot_angle = trapezoidal(0, angolo_finale, 0.25, t_posizione, t(i));
    
            % Ruota lungo l'asse determinato dal prodotto vettoriale tra
            % z_iniziale e direzione_finale per un angolo pari a rot_angle.
            Rz = Rot_axisangle(cross(z_iniziale, direzione_finale), rot_angle);
    
            % Applicare la rotazione Ri (matrice di rotazione iniziale) e la rotazione Rz
            quatd(:,i) = Rot2Quat(Rz * Ri)';  % Composizione delle rotazioni

        % Traiettoria circolare  
        elseif t(i)<t_traiettoria+t_posizione
        
            % Tempo effettivo dall'inizio della traiettoria circolare
            t_eff = t(i) - t_posizione;
    
            % Angolo theta per il movimento circolare
            theta = trapezoidal(0, pi, .16, t_traiettoria, t_eff); 
        
            % Coordinate circolari
            xd(1,i) = x_posizione(1); % X resta fissa (circonferenza sul piano YZ)
            xd(2,i) = centro(2) - raggio * cos(theta); % Movimento lungo Y
            xd(3,i) = centro(3) + raggio * sin(theta); % Movimento lungo Z
   
            % Orientamento verso il centro della circonferenza
            direzione = centro - xd(:,i); 
            direzione = direzione / norm(direzione);
    
            % Ruota l'orientamento iniziale (z_iniziale) verso la direzione calcolata.
            Rz = Rot_axisangle(cross(z_iniziale, direzione), acos(dot(z_iniziale, direzione)));
            quatd(:,i) = Rot2Quat(Rz*Ri)'; % Aggiorna orientamento desiderato
    
        else
            
            % Calcolo del tempo effettivo per la fase di rientro
            t_eff= t(i)-t_posizione-t_traiettoria;
    
            % Inizializzazione della posizione di partenza per il rientro
            if(t_eff==0)
               x_start=T(1:3, 4, n);
               quat_start=Rot2Quat(T(1:3,1:3,n));
            end

            lambda = trapezoidal(0, 1, .15, t_rientro, t_eff); 
            xd(:,i) = x(:,1) * lambda + x_start * (1 - lambda);
  
            quatd(:,i)=quat(:,1)*lambda+quat_start*(1-lambda);
        end
    elseif FLAG.run == 4
        % Posizionamento iniziale verso x_posizione
        if t(i) < t_posizione
            
            % Generazione traiettoria lineare
            lambda = trapezoidal(0, 1, 0.12, t_posizione, t(i)); 
            xd(:,i) = x_posizione * lambda + x(:,1) * (1 - lambda);
    
            % Direzione finale verso il centro della circonferenza
            direzione_finale = centro - x_posizione;
            % Angolo tra il vettore iniziale z_iniziale e direzione_finale
            angolo_finale = acos(dot(z_iniziale, direzione_finale) / norm(direzione_finale));
    
            % Calcolo della rotazione progressiva tramite un profilo trapezoidale
            rot_angle = trapezoidal(0, angolo_finale, 0.25, t_posizione, t(i));
    
            % Ruota lungo l'asse determinato dal prodotto vettoriale tra
            % z_iniziale e direzione_finale per un angolo pari a rot_angle.
            Rz = Rot_axisangle(cross(z_iniziale, direzione_finale), rot_angle);
    
            % Applicare la rotazione Ri (matrice di rotazione iniziale) e la rotazione Rz
            quatd(:,i) = Rot2Quat(Rz * Ri)';  % Composizione delle rotazioni
    
        % Traiettoria circolare  
        elseif t(i)<t_traiettoria+t_posizione
        
            % Tempo effettivo dall'inizio della traiettoria circolare
            t_eff = t(i) - t_posizione;
    
            % Angolo theta per il movimento circolare
            theta = trapezoidal(0, pi, .16, t_traiettoria, t_eff); 
        
            % Coordinate circolari
            xd(1,i) = x_posizione(1); % X resta fissa (circonferenza sul piano YZ)
            xd(2,i) = centro(2) - raggio * cos(theta); % Movimento lungo Y
            xd(3,i) = centro(3) + raggio * sin(theta); % Movimento lungo Z
    
            % Orientamento verso il centro della circonferenza
            direzione = centro - xd(:,i); 
            direzione = direzione / norm(direzione);
    
            % Ruota l'orientamento iniziale (z_iniziale) verso la direzione calcolata.
            Rz = Rot_axisangle(cross(z_iniziale, direzione), acos(dot(z_iniziale, direzione)));
            quatd(:,i) = Rot2Quat(Rz*Ri)'; % Aggiorna orientamento desiderato
    
        else
            
            % Calcolo del tempo effettivo per la fase di rientro
            t_eff= t(i)-t_posizione-t_traiettoria;
    
            % Inizializzazione dei giunti di partenza per il rientro
            if(t_eff==0)
               q_iniziale=q(:,i);
            end
    
            [qd(:,i),dqd(:,i)]=trapezoidal(q_iniziale,q_home,dq_c,t_rientro,t_eff);

            % Per il grafico sull'errore di posizione
            DH_des=DH;
            DH_des(:,4) = qd(:,i);  
            T_des= DirectKinematics(DH_des); 
            xd(:,i) = T_des(1:3,4,n)';
        end
    end

    DH(:,4) = q(:,i);  % Aggiorna theta con gli angoli attuali
    T= DirectKinematics(DH);  % Matrice di trasformazione

    x(:,i)=T(1:3,4,n)';  % Coordinate x,y,z dell'organo terminale 
    quat(:,i)=Rot2Quat(T(1:3,1:3,n))';  % Quaternione orientamento dell'organo terminale

    J=Jacobian(DH);
    condJ(i) = cond(J);
    error_pos(:,i)=xd(:,i)-x(:,i);                        % Errore di posizione
    error_quat(:,i)=QuatError(quatd(:,i),quat(:,i));      % Errore di orientamento
  
    if FLAG.run==1
        error(:,i)=error_pos(:,i);
        J = J(1:3, :);
    else
        error(:,i)=[error_pos(:,i);error_quat(:,i)];               % Errore
    end

    if FLAG.run==4
                        % Algoritmo di controllo
        if flag_algorithm==1 && t(i)<t_posizione+t_traiettoria
            dq(:,i)=pinv(J)*K*(error(:,i));
        elseif flag_algorithm==2 && t(i)<t_posizione+t_traiettoria
            dq(:,i)=J'*K*(error(:,i));
        else
            dq(:,i)=dqd(:,i);  
        end
    else
                % Algoritmo di controllo
        if flag_algorithm==1
            dq(:,i)=pinv(J)*K*(error(:,i));
        elseif flag_algorithm==2
            dq(:,i)=J'*K*(error(:,i));  
        end
        
    end
    % Aggiornamento dello stato q
    if i<N
        q(:,i+1)=q(:,i)+Ts*dq(:,i);  % Integrazione
    end

        %% send to/read from real robot
        if FLAG.experiment==1
            Send2RealRobot(dq(:,i),joint_vel_pub,joint_vel_msg);
            if i<N
                q_act(:,i+1) = mask_q_Jaco2DH(q_app);
                %q(:,i+1) = q_act(:,i+1);
                q(:,i+1) = q(:,i) + Ts*dq(:,i);
            end
        else
            if i<N
                q(:,i+1) = q(:,i) + Ts*dq(:,i);
            end
        end

        flag_trajectory=false;

        %% graphics
        if (FLAG.graphics==1 && FLAG.experiment == 0 && mod(t(i),1)==0)
           %MyGraphics(robot,q(:,i),t(i));

            if(flag_trajectory)
                plot3(x(1,1:i),x(2,1:i),x(3,1:i),'r');
                hold on;
                plot3(xd(1,1:i),xd(2,1:i),xd(3,1:i),'b');
            
                frame_origin = T(1:3, 4, n); % Origine della terna dell'end-effector
                x_axis = frame_origin + 0.05 * T(1:3, 1, n); % Asse x locale
                y_axis = frame_origin + 0.05 * T(1:3, 2, n); % Asse y locale
                z_axis = frame_origin + 0.05 * T(1:3, 3, n); % Asse z locale

                % Plotta gli assi locali
                plot3([frame_origin(1), x_axis(1)], [frame_origin(2), x_axis(2)], [frame_origin(3), x_axis(3)], 'r', 'LineWidth', 1.5); % Asse x
                plot3([frame_origin(1), y_axis(1)], [frame_origin(2), y_axis(2)], [frame_origin(3), y_axis(3)], 'g', 'LineWidth', 1.5); % Asse y
                plot3([frame_origin(1), z_axis(1)], [frame_origin(2), z_axis(2)], [frame_origin(3), z_axis(3)], 'b', 'LineWidth', 1.5); % Asse z

                plot3([xd(1, i), centro(1)], [xd(2, i), centro(2)], [xd(3, i), centro(3)], 'k--', 'LineWidth', 1.5);

                % Impostazioni del grafico
                axis equal;
                view(45, 35);
                drawnow;
                hold off;
            end
        end
    
        elapsed = toc;
        if (FLAG.experiment == 1)
            pause(0.01-elapsed);
        end
    end

    rosshutdown
 % figure, plot(t,condJ)
    % post simulation/experiment graphics
    fprintf('\n plot...')
    figure
        subplot(221)
            %plot(t,q_act)
            plot(t,q)
            title("Joint Positions")
            legend("1","2","3","4","5","6","7")
            ylabel("[rad]")
            grid on 
        subplot(222)
            plot(t,dq)
            title("Joint velocities")
            legend("1","2","3","4","5","6","7")
            ylabel("[rad/s]")
            grid on 
        subplot(223)
            %plot(t,error_pos)
            plot(t,error(1:3,:))
            title("Position error")
            xlabel("time [s]")
            ylabel("[m]")
            grid on
        subplot(224)
            plot(t,error_quat)
            %plot(t,error(4:6,:))
            title("Orientation error")
            xlabel("time [s]")
            ylabel("[-]")
            grid on
end

function [] = jointPositionCB(handle,msg)

    global q_app;
    global  CB_init;

    q_app(1) = msg.Position(1);
    q_app(2) = msg.Position(2);
    q_app(3) = msg.Position(3);
    q_app(4) = msg.Position(4);
    q_app(5) = msg.Position(5);
    q_app(6) = msg.Position(6);
    q_app(7) = msg.Position(7);

    CB_init = true;

end


% graphical rendering in real-time
% to be improved ???
function MyGraphics(robot,q,t)

    % DH -> Kinova conversion
    q_gen = mask_q_DH2Gen(q);
    % show
    show(robot,q_gen,'PreservePlot',true,'Frames','off');
    axis([-.6 .6 -.6 .6 0 1]),view(45,35),text(.5,.5,.5,['t = ' num2str(t) ' s'])
    hold off;drawnow
end

% % read joint positions from the real robot
function q_act = ReadJointPos(joint_position_sub)

    % q_act = ??? instructions to read ???
    [msg2,status,statustext] = receive(joint_position_sub);
    q_act(1) = msg2.Position(1);
    q_act(2) = msg2.Position(2);
    q_act(3) = msg2.Position(3);
    q_act(4) = msg2.Position(4);
    q_act(5) = msg2.Position(5);
    q_act(6) = msg2.Position(6);
    q_act(7) = msg2.Position(7);
    q_act = mask_q_Gen2DH(q_act);% check if same mask ???

end

% send joint positions from the real robot
function Send2RealRobot(dq,joint_vel_pub,joint_vel_msg)
    %q = mask_q_DH2Gen(q);
    % send q to low level controller
    dq = rad2deg(dq);
    joint_vel_msg.Joint1 =  -dq(1);
    joint_vel_msg.Joint2 =  dq(2);
    joint_vel_msg.Joint3 =  dq(3);
    joint_vel_msg.Joint4 =  dq(4);
    joint_vel_msg.Joint5 =  dq(5);
    joint_vel_msg.Joint6 =  dq(6);
    joint_vel_msg.Joint7 =  -dq(7);
    send(joint_vel_pub,joint_vel_msg);
end


function R = Rot_axisangle(r,theta)
%
% Rotation matrix assigned axis-angle
%
% function R = Rot_axisangle(r,theta)
%
% input:
%       r		dim 3x1     axis of rotation
%       theta   dim 1x1     angle of rotatRotion
%
% output:
%       R       dim 3x3     Rotation matrix
%
% Gianluca Antonelli - Introduction to robotics/Sistemi robotici, 2022/2023

r = r/norm(r);

ct = cos(theta);
st = sin(theta);
uct = 1-ct;
rx = r(1);
ry = r(2);
rz = r(3);

R(1,1) = rx^2*uct+ct;
R(1,2) = rx*ry*uct-rz*st;
R(1,3) = rx*rz*uct+ry*st;
R(2,1) = rx*ry*uct+rz*st;
R(2,2) = ry^2*uct+ct;
R(2,3) = ry*rz*uct-rx*st;
R(3,1) = rx*rz*uct-ry*st;
R(3,2) = ry*rz*uct+rx*st;
R(3,3) = rz^2*uct+ct;

end
