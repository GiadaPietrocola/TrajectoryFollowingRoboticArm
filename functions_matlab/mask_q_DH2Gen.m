%----------------------------------%
%                                  %
%   Mask JointPosition DH2Gen     %
%                                  %
%----------------------------------%

function q_Gen = mask_q_DH2Gen(q)
   
    q_Gen(1) = - q(1) + pi;
    q_Gen(2) = q(2);
    q_Gen(3) = q(3);
    q_Gen(4) = - q(4) + pi;
    q_Gen(5) = q(5);
    q_Gen(6) = q(6);
    q_Gen(7) = - q(7) - pi/2;

end
