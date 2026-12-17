ts = 0.002;       

% Motor
Rm = 7.5;              
kt = 0.042;          
km = 0.042;          

% Rotary arm
mr = 0.095;           
r  = 0.085;            
br = 1.0e-3;           
Jr = (mr*r^2)/3           

% Pendulum
mp = 0.024;            
Lp = 0.129;            
bp = 5.0e-5;           
l  = Lp/2                
Jp = mp*Lp^2/3                
g  = 9.81;             

M = [Jr+mp*r^2 -mp*l*r;
     mp*l*r -Jp];

F = [0 0 km*kt/(-Rm)-br 0;
     0 -mp*g*l 0 bp];

G = [kt/Rm;
     0];

Cc = [1 0 0 0; 0 1 0 0];
Dc = [0; 0];

Ac = [0 0 1 0; 0 0 0 1; M\F];
Bc = [0; 0; M\G];

Ad = eye(4) + ts*(Ac);
Bd = ts*(Bc);
Cd = Cc;
Dd = Dc;

format short g
disp('Ac ='), disp(Ac)
disp('Bc ='), disp(Bc)
disp('Ad ='), disp(Ad)
disp('Bd ='), disp(Bd)

fprintf('Ad(3,2) = %.4f  (brief: 0.1103)\n', Ad(3,2));
fprintf('Bd(3,1) = %.4f  (brief: 0.0412)\n', Bd(3,1));

save('pendulum_matrices.mat', 'Ac','Bc','Cc','Dc','Ad','Bd','Cd','Dd','ts');
