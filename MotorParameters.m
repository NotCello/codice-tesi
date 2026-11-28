Vin = 12;           %V
PWMVmax = 3.3;      %V
PWMValue = 3.3;     %V
PWMFreq = 1000;     %Hz

La = 180 * 10^-6;   %H
Ra = 4.09;          %Ohm

%Simscape model
TorqueConstant = 16;        %mNm/A
SpeedConstant = 595;        %min^-1/V
RotorInertia = 3.8;         %gcm^2
FrictionCoefficient = 0.28; %mNm
MechTimeConstant = 6;       %ms
BackEMFConstant = 1.68*10^-3;      %V/min^-1

%Simulink model
J = RotorInertia / (10^3*100^2);    %KgM^2
Kt = TorqueConstant * 10^-3;         %Nm/A
b1 = (Km^2)/Ra;     %Nm^2/OhmA^2
b = J / (MechTimeConstant*10^-3);
Ke=BackEMFConstant;


RadToRpm = 60/(2*pi);
RpmToRad = (2*pi)/60;
RadToTurn = (180/pi) / (360);
TurnToRad = 1/RadToTurn;
Gear = 152;

Cr = 0;

Isat = 12;

Ts = 10^-5;

TauPos = 0.001;
Tauw = TauPos/8;
Taui = Tauw/8;

%Current regolator
Kpi = La/Taui;
Tii = La/Ra;
VoltageSat = 12;

%Speed regulator
Taum = MechTimeConstant * 10^-3;
Kpw = J/(Tauw*Kt);
Tiw = Taum;
CurrentSat = 0.5;

%Pos Regulator
KdPos = Taum;
KpPos = 1/TauPos;
SpeedSat = 6500 * RpmToRad;


%Equation 
s = tf('s');

Ele_Cont = 1/(Ra + s*La);
Mec_Cont = 1/(b + s*J);

Ele_Disc = c2d(Ele_Cont, Ts, 'tustine');
Mec_Disc = c2d(Mec_Cont, Ts, 'tustine');

[NumEle, DenEle] = tfdata(Ele_Disc, 'v');
[NumMec, DenMec] = tfdata(Mec_Disc, 'v');

Motor_Cont = Km/((J*s + b)*(La*s + Ra)+Km^2);
Motor_Disc = c2d(Motor_Cont, Ts, 'tustine');
[NumMotor, DenMotor] = tfdata(Motor_Disc, 'v');

Ri = 1;
Rw = 1;
Rteta = 1;
Regol=(Kpi/Tii)*((1+Tii*s)/s);
Z=c2d(Regol, Ts, 'Tustin');
fprintf("\nRegolatore corrente discretizzato")
zpk(Z)

Regol2=(Kpw/Tiw)*((1+Tiw*s)/s);
Z=c2d(Regol2, Ts, 'Tustin');
fprintf("\nRegolatore theta discretizzato")
zpk(Z)

Regol3=(KpPos*(1+KdPos*s));
Z=c2d(Regol3, Ts, 'Tustin');
fprintf("\nRegolatore pos discretizzato")
zpk(Z)

Gi=1/(Ra+s*La);
figure(1)
rlocus(Gi);
figure(2)
step(Gi)
Ri=Kpi/Tii*((1+Tii*s)/s);

Gei=Ri*Gi;
figure(3)
rlocus(Gei);
figure(4)
step(Gei);