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
Km = TorqueConstant * 10^-3;         %Nm/A torquee constant
b1 = (Km^2)/Ra;     %Nm^2/OhmA^2
b = J / (MechTimeConstant*10^-3);
Ki = 0.062; %A/mNm current costant
Ke=1.68; %mV/min^-1 backemf constant



RadToRpm = 60/(2*pi);
RpmToRad = (2*pi)/60;
RadToTurn = (180/pi) / (360);
TurnToRad = 1/RadToTurn;
Gear = 152;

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
Kpw = J/(Tauw*Km);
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