%% PARAMETER SIMULASI INVERTED PENDULUM v4  (jalankan sebelum membuka model)
% Sumber nilai:
%   [UKUR]  diukur dari percobaan pada alat ini
%   [FW]    disalin dari firmware src/main.cpp
%   [EST]   ESTIMASI, belum diukur -> ganti dengan data alat Anda
P = struct();

%% ---- Waktu ----
Ts      = 0.005;          % [FW] periode kendali 200 Hz
Tstep   = 0.0005;         % langkah solver (fixed-step ode4)
Tsim    = 30;             % lama simulasi [s]

%% ---- Cart + motor ----
M_cart  = 0.80;           % [EST] massa cart + belt + rotor ekivalen [kg]
Kf      = 0.07;           % [EST/TUNE] gaya per 1% duty [N/%] (12 V). Diatur agar kondisi 'nyaris stabil' mirip percobaan
Kv      = 70;             % [UKUR] back-emf + gesekan viskos [%/(m/s)]  (48% -> ~230 mm/s)
dc      = 32;             % [UKUR] gesekan kinetik rel ekivalen duty [%]  (30% mandek)
ds      = 36;             % [UKUR] gesekan statik [%]  (>=36-40% baru lancar)
vs      = 0.02;           % lebar transisi Stribeck [m/s]
ve      = 0.002;          % lebar tanh gesekan (halus di v=0) [m/s]
k_ctr   = 0.10;           % [EST] gesekan tambahan di +-3 cm sekitar tengah rel (terukur lebih tinggi)
w_ctr   = 0.03;           % lebar zona tengah [m]
x_rail  = 0.225;          % [UKUR] setengah panjang rel [m] (rel +-22.5 cm)

%% ---- Batang (pendulum) ----
m_rod   = 0.12;           % [EST] massa batang + beban [kg]
l_com   = 0.20;           % [EST] jarak pivot ke pusat massa [m]
J_rod   = m_rod*(2*l_com)^2/12;   % [EST] inersia terhadap pusat massa (batang homogen)
b_rod   = 5e-4;           % [EST] redaman pivot [N m s/rad]
g       = 9.81;

%% ---- Sensor ----
th_quant = 0.09;          % [FW] resolusi ADC 12-bit: 0.8 mV / 8.9 mV/deg  [deg]
th_noise = 0.05;          % [EST] derau sudut (rms) [deg]
x_quant  = 0.1075;        % [UKUR] mm per count encoder
DEG_PER_MV = 180/(2523-927);   % [FW]

%% ---- Kendali (sama dengan firmware) ----
Kp = 6; Ki = 0.5; Kd = 0.8; Kxp = 0.1; Kxi = 0; Kxd = 0.1;   % [FW] gain bawaan
F_TH = 35; F_W = 12; F_V = 10;        % [FW] Hz
aT = Ts/(Ts+1/(2*pi*F_TH));
aW = Ts/(Ts+1/(2*pi*F_W));
aV = Ts/(Ts+1/(2*pi*F_V));
DB = 40; DB_SOFT = 5; POS_DEAD = 10;  % [FW] % , % , mm
U_MAX = 70; I_MAX = 30;               % [FW]
FALL_DEG = 35;                        % [FW]
XLIM_MM  = 225 - 20;                  % [FW] setengah rel - MARGIN_REL [mm]

%% ---- Skenario ----
th0_deg   = 2.0;          % sudut awal [deg] (batang dilepas sedikit miring)
xref_mm   = 0;            % setpoint posisi [mm]
Fd_amp    = 0.0;          % dorongan gangguan pada cart [N]  (0 = tanpa gangguan)
Fd_time   = 10;           % saat gangguan [s]
Fd_width  = 0.1;          % lama gangguan [s]

%% ---- Vektor yang dikirim ke blok ----
PLANT = [M_cart m_rod l_com J_rod b_rod g Kf Kv dc ds vs ve k_ctr w_ctr];
GAIN  = [Kp Ki Kd Kxp Kxi Kxd];
CFG   = [Ts aT aW aV DB DB_SOFT POS_DEAD U_MAX I_MAX FALL_DEG XLIM_MM];
