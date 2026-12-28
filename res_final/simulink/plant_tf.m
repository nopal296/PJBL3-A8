%% Transfer function plant hasil linearisasi (butuh Control System Toolbox)
%  Langkah turunan lengkap: lihat README_simulink.md
here = fileparts(mfilename('fullpath')); run(fullfile(here,'pendulum_params.m'));
Mt   = M_cart + m_rod;                 % massa total yang digerakkan motor
Kmot = 1/Kv;                           % [m/s per %]  gain statis motor+cart (di atas dead-band)
tau  = Mt/(Kf*Kv);                     % [s]          konstanta waktu orde 1
Jt   = J_rod + m_rod*l_com^2;
G_motor = tf(Kmot,[tau 1]);            % duty efektif [%] -> kecepatan cart [m/s]
G_pole  = tf(-m_rod*l_com,[Jt b_rod -m_rod*g*l_com]);   % percepatan cart [m/s^2] -> sudut [rad]
G_dtheta = G_pole * tf([1 0],1) * G_motor;              % duty -> theta (orde 3, ada kutub tak stabil)
fprintf('Motor+cart : K = %.4f m/s per %%, tau = %.3f s\n',Kmot,tau);
fprintf('Kutub batang: %s rad/s (satu kutub positif = tak stabil)\n',mat2str(pole(G_pole).',4));
disp('G_motor ='); G_motor, disp('G_pole ='); G_pole
figure('Name','TF plant','Color','w');
subplot(2,2,1); step(G_motor*50, 1.5); title('Motor+cart: step duty efektif 50%'); ylabel('v [m/s]'); grid on;
subplot(2,2,2); pzmap(G_pole); title('Pole-zero batang'); grid on;
subplot(2,2,3); bode(G_motor); title('Bode motor+cart'); grid on;
subplot(2,2,4); bode(G_pole); title('Bode batang (acc -> theta)'); grid on;
try, theme(gcf,'light'); catch, end
exportgraphics(gcf,fullfile(here,'hasil_tf_plant.png'),'Resolution',130);
