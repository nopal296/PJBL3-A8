%% Jalankan simulasi dan tampilkan hasil + metrik (sama dengan metrik percobaan nyata)
here = fileparts(mfilename('fullpath'));
if ~exist('OV','var'), OV = struct(); end
if isempty(fieldnames(OV)), build_pendulum_model(); else, build_pendulum_model(OV); end
out = sim('pendulum_v4_sim');
t   = out.x_mm.Time; x = out.x_mm.Data(:); th = out.th_deg.Data(:);
% duty & u berjalan pada waktu diskrit 5 ms -> samakan ke sumbu waktu t (zero-order hold)
du = interp1(out.duty.Time, out.duty.Data(:), t, 'previous', 0);
u  = interp1(out.u.Time,    out.u.Data(:),    t, 'previous', 0);
jatuh = find(abs(th)>35 | abs(x)>205,1);
if isempty(jatuh), T = t(end); ket = 'tahan sampai akhir'; else, T = t(jatuh); ket = 'jatuh / keluar rel'; end
k = t <= T;
duk = du(k); flips = sum(diff(sign(duk))~=0 & duk(1:end-1)~=0)/max(T,eps);
fprintf('Durasi balance: %.1f s (%s)\n',T,ket);
fprintf('theta rms %.2f deg | x maks %.1f mm | rata-rata x %+.1f mm | ganti tanda duty %.1f/s\n', ...
    rms(th(k)), max(abs(x(k))), mean(x(k)), flips);
figure('Name','Simulasi pendulum v4','Color','w');
subplot(3,1,1); plot(t,th,'LineWidth',1.2); ylabel('\theta [deg]'); grid on; yline(0,'--');
subplot(3,1,2); plot(t,x/10,'LineWidth',1.2); ylabel('x [cm]'); grid on; yline(0,'--');
subplot(3,1,3); plot(t,du,t,u,'LineWidth',1); ylabel('%'); legend('duty','u'); xlabel('t [s]'); grid on;

try, theme(gcf,'light'); catch, end
exportgraphics(gcf,fullfile(here,'hasil_simulasi.png'),'Resolution',130);
