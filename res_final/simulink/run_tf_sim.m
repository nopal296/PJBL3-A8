%% Jalankan model versi transfer function dan bandingkan dengan model nonlinear
here = fileparts(mfilename('fullpath'));
build_tf_model();  o1 = sim('pendulum_tf_sim');
build_pendulum_model(); o2 = sim('pendulum_v4_sim');
function [t,x,th,du] = ambil(o)
t = o.x_mm.Time; x = o.x_mm.Data(:); th = o.th_deg.Data(:);
du = interp1(o.duty.Time, o.duty.Data(:), t, 'previous', 0);
end
[t1,x1,th1,d1] = ambil(o1); [t2,x2,th2,d2] = ambil(o2);
nama = {'Transfer function (linear)','Nonlinear (cart-pole + gesekan)'};
for q = 1:2
    if q==1, t=t1;x=x1;th=th1;du=d1; else, t=t2;x=x2;th=th2;du=d2; end
    j = find(abs(th)>35 | abs(x)>205,1); if isempty(j), T=t(end); else, T=t(j); end
    k = t<=T; duk = du(k); fl = sum(diff(sign(duk))~=0 & duk(1:end-1)~=0)/max(T,eps);
    fprintf('%-34s: %.1f s | theta rms %.2f deg | x maks %.1f mm | ganti tanda duty %.1f/s\n',nama{q},T,rms(th(k)),max(abs(x(k))),fl);
end
figure('Name','TF vs nonlinear','Color','w');
subplot(2,1,1); plot(t1,th1,t2,th2); ylabel('\theta [deg]'); legend(nama); grid on;
subplot(2,1,2); plot(t1,x1/10,t2,x2/10); ylabel('x [cm]'); xlabel('t [s]'); grid on;
try, theme(gcf,'light'); catch, end
exportgraphics(gcf,fullfile(here,'hasil_tf_vs_nonlinear.png'),'Resolution',130);
