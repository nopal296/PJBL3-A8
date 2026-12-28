function build_tf_model(ov)
% Model Simulink versi TRANSFER FUNCTION / state-space linear:
%   duty -> Dead Zone (gesekan rel) -> motor orde 1 -> kecepatan; batang = linearisasi orde 2
here = fileparts(mfilename('fullpath'));
run(fullfile(here,'pendulum_params.m'));
if nargin > 0
    f = fieldnames(ov); for i = 1:numel(f), eval([f{i} ' = ov.' f{i} ';']); end
    aT = Ts/(Ts+1/(2*pi*F_TH)); aW = Ts/(Ts+1/(2*pi*F_W)); aV = Ts/(Ts+1/(2*pi*F_V));
    GAIN = [Kp Ki Kd Kxp Kxi Kxd];
    CFG  = [Ts aT aW aV DB DB_SOFT POS_DEAD U_MAX I_MAX FALL_DEG XLIM_MM];
end
% ---- koefisien linear (lihat README_simulink.md) ----
Mt = M_cart + m_rod; Kmot = 1/Kv; tau = Mt/(Kf*Kv); Jt = J_rod + m_rod*l_com^2;
Am = -1/tau; Bm = Kmot/tau; Cm = [1; -1/tau]; Dm = [0; Kmot/tau];   % keluaran: [v ; xdd]
Ap = [0 1; m_rod*g*l_com/Jt, -b_rod/Jt]; Bp = [0; -m_rod*l_com/Jt]; Cp = [1 0]; Dp = 0;
x0p = [th0_deg*pi/180; 0];
for n = {'Am','Bm','Cm','Dm','Ap','Bp','Cp','Dp','x0p','dc','GAIN','CFG','xref_mm','Ts','Tsim','Tstep','th_quant','th_noise','x_quant','Fd_amp','Fd_time','Fd_width','Kmot','Kf'}
    assignin('base',n{1},eval(n{1}));
end
mdl = 'pendulum_tf_sim';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl); open_system(mdl);
set_param(mdl,'Solver','ode4','SolverType','Fixed-step','FixedStep','Tstep','StopTime','Tsim');
add = @(lib,name,pos,varargin) add_block(lib,[mdl '/' name],'Position',pos,varargin{:});
ln  = @(a,b) add_line(mdl,a,b,'autorouting','smart');

add('simulink/Discontinuities/Dead Zone','Dead zone gesekan rel',[260 120 320 160],'LowerValue','-dc','UpperValue','dc');
add('simulink/Continuous/State-Space','Motor+cart orde 1',[360 110 470 170],'A','Am','B','Bm','C','Cm','D','Dm','X0','0');
add('simulink/Signal Routing/Demux','Demux [v xdd]',[500 120 505 160],'Outputs','2');
add('simulink/Continuous/Integrator','x = int(v)',[560 110 600 140],'InitialCondition','0');
add('simulink/Continuous/State-Space','Batang linear (theta)',[560 190 680 250],'A','Ap','B','Bp','C','Cp','D','Dp','X0','x0p');
add('simulink/Math Operations/Gain','rad->deg',[720 200 770 230],'Gain','180/pi');
add('simulink/Math Operations/Gain','m->mm',[640 110 690 140],'Gain','1000');
add('simulink/Sources/Random Number','Derau pot [deg]',[720 270 790 300],'Variance','th_noise^2','SampleTime','Ts');
add('simulink/Math Operations/Sum','Sum_noise',[810 205 830 225],'Inputs','++');
add('simulink/Discontinuities/Quantizer','ADC pot',[850 200 900 230],'QuantizationInterval','th_quant');
add('simulink/Discontinuities/Quantizer','Encoder',[850 110 900 140],'QuantizationInterval','x_quant');
add('simulink/Discrete/Zero-Order Hold','ZOH th',[930 200 970 230],'SampleTime','Ts');
add('simulink/Discrete/Zero-Order Hold','ZOH x',[930 110 970 140],'SampleTime','Ts');
add('simulink/User-Defined Functions/MATLAB Function','Kontroler v4 (firmware)',[1020 110 1230 260]);
rt = sfroot; ch = rt.find('-isa','Stateflow.EMChart','Path',[mdl '/Kontroler v4 (firmware)']); ch.Script = ctl_code();
add('simulink/Sources/Constant','xref [mm]',[1020 40 1100 60],'Value','xref_mm');
add('simulink/Sources/Constant','GAIN',[1020 290 1100 310],'Value','GAIN');
add('simulink/Sources/Constant','CFG',[1020 330 1100 350],'Value','CFG');
add('simulink/Sinks/Scope','Scope sudut & posisi',[1300 100 1340 160],'NumInputPorts','2');
add('simulink/Sinks/Scope','Scope duty & u',[1300 200 1340 260],'NumInputPorts','2');
names = {'x_mm','th_deg','duty','u'};
for i = 1:4, add('simulink/Sinks/To Workspace',['log_' names{i}],[1300 300+40*i 1380 320+40*i],'VariableName',names{i},'SaveFormat','Timeseries'); end

ln('Dead zone gesekan rel/1','Motor+cart orde 1/1');
ln('Motor+cart orde 1/1','Demux [v xdd]/1');
ln('Demux [v xdd]/1','x = int(v)/1');
ln('Demux [v xdd]/2','Batang linear (theta)/1');
ln('x = int(v)/1','m->mm/1');
ln('Batang linear (theta)/1','rad->deg/1');
ln('rad->deg/1','Sum_noise/1'); ln('Derau pot [deg]/1','Sum_noise/2');
ln('Sum_noise/1','ADC pot/1'); ln('m->mm/1','Encoder/1');
ln('ADC pot/1','ZOH th/1');   ln('Encoder/1','ZOH x/1');
ln('ZOH th/1','Kontroler v4 (firmware)/1'); ln('ZOH x/1','Kontroler v4 (firmware)/2');
ln('xref [mm]/1','Kontroler v4 (firmware)/3'); ln('GAIN/1','Kontroler v4 (firmware)/4'); ln('CFG/1','Kontroler v4 (firmware)/5');
ln('Kontroler v4 (firmware)/1','Dead zone gesekan rel/1');
ln('rad->deg/1','Scope sudut & posisi/1'); ln('m->mm/1','Scope sudut & posisi/2');
ln('Kontroler v4 (firmware)/1','Scope duty & u/1'); ln('Kontroler v4 (firmware)/2','Scope duty & u/2');
ln('m->mm/1','log_x_mm/1'); ln('rad->deg/1','log_th_deg/1');
ln('Kontroler v4 (firmware)/1','log_duty/1'); ln('Kontroler v4 (firmware)/2','log_u/1');
add_block('built-in/Note',[mdl '/judul'],'Position',[260 20],'Text', ...
 'Versi LINEAR (transfer function): dead zone gesekan -> motor orde 1 K/(tau s+1) -> batang linearisasi. Kontroler = firmware v4.');
save_system(mdl,fullfile(here,[mdl '.slx']));
fprintf('Model tersimpan: %s\n',fullfile(here,[mdl '.slx']));
end
