function build_pendulum_model(ov)
% Membangun model Simulink 'pendulum_v4_sim.slx' secara programatik.
%   Alur:  Plant (cart-pole + motor + gesekan rel)  ->  Sensor (pot + encoder)  ->  Kontroler v4  -> duty
here = fileparts(mfilename('fullpath'));
run(fullfile(here,'pendulum_params.m'));
if nargin > 0      % override parameter, mis. struct('Kf',0.03,'Ki',0.5)
    f = fieldnames(ov); for i = 1:numel(f), eval([f{i} ' = ov.' f{i} ';']); end
    J_rod = m_rod*(2*l_com)^2/12;
    aT = Ts/(Ts+1/(2*pi*F_TH)); aW = Ts/(Ts+1/(2*pi*F_W)); aV = Ts/(Ts+1/(2*pi*F_V));
    PLANT = [M_cart m_rod l_com J_rod b_rod g Kf Kv dc ds vs ve k_ctr w_ctr];
    GAIN  = [Kp Ki Kd Kxp Kxi Kxd];
    CFG   = [Ts aT aW aV DB DB_SOFT POS_DEAD U_MAX I_MAX FALL_DEG XLIM_MM];
end
assignin('base','PLANT',PLANT); assignin('base','GAIN',GAIN); assignin('base','CFG',CFG);
for n = who', if ~any(strcmp(n{1},{'here','n'})), assignin('base',n{1},eval(n{1})); end, end

mdl = 'pendulum_v4_sim';
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl); open_system(mdl);
set_param(mdl,'Solver','ode4','SolverType','Fixed-step','FixedStep','Tstep','StopTime','Tsim');

% ---------- helper ----------
add = @(lib,name,pos,varargin) add_block(lib,[mdl '/' name],'Position',pos,varargin{:});
ln  = @(a,b) add_line(mdl,a,b,'autorouting','smart');
setfn = @(name,code) setScript(mdl,name,code);

% ================= PLANT =================
add('simulink/User-Defined Functions/MATLAB Function','Plant (cart-pole + motor)',[330 120 520 220]);
setfn('Plant (cart-pole + motor)', plant_code());
add('simulink/Sources/Constant','PLANT',[150 180 230 200],'Value','PLANT');
add('simulink/Sources/Pulse Generator','Gangguan Fd [N]',[150 240 230 280], ...
    'Amplitude','Fd_amp','Period','Tsim*2','PulseWidth','100*Fd_width/(Tsim*2)','PhaseDelay','Fd_time');
add('simulink/Continuous/Integrator','v = int(xdd)',[580 120 620 150],'InitialCondition','0');
add('simulink/Continuous/Integrator','x = int(v)',[670 120 710 150],'InitialCondition','0');
add('simulink/Continuous/Integrator','w = int(thdd)',[580 180 620 210],'InitialCondition','0');
add('simulink/Continuous/Integrator','th = int(w)',[670 180 710 210],'InitialCondition','th0_deg*pi/180');

% ================= SENSOR =================
add('simulink/Math Operations/Gain','rad->deg',[780 180 830 210],'Gain','180/pi');
add('simulink/Math Operations/Gain','m->mm',[780 120 830 150],'Gain','1000');
add('simulink/Sources/Random Number','Derau pot [deg]',[760 240 830 270],'Mean','0','Variance','th_noise^2','SampleTime','Ts');
add('simulink/Math Operations/Sum','Sum_noise',[860 185 880 205],'Inputs','++');
add('simulink/Discontinuities/Quantizer','ADC pot',[900 180 950 210],'QuantizationInterval','th_quant');
add('simulink/Discontinuities/Quantizer','Encoder',[900 120 950 150],'QuantizationInterval','x_quant');
add('simulink/Discrete/Zero-Order Hold','ZOH th',[980 180 1020 210],'SampleTime','Ts');
add('simulink/Discrete/Zero-Order Hold','ZOH x',[980 120 1020 150],'SampleTime','Ts');

% ================= KONTROLER =================
add('simulink/User-Defined Functions/MATLAB Function','Kontroler v4 (firmware)',[1080 110 1290 260]);
setfn('Kontroler v4 (firmware)', ctl_code());
add('simulink/Sources/Constant','xref [mm]',[1080 40 1160 60],'Value','xref_mm');
add('simulink/Sources/Constant','GAIN',[1080 290 1160 310],'Value','GAIN');
add('simulink/Sources/Constant','CFG',[1080 330 1160 350],'Value','CFG');

% ================= LOG / SCOPE =================
add('simulink/Sinks/Scope','Scope sudut & posisi',[1360 100 1400 160],'NumInputPorts','2');
add('simulink/Sinks/Scope','Scope duty & u',[1360 200 1400 260],'NumInputPorts','2');
log = {'x_mm',[1360 300 1440 320]; 'th_deg',[1360 340 1440 360]; 'duty',[1360 380 1440 400]; 'u',[1360 420 1440 440]; 'v_mms',[1360 460 1440 480]};
for i = 1:size(log,1)
    add('simulink/Sinks/To Workspace',['log_' log{i,1}],log{i,2},'VariableName',log{i,1},'SaveFormat','Timeseries');
end
add('simulink/Math Operations/Gain','v ke mm per s',[780 60 830 90],'Gain','1000');

% ================= KABEL =================
ln('PLANT/1','Plant (cart-pole + motor)/6');
ln('Gangguan Fd [N]/1','Plant (cart-pole + motor)/7');
ln('Plant (cart-pole + motor)/1','v = int(xdd)/1');
ln('v = int(xdd)/1','x = int(v)/1');
ln('Plant (cart-pole + motor)/2','w = int(thdd)/1');
ln('w = int(thdd)/1','th = int(w)/1');
% umpan balik state ke plant: [x v th w] -> input 1..4 dari integrator
ln('x = int(v)/1','Plant (cart-pole + motor)/1');
ln('v = int(xdd)/1','Plant (cart-pole + motor)/2');
ln('th = int(w)/1','Plant (cart-pole + motor)/3');
ln('w = int(thdd)/1','Plant (cart-pole + motor)/4');
ln('x = int(v)/1','m->mm/1');
ln('th = int(w)/1','rad->deg/1');
ln('v = int(xdd)/1','v ke mm per s/1');
ln('rad->deg/1','Sum_noise/1');
ln('Derau pot [deg]/1','Sum_noise/2');
ln('Sum_noise/1','ADC pot/1');
ln('m->mm/1','Encoder/1');
ln('ADC pot/1','ZOH th/1');
ln('Encoder/1','ZOH x/1');
ln('ZOH th/1','Kontroler v4 (firmware)/1');
ln('ZOH x/1','Kontroler v4 (firmware)/2');
ln('xref [mm]/1','Kontroler v4 (firmware)/3');
ln('GAIN/1','Kontroler v4 (firmware)/4');
ln('CFG/1','Kontroler v4 (firmware)/5');
ln('Kontroler v4 (firmware)/1','Plant (cart-pole + motor)/5');
ln('m->mm/1','Scope sudut & posisi/2');
ln('rad->deg/1','Scope sudut & posisi/1');
ln('Kontroler v4 (firmware)/1','Scope duty & u/1');
ln('Kontroler v4 (firmware)/2','Scope duty & u/2');
ln('m->mm/1','log_x_mm/1'); ln('rad->deg/1','log_th_deg/1');
ln('Kontroler v4 (firmware)/1','log_duty/1'); ln('Kontroler v4 (firmware)/2','log_u/1');
ln('v ke mm per s/1','log_v_mms/1');

add_block('built-in/Note',[mdl '/judul'],'Position',[330 20],'Text',...
 'Inverted Pendulum PJBL v4: plant cart-pole dengan gesekan statik rel + kontroler sama dengan firmware (200 Hz)');
save_system(mdl,fullfile(here,[mdl '.slx']));
fprintf('Model tersimpan: %s\n',fullfile(here,[mdl '.slx']));
end

function setScript(mdl,name,code)
rt = sfroot; ch = rt.find('-isa','Stateflow.EMChart','Path',[mdl '/' name]);
ch.Script = code;
end
