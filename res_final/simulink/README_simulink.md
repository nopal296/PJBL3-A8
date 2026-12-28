# Simulink Inverted Pendulum v4: file dan langkah penurunan

## File
- pendulum_params.m  semua parameter (tiap angka diberi tanda UKUR / FW / EST)
- plant_code.m, ctl_code.m  kode MATLAB Function: plant nonlinear dan kontroler (salinan firmware)
- build_pendulum_model.m -> pendulum_v4_sim.slx  model NONLINEAR (cart-pole + gesekan statik rel)
- build_tf_model.m -> pendulum_tf_sim.slx  model LINEAR (transfer function / state-space)
- plant_tf.m  membentuk dan menggambar transfer function plant (butuh Control System Toolbox)
- run_pendulum_sim.m  jalankan model nonlinear + metrik + grafik
- run_tf_sim.m  jalankan model linear dan nonlinear, bandingkan

Cara pakai: buka MATLAB di folder ini, lalu run_pendulum_sim, plant_tf, atau run_tf_sim.

## Langkah penurunan model
1. Salin hukum kendali dan filter dari firmware (ctlStep, filter(), dutyMap, zona mati posisi) ke ctl_code.m. Satuan sama: derajat, deg/s, mm, mm/s, persen duty. Periode 5 ms.
2. Plant cart-pole dari Lagrange (theta dari tegak, positif ke +x):
   (M+m) xdd + m l cos(th) thdd - m l sin(th) w^2 = F
   m l cos(th) xdd + (J + m l^2) thdd = m g l sin(th) - bp w
3. Gaya motor F = Kf (duty - Kv v) - gesekan rel. Kv dari data: duty 48% memberi sekitar 230 mm/s setelah gesekan kinetik sekitar 32% duty.
4. Gesekan rel (Coulomb + Stribeck, lebih tinggi di +-3 cm tengah): kinetik sekitar 32% duty, statik sekitar 36%.
5. Sensor: kuantisasi ADC pot 0,09 derajat, encoder 0,1075 mm/count, derau sudut kecil, dibaca zero-order hold 5 ms.
6. Parameter belum terukur (massa cart/batang, panjang batang, Kf) diestimasi lalu disetel agar perilaku mirip percobaan.
7. Versi linear: motor+cart G(s)=K/(tau s+1) dengan K=1/Kv, tau=(M+m)/(Kf Kv); batang G(s)=-m l/((J+m l^2)s^2+bp s-m g l); Dead Zone selebar gesekan kinetik sebelum motor.
8. Validasi: bandingkan theta rms, simpangan cart, dan pergantian tanda duty dengan percobaan nyata.

## Batasan
- Angka [EST] belum diukur. Respons step open loop nyata belum ada.
- Drift cart ke kanan di percobaan nyata belum dimodelkan.
