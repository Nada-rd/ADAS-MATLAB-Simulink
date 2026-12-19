% Calculer les distances radar et caméra, puis les alertes.
dossier_main = fileparts(mfilename('fullpath'));

% Les deux capteurs utilisent les mêmes instants de mesure.
run(fullfile(dossier_main,'P01_Generation_Scenario.m'));
run(fullfile(dossier_main,'P02_Radar.m'));
run(fullfile(dossier_main,'P04_Camera.m'));
run(fullfile(dossier_main,'P05_Fusion_ADAS.m'));

% Chaque entrée Simulink contient le temps puis la valeur mesurée.
sim_d_radar = [t_mesure, d_radar];
sim_d_camera = [t_mesure, d_camera];
sim_d_fusion = [t_mesure, d_fusion];
sim_etat_adas = [t_mesure, double(etat_adas)];

save(fullfile(dossier_data,'donnees_pour_simulink.mat'), ...
    'sim_d_radar','sim_d_camera','sim_d_fusion','sim_etat_adas');
