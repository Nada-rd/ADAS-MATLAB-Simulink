% P06_Construction_Simulink.m
% Construit automatiquement un modele Simulink de visualisation.
% Entrees : signaux sim_* produits par Main_ADAS.m

if ~exist('sim_d_fusion','var')
    error('Executer Main_ADAS.m avant P06_Construction_Simulink.m');
end
if ~license('test','Simulink')
    error('La licence Simulink n''est pas disponible dans cette installation.');
end

% Générer une copie pour conserver le modèle SLX livré.
nom_modele = 'ADAS_Simulation_Reconstruite';
dossier_projet = fileparts(fileparts(mfilename('fullpath')));
dossier_simulink = fileparts(mfilename('fullpath'));

if bdIsLoaded(nom_modele)
    if strcmp(get_param(nom_modele,'Dirty'),'on')
        error('Enregistrez ou fermez le modèle modifié avant de relancer P06.');
    end
    close_system(nom_modele,0);
end
new_system(nom_modele);
open_system(nom_modele);

% Quatre sources From Workspace
noms_signaux = {'sim_d_radar','sim_d_camera','sim_d_fusion','sim_etat_adas'};
noms_blocs = {'Radar_m','Camera_m','Fusion_m','Etat_ADAS'};
noms_scopes = {'Scope_Distances','Scope_Etat_ADAS'};

for k = 1:4
    bloc = [nom_modele '/' noms_blocs{k}];
    add_block('simulink/Sources/From Workspace',bloc, ...
        'VariableName',noms_signaux{k}, ...
        'Interpolate','off','SampleTime',num2str(T_cycle), ...
        'Position',[40 40+100*(k-1) 180 70+100*(k-1)]);
end

% Regroupement des trois distances dans un Mux puis affichage
add_block('simulink/Signal Routing/Mux',[nom_modele '/Mux_Distances'], ...
    'Inputs','3','Position',[260 75 265 225]);
for k = 1:3
    add_line(nom_modele,[noms_blocs{k} '/1'], ...
        ['Mux_Distances/' num2str(k)],'autorouting','on');
end
add_block('simulink/Sinks/Scope',[nom_modele '/' noms_scopes{1}], ...
    'Position',[360 110 510 190]);
add_line(nom_modele,'Mux_Distances/1','Scope_Distances/1','autorouting','on');

% Etat ADAS sur un second Scope
add_block('simulink/Sinks/Scope',[nom_modele '/' noms_scopes{2}], ...
    'Position',[260 360 410 440]);
add_line(nom_modele,'Etat_ADAS/1','Scope_Etat_ADAS/1','autorouting','on');

set_param(nom_modele,'StopTime',num2str(t_mesure(end)), ...
    'Solver','FixedStepDiscrete','FixedStep',num2str(T_cycle));

save_system(nom_modele,fullfile(dossier_simulink,[nom_modele '.slx']));
fprintf('Modele cree : %s\n',fullfile(dossier_simulink,[nom_modele '.slx']));
fprintf('Scope_Distances : radar, camera et fusion.\n');
fprintf('Scope_Etat_ADAS : 0 normal, 1 attention, 2 danger, 3 indisponible.\n');

% Lancer la simulation. Les scopes affichent les signaux temporels.
open_system([nom_modele '/Scope_Distances']);
open_system([nom_modele '/Scope_Etat_ADAS']);
sim(nom_modele);
