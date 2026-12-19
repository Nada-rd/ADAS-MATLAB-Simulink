% Créer la trajectoire et les instants de mesure.

% Dossiers du projet

dossier_matlab = fileparts(mfilename('fullpath'));

if isempty(dossier_matlab)
    dossier_matlab = pwd;
end

[dossier_parent, nom_dossier_script] = fileparts(dossier_matlab);

if strcmp(nom_dossier_script, '01_MATLAB')
    dossier_projet = dossier_parent;
else
    dossier_projet = dossier_matlab;
end

dossier_data    = fullfile(dossier_projet, '02_DATA');
dossier_results = fullfile(dossier_projet, '03_RESULTS');

if ~exist(dossier_data, 'dir')
    [mkdir_ok, mkdir_msg] = mkdir(dossier_data);

    if ~mkdir_ok
        error('Impossible de creer %s : %s', dossier_data, mkdir_msg);
    end
end

if ~exist(dossier_results, 'dir')
    [mkdir_ok, mkdir_msg] = mkdir(dossier_results);

    if ~mkdir_ok
        error('Impossible de creer %s : %s', dossier_results, mkdir_msg);
    end
end

sauvegarder_figures = true;

fprintf('\n=== 01 - GENERATION DU SCENARIO ===\n');

% Paramètres du scénario

distance_initiale = 40;     % [m]
distance_finale   = 1.5;    % [m]

cadence_camera = 10;        % [images/s]

duree_scenario   = 6.4;     % [s]
vitesse_initiale = 10;      % [m/s]
Ts_scenario      = 1e-3;    % [s] pas de 1 ms

% Mouvement de l’obstacle

distance_a_parcourir = distance_initiale - distance_finale;

acceleration_rel = 2 * ...
    (vitesse_initiale*duree_scenario - distance_a_parcourir) ...
    / duree_scenario^2;

vitesse_finale = vitesse_initiale ...
    - acceleration_rel*duree_scenario;

if vitesse_finale <= 0
    error(['Scenario incoherent : la vitesse finale est negative. ' ...
           'Modifier duree_scenario ou vitesse_initiale.']);
end

% Grille temporelle

N_scenario = round(duree_scenario / Ts_scenario) + 1;

t_scenario = (0:N_scenario-1)' * Ts_scenario;

d_scenario = distance_initiale ...
    - vitesse_initiale*t_scenario ...
    + 0.5*acceleration_rel*t_scenario.^2;

v_rel_scenario = vitesse_initiale ...
    - acceleration_rel*t_scenario;

v_rel_numerique = -gradient(d_scenario, Ts_scenario);

ecart_max_vitesse = max(abs(v_rel_numerique - v_rel_scenario));

% Acquisitions synchronisées

T_cycle = 1 / cadence_camera;

pas_cycle = round(T_cycle / Ts_scenario);

if mod(N_scenario - 1, pas_cycle) ~= 0
    error('duree_scenario doit etre un multiple de T_cycle.');
end

indices_mesure = (1:pas_cycle:N_scenario)';

t_mesure     = t_scenario(indices_mesure);
d_mesure     = d_scenario(indices_mesure);
v_rel_mesure = v_rel_scenario(indices_mesure);

N_cycles = numel(t_mesure);

assert(iscolumn(t_mesure) && iscolumn(d_mesure) ...
    && iscolumn(v_rel_mesure), ...
    'Les vecteurs de mesure doivent etre des colonnes.');

assert(numel(d_mesure) == N_cycles ...
    && numel(v_rel_mesure) == N_cycles, ...
    'Dimensions incoherentes entre les vecteurs.');

assert(abs(d_scenario(1) - distance_initiale) < 1e-9 ...
    && abs(d_scenario(end) - distance_finale) < 1e-9, ...
    'Le scenario ne respecte pas les distances initiale et finale.');

% Résumé

fprintf('Distance initiale        : %.1f m\n', d_scenario(1));

fprintf('Distance finale          : %.1f m\n', d_scenario(end));

fprintf('Duree du scenario        : %.1f s\n', duree_scenario);

fprintf('Vitesse de rapprochement : %.2f m/s (debut) -> %.2f m/s (fin)\n', ...
    v_rel_scenario(1), v_rel_scenario(end));

fprintf('Deceleration             : %.3f m/s^2\n', acceleration_rel);

fprintf('Grille fine              : Ts = %.0f ms (%d points)\n', ...
    Ts_scenario*1e3, N_scenario);

fprintf('Cycle de mesure          : T_cycle = %.0f ms -> %d cycles (%d images)\n', ...
    T_cycle*1e3, N_cycles, N_cycles);

fprintf('Verif. derivee numerique : ecart max = %.4f m/s (doit etre ~ 0)\n', ...
    ecart_max_vitesse);

% Distance et vitesse

figure(1);
clf;

set(gcf, 'Name', '01 - Scenario', 'NumberTitle', 'off');

subplot(2,1,1);

plot(t_scenario, d_scenario, 'b-', 'LineWidth', 1.5);
hold on;

plot(t_mesure, d_mesure, 'ro', 'MarkerSize', 4);

yline(4, 'k--');

text(0.1, 5.5, 'd = 4 m : seuil ultrasons / radar', ...
    'FontSize', 8);

grid on;

xlabel('Temps [s]');
ylabel('Distance [m]');

title('Distance vraie obstacle - vehicule');

legend('Grille fine (1 kHz)', ...
    'Instants de mesure des capteurs (10 Hz)', ...
    'Location', 'northeast');

subplot(2,1,2);

plot(t_scenario, v_rel_scenario, 'b-', 'LineWidth', 1.5);
hold on;

plot(t_scenario, v_rel_numerique, 'g--', 'LineWidth', 1);

plot(t_mesure, v_rel_mesure, 'ro', 'MarkerSize', 4);

grid on;

xlabel('Temps [s]');
ylabel('Vitesse de rapprochement [m/s]');

title('Vitesse relative vraie');

legend('Formule analytique', ...
    'Derivee numerique de d(t)', ...
    'Instants de mesure', ...
    'Location', 'southwest');

if sauvegarder_figures

    exportgraphics(gcf, ...
        fullfile(dossier_results, '01_scenario_distance_vitesse.png'), ...
        'Resolution', 150);

end

% Synchronisation

duree_trame_radar_aff = 256 / 10e3;
duree_trame_us_aff    = 25e-3;

figure(2);
clf;

set(gcf, 'Name', '01 - Synchronisation', 'NumberTitle', 'off');

hold on;

for k = 1:3

    t_k = t_mesure(k);

    plot([t_k, t_k + duree_trame_radar_aff], ...
        [3 3], 'b-', 'LineWidth', 10);

    plot([t_k, t_k + duree_trame_us_aff], ...
        [2 2], 'r-', 'LineWidth', 10);

    plot(t_k, 1, 'k^', ...
        'MarkerSize', 10, ...
        'MarkerFaceColor', 'k');

    xline(t_k, ':k');

end

set(gca, ...
    'YTick', [1 2 3], ...
    'YTickLabel', {'Camera (image)', ...
                   'Ultrasons (25 ms)', ...
                   'Radar (25,6 ms)'});

ylim([0.5 3.5]);
xlim([-0.02, 0.32]);

grid on;

xlabel('Temps [s]');

title(['Les 3 capteurs demarrent leur acquisition ' ...
       'au meme instant t_k']);

if sauvegarder_figures

    exportgraphics(gcf, ...
        fullfile(dossier_results, '01_synchronisation.png'), ...
        'Resolution', 150);

end

% Enregistrement

save(fullfile(dossier_data, 'donnees_scenario.mat'), ...
    't_scenario', 'd_scenario', 'v_rel_scenario', ...
    't_mesure', 'd_mesure', 'v_rel_mesure', ...
    'N_cycles', 'T_cycle', 'cadence_camera', 'Ts_scenario');

fprintf('\nScenario sauvegarde dans : %s\n', dossier_data);

fprintf('Figures sauvegardees dans : %s\n', dossier_results);

fprintf('\n=== FIN DE LA GENERATION DU SCENARIO ===\n');
