% Estimer la distance et la vitesse à partir du signal radar.

% Charger le scénario si nécessaire
if ~exist('t_mesure', 'var')
    fprintf('Scenario absent : execution automatique de P01_Generation_Scenario.m\n');
    run(fullfile(fileparts(mfilename('fullpath')), 'P01_Generation_Scenario.m'));
end

fprintf('\n=== 02 - RADAR FMCW ===\n');

rng(1);

% Paramètres du radar
c_lumiere  = 3e8;      % [m/s]  vitesse de la lumière
Fs_radar   = 10e3;     % [Hz]   fréquence d'échantillonnage = 10 kHz
N_radar    = 256;      % [-]    nombre d'échantillons par trame
ordre_FIR  = 16;       % [-]    ordre du filtre FIR (=> 17 coefficients)
N_FFT      = 256;      % [-]    nombre de points de la FFT

pente_S               = 1e10;  % [Hz/s] pente de modulation S = B / T_chirp
amplitude_radar       = 1;     % [V]    amplitude du signal de battement (arbitraire)
SNR_entree_dB         = 3;     % [dB]   rapport signal/bruit AVANT filtrage
frequence_coupure_FIR = 3200;  % [Hz]   fréquence de coupure du passe-bas
f_min_recherche       = 60;    % [Hz]   on ignore le pic sous 60 Hz (zone du continu)
f_max_recherche       = frequence_coupure_FIR;  % [Hz] on ignore le pic au-delà de fc
facteur_seuil_detection = 6;   % [-]    pic valide si > 6 x niveau de bruit (médiane)
M_regression          = 5;     % [-]    nb de mesures pour estimer la vitesse (0,4 s)
utiliser_interpolation = true; % true : affinage du pic par parabole
distance_demo         = 20;    % [m]    cycle choisi pour les figures détaillées

% Vérifier la plage de fréquences

Ts_radar          = 1 / Fs_radar;                 % [s]  période d'échantillonnage = 100 us
duree_trame_radar = N_radar / Fs_radar;           % [s]  25,6 ms
f_nyquist         = Fs_radar / 2;                 % [Hz] 5000 Hz
resolution_freq   = Fs_radar / N_FFT;             % [Hz] 39,0625 Hz par "bin" de FFT
resolution_dist   = c_lumiere * resolution_freq / (2 * pente_S);   % [m] 0,586 m
bande_balayee     = pente_S * duree_trame_radar;  % [Hz] B = S*T
d_max_sans_alias  = c_lumiere * f_nyquist / (2 * pente_S);         % [m] 75 m
fb_min_scenario   = 2 * pente_S * min(d_mesure) / c_lumiere;       % [Hz]
fb_max_scenario   = 2 * pente_S * max(d_mesure) / c_lumiere;       % [Hz]

fprintf('Pente S                      : %.2e Hz/s  (B = %.0f MHz sur %.1f ms)\n', ...
        pente_S, bande_balayee/1e6, duree_trame_radar*1e3);
fprintf('Frequence de battement       : %.0f Hz (1,5 m) -> %.0f Hz (40 m)\n', ...
        fb_min_scenario, fb_max_scenario);
fprintf('Resolution frequentielle     : %.2f Hz  -> resolution en distance %.3f m\n', ...
        resolution_freq, resolution_dist);
fprintf('Portee max sans repliement   : %.0f m\n', d_max_sans_alias);

if fb_max_scenario >= f_nyquist
    error('ALIASING : fb_max (%.0f Hz) >= Fs/2 (%.0f Hz). Diminuer S.', fb_max_scenario, f_nyquist);
end
if fb_max_scenario >= frequence_coupure_FIR
    error('fb_max (%.0f Hz) serait coupee par le filtre (fc = %.0f Hz).', fb_max_scenario, frequence_coupure_FIR);
end
if duree_trame_radar >= T_cycle
    error('La trame radar (%.1f ms) est plus longue que le cycle de mesure (%.1f ms).', ...
          duree_trame_radar*1e3, T_cycle*1e3);
end
if N_FFT < N_radar
    error('N_FFT doit etre >= N_radar.');
end

% Générer le battement FMCW

fb_vraie = 2 * pente_S * d_mesure / c_lumiere;   % [N_cycles x 1] Hz, fréquence VRAIE

t_local = (0:N_radar-1)' * Ts_radar;             % [N_radar x 1] s

phase_initiale = 2*pi * rand(1, N_cycles);       % [1 x N_cycles] rad

radar_propre = amplitude_radar * cos(2*pi * (t_local * fb_vraie') + phase_initiale);

% Ajouter le bruit
sigma_bruit = amplitude_radar / sqrt(2 * 10^(SNR_entree_dB/10));   % [V]

bruit_radar = sigma_bruit * randn(N_radar, N_cycles);
radar_brut  = radar_propre + bruit_radar;        % signal reçu bruité

assert(isequal(size(radar_brut), [N_radar, N_cycles]), 'Dimensions de radar_brut incorrectes.');
fprintf('Bruit : SNR entree = %.1f dB, sigma = %.3f V\n', SNR_entree_dB, sigma_bruit);

% Appliquer le filtre FIR
Wn_coupure = frequence_coupure_FIR / f_nyquist;       % 3200/5000 = 0,64
coef_FIR   = fir1(ordre_FIR, Wn_coupure, 'low');      % [1 x 17] coefficients b

radar_filtre = filter(coef_FIR, 1, radar_brut);

retard_groupe_ech = ordre_FIR / 2;
assert(isequal(size(radar_filtre), size(radar_brut)), 'Dimensions de radar_filtre incorrectes.');

% Calculer le spectre avec une fenêtre de Hann
fenetre_hann  = 0.5 * (1 - cos(2*pi*(0:N_radar-1)' / N_radar));   % [N_radar x 1]
somme_fenetre = sum(fenetre_hann);          % sert à normaliser l'amplitude

X_filtre = fft(radar_filtre .* fenetre_hann, N_FFT);
X_brut   = fft(radar_brut   .* fenetre_hann, N_FFT);

n_freq         = N_FFT/2 + 1;                                  % 129 points
spectre_filtre = abs(X_filtre(1:n_freq, :)) * 2 / somme_fenetre;   % amplitude [V]
spectre_brut   = abs(X_brut(1:n_freq, :))   * 2 / somme_fenetre;

f_axe = (0:n_freq-1)' * resolution_freq;          % [129 x 1] Hz : 0, 39,06, ... 5000
d_axe = c_lumiere * f_axe / (2 * pente_S);        % [129 x 1] m  : même axe en distance

% Détecter le pic et affiner sa position
indice_min = find(f_axe >= f_min_recherche, 1, 'first');   % 1er bin autorisé
indice_max = find(f_axe <= f_max_recherche, 1, 'last');    % dernier bin autorisé

fb_mesuree    = NaN(N_cycles, 1);    % [Hz] fréquence de battement affinée
fb_bin        = NaN(N_cycles, 1);    % [Hz] fréquence du bin du pic (sans affinage)
d_radar       = NaN(N_cycles, 1);    % [m]  distance (NaN si mesure invalide)
d_radar_bin   = NaN(N_cycles, 1);    % [m]  distance sans affinage (comparaison)
radar_valide  = false(N_cycles, 1);  % indicateur de validité
amplitude_pic = zeros(N_cycles, 1);  % [V]
seuil_radar   = zeros(N_cycles, 1);  % [V]

for k = 1:N_cycles
    spectre_k = spectre_filtre(:, k);

    zone_recherche = spectre_k(indice_min:indice_max);
    [amplitude_pic(k), pos_locale] = max(zone_recherche);
    i_pic = indice_min + pos_locale - 1;       % position dans le spectre complet

    seuil_radar(k)  = facteur_seuil_detection * median(zone_recherche);
    radar_valide(k) = amplitude_pic(k) > seuil_radar(k);

    delta = 0;
    if utiliser_interpolation
        alpha = 20*log10(spectre_k(i_pic-1) + eps);   % bin précédent
        beta  = 20*log10(spectre_k(i_pic)   + eps);   % bin du maximum
        gamma = 20*log10(spectre_k(i_pic+1) + eps);   % bin suivant
        denominateur = alpha - 2*beta + gamma;
        if denominateur ~= 0                          % évite la division par zéro
            delta = 0.5 * (alpha - gamma) / denominateur;
        end
    end

    if radar_valide(k)
        fb_bin(k)      = f_axe(i_pic);
        fb_mesuree(k)  = f_axe(i_pic) + delta * resolution_freq;
        d_radar_bin(k) = c_lumiere * fb_bin(k)     / (2 * pente_S);
        d_radar(k)     = c_lumiere * fb_mesuree(k) / (2 * pente_S);
    end
end

% Estimer la vitesse
v_rel_radar        = NaN(N_cycles, 1);     % [m/s]
v_rel_radar_valide = false(N_cycles, 1);

for k = 1:N_cycles
    debut = max(1, k - M_regression + 1);
    indices_fenetre = (debut:k)';                          % colonne
    indices_ok = indices_fenetre(radar_valide(indices_fenetre));   % mesures valides
    if numel(indices_ok) >= 3                              % au moins 3 points
        coef_droite = polyfit(t_mesure(indices_ok), d_radar(indices_ok), 1);
        v_rel_radar(k)        = -coef_droite(1);
        v_rel_radar_valide(k) = true;
    end
end

% Comparer à la référence
erreur_d_radar     = d_radar     - d_mesure;        % [m] (NaN si invalide)
erreur_d_radar_bin = d_radar_bin - d_mesure;
erreur_v_radar     = v_rel_radar - v_rel_mesure;    % [m/s]

rmse       = @(e) sqrt(mean(e(~isnan(e)).^2));   % racine de l'erreur quadratique moyenne
erreur_max = @(e) max(abs(e(~isnan(e))));        % plus grande erreur en valeur absolue

fprintf('Mesures radar valides        : %d / %d\n', sum(radar_valide), N_cycles);
fprintf('Distance : RMSE sans affinage = %.3f m | avec affinage = %.3f m | erreur max = %.3f m\n', ...
        rmse(erreur_d_radar_bin), rmse(erreur_d_radar), erreur_max(erreur_d_radar));
fprintf('Vitesse  : RMSE = %.3f m/s (sur %d estimations valides)\n', ...
        rmse(erreur_v_radar), sum(v_rel_radar_valide));
if any(~radar_valide)
    fprintf('Cycles invalides : premiere distance vraie invalide = %.2f m\n', ...
            d_mesure(find(~radar_valide, 1, 'first')));
end

% Tracer les résultats
[~, k_demo] = min(abs(d_mesure - distance_demo));   % cycle le plus proche de 20 m
t_ms = t_local * 1e3;                               % axe temps en millisecondes

figure(10); clf;
set(gcf, 'Name', '02 - Radar : domaine temporel', 'NumberTitle', 'off');
subplot(3,1,1);
plot(t_ms, radar_propre(:, k_demo), 'b', 'LineWidth', 1.2); grid on;
ylabel('Amplitude [V]');
title(sprintf('Signal de battement ideal (d = %.1f m, fb = %.0f Hz)', d_mesure(k_demo), fb_vraie(k_demo)));
subplot(3,1,2);
plot(t_ms, radar_brut(:, k_demo), 'Color', [0.4 0.4 0.4]); grid on;
ylabel('Amplitude [V]');
title(sprintf('Signal radar bruite (SNR = %.0f dB)', SNR_entree_dB));
subplot(3,1,3);
plot(t_ms, radar_brut(:, k_demo), 'Color', [0.75 0.75 0.75]); hold on;
plot(t_ms, radar_filtre(:, k_demo), 'r', 'LineWidth', 1.3); grid on;
xlabel('Temps dans la trame [ms]'); ylabel('Amplitude [V]');
title('Comparaison avant / apres filtrage FIR (retard de 0,8 ms et transitoire initial)');
ylim([-3 4.2]);          % place libre en haut pour la légende
legend('Avant filtrage', 'Apres filtrage', 'Location', 'north', 'Orientation', 'horizontal');
for numero_sous_figure = 1:3      % même axe horizontal (0 -> 25,6 ms) pour les 3 courbes
    subplot(3,1,numero_sous_figure); xlim([0 t_ms(end)]);
end
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '02_radar_temporel.png'));
end

[H_fir, f_H] = freqz(coef_FIR, 1, 1024, Fs_radar);   % réponse en fréquence du filtre
figure(11); clf;
set(gcf, 'Name', '02 - Radar : filtre FIR', 'NumberTitle', 'off');
subplot(2,1,1);
stem(0:ordre_FIR, coef_FIR, 'filled'); grid on;
xlabel('Indice du coefficient'); ylabel('Valeur');
title(sprintf('Reponse impulsionnelle du FIR (%d coefficients)', ordre_FIR + 1));
subplot(2,1,2);
plot(f_H, 20*log10(abs(H_fir) + eps), 'b', 'LineWidth', 1.3); hold on;
xline(frequence_coupure_FIR, 'r--');
xline(fb_min_scenario, 'g--'); xline(fb_max_scenario, 'g--');
ylim([-80 5]); grid on;
xlabel('Frequence [Hz]'); ylabel('Gain [dB]');
title('Reponse en frequence (rouge : fc ; vert : plage des frequences de battement)');
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '02_radar_filtre_FIR.png'));
end

figure(12); clf;
set(gcf, 'Name', '02 - Radar : spectre', 'NumberTitle', 'off');
plot(f_axe, 20*log10(spectre_brut(:, k_demo) + eps), 'Color', [0.7 0.7 0.7]); hold on;
plot(f_axe, 20*log10(spectre_filtre(:, k_demo) + eps), 'b', 'LineWidth', 1.3);
yline(20*log10(seuil_radar(k_demo)), 'm--');
xline(fb_vraie(k_demo), 'g--');
if radar_valide(k_demo)
    plot(fb_mesuree(k_demo), 20*log10(amplitude_pic(k_demo)), 'rv', ...
         'MarkerSize', 9, 'MarkerFaceColor', 'r');
end
grid on; xlim([0 Fs_radar/2]);
xlabel('Frequence [Hz]'); ylabel('Amplitude [dB]');
title(sprintf('Spectre FFT : fb mesuree = %.1f Hz -> d_{radar} = %.2f m (vraie : %.2f m)', ...
      fb_mesuree(k_demo), d_radar(k_demo), d_mesure(k_demo)));
legend('Spectre avant filtrage', 'Spectre apres filtrage', 'Seuil de detection', ...
       'fb vraie', 'Pic detecte', 'Location', 'southwest');
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '02_radar_spectre.png'));
end

figure(13); clf;
set(gcf, 'Name', '02 - Radar : carte distance/temps', 'NumberTitle', 'off');
imagesc(t_mesure, d_axe, 20*log10(spectre_filtre + eps));   % image colorée
axis xy; colorbar; hold on;
caxis([-50 5]);                       % plage de couleurs : -50 dB a +5 dB
plot(t_mesure, d_mesure, 'w--', 'LineWidth', 1.2);
plot(t_mesure, d_radar, 'ko', 'MarkerSize', 4);
ylim([0 50]);
xlabel('Temps [s]'); ylabel('Distance [m] (= c*f/(2S))');
title('Spectres de tous les cycles (couleur = amplitude en dB)');
legend('Distance vraie', 'Distance radar', 'Location', 'northeast');
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '02_radar_carte_distance.png'));
end

figure(14); clf;
set(gcf, 'Name', '02 - Radar : distance', 'NumberTitle', 'off');
subplot(2,1,1);
h_vraie  = plot(t_mesure, d_mesure, 'b-', 'LineWidth', 1.3); hold on;
h_bin    = plot(t_mesure, d_radar_bin, 'x', 'Color', [0.5 0.5 0.5]);
h_affine = plot(t_mesure, d_radar, 'ro', 'MarkerSize', 4, 'MarkerFaceColor', 'r');
handles_legende = [h_vraie, h_bin, h_affine];
textes_legende  = {'Distance vraie', 'Radar sans affinage (resolution 0,59 m)', 'Radar avec affinage'};
if any(~radar_valide)     % on ne trace les mesures invalides que s'il y en a
    h_inv = plot(t_mesure(~radar_valide), zeros(sum(~radar_valide), 1), 'kx', 'MarkerSize', 8);
    handles_legende(end+1) = h_inv;
    textes_legende{end+1}  = 'Mesure invalide';
end
grid on; xlabel('Temps [s]'); ylabel('Distance [m]');
title('Distance radar estimee (croix noires en bas : mesures invalides)');
legend(handles_legende, textes_legende, 'Location', 'southwest');
subplot(2,1,2);
plot(t_mesure, erreur_d_radar_bin, 'x', 'Color', [0.5 0.5 0.5]); hold on;
plot(t_mesure, erreur_d_radar, 'ro-', 'MarkerSize', 4);
yline(0, 'k:'); yline(resolution_dist/2, 'g--'); yline(-resolution_dist/2, 'g--');
grid on; xlabel('Temps [s]'); ylabel('Erreur [m]');
title('Erreur = d_{radar} - d_{vraie} (pointilles verts : +/- demi-resolution)');
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '02_radar_distance.png'));
end

figure(15); clf;
set(gcf, 'Name', '02 - Radar : vitesse', 'NumberTitle', 'off');
plot(t_mesure, v_rel_mesure, 'b-', 'LineWidth', 1.3); hold on;
plot(t_mesure, v_rel_radar, 'ro-', 'MarkerSize', 4, 'MarkerFaceColor', 'r');
grid on; xlabel('Temps [s]'); ylabel('Vitesse relative [m/s]');
title(sprintf('Vitesse relative estimee par regression sur %d mesures', M_regression));
legend('Vitesse vraie', 'Vitesse radar', 'Location', 'southwest');
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '02_radar_vitesse.png'));
end

% Enregistrer les mesures
save(fullfile(dossier_data, 'donnees_radar.mat'), ...
     't_mesure', 'radar_brut', 'radar_filtre', 'd_radar', 'radar_valide', ...
     'v_rel_radar', 'v_rel_radar_valide', 'fb_mesuree', ...
     'Fs_radar', 'N_radar', 'pente_S', 'coef_FIR');
fprintf('Radar sauvegarde dans 02_DATA/donnees_radar.mat\n');
