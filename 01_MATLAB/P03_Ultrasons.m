% Mesurer la distance par temps de vol. Ce test reste indépendant de la fusion.

% Charger le scénario si nécessaire
if ~exist('t_mesure', 'var')
    fprintf('Scenario absent : execution automatique de P01_Generation_Scenario.m\n');
    run(fullfile(fileparts(mfilename('fullpath')), 'P01_Generation_Scenario.m'));
end

fprintf('\n=== 03 - ULTRASONS ===\n');
rng(2);     % graine du bruit : résultats reproductibles

% Paramètres du capteur
f_us              = 40e3;    % [Hz]  fréquence du capteur : 40 kHz
Fs_us             = 200e3;   % [Hz]  fréquence d'échantillonnage : 200 kHz
duree_trame_us    = 25e-3;   % [s]   durée d'écoute d'une trame : 25 ms
ordre_butterworth = 2;       % [-]   ordre du prototype (ordre réel = 4)
v_son             = 340;     % [m/s] vitesse du son

nb_periodes_salve = 8;       % [-]   la salve émise dure 8 périodes (= 200 us)
demi_bande_filtre = 4e3;     % [Hz]  bande passante = 40 kHz +/- 4 kHz (36 -> 44 kHz)
sigma_bruit_us    = 0.01;    % [V]   écart-type du bruit blanc gaussien
amplitude_ref     = 1;       % [V]   amplitude de l'écho si l'obstacle est à 1 m
distance_ref      = 1;       % [m]   distance de référence pour l'amplitude
amplitude_couplage = 2;      % [V]   "fuite" de l'émission vers la réception
tau_ringing       = 0.25e-3; % [s]   durée de décroissance de cette fuite (vibration résiduelle)
fc_enveloppe      = 8e3;     % [Hz]  coupure du passe-bas qui lisse l'enveloppe
facteur_seuil_us  = 10;      % [-]   seuil = bruit typique + 10 x dispersion du bruit
calibrer_retard   = true;    % true : on retire le retard systématique de la chaîne
distance_demo_us  = 3;       % [m]   cycle utilisé pour les figures détaillées

% Portée et zone aveugle
Ts_us            = 1 / Fs_us;                       % [s]  5 us entre deux échantillons
N_us             = round(Fs_us * duree_trame_us);   % [-]   5000 échantillons par trame
T_salve          = nb_periodes_salve / f_us;        % [s]  durée de la salve : 200 us
ech_par_periode  = Fs_us / f_us;                    % [-]   5 échantillons par période
d_max_trame      = v_son * duree_trame_us / 2;      % [m]  portée maximale : 4,25 m
t_aveugle        = T_salve + 6 * tau_ringing;       % [s]  durée de la zone aveugle
d_aveugle        = v_son * t_aveugle / 2;           % [m]  distance minimale mesurable
f_bas            = f_us - demi_bande_filtre;        % [Hz] 36 kHz
f_haut           = f_us + demi_bande_filtre;        % [Hz] 44 kHz

temps_AR_a_4m = 2 * 4 / v_son;                      % [s]  aller-retour pour 4 m

fprintf('Frequence ultrasons          : %.0f kHz echantillonnee a %.0f kHz -> %.1f ech./periode\n', ...
        f_us/1e3, Fs_us/1e3, ech_par_periode);
fprintf('Trame                        : %.0f ms = %d echantillons\n', duree_trame_us*1e3, N_us);
fprintf('Portee maximale de la trame  : %.2f m (aller-retour de %.0f ms)\n', d_max_trame, duree_trame_us*1e3);
fprintf('Aller-retour pour 4 m        : %.1f ms < %.0f ms (compatible)\n', temps_AR_a_4m*1e3, duree_trame_us*1e3);
fprintf('Zone aveugle                 : %.2f ms -> distance minimale %.2f m\n', t_aveugle*1e3, d_aveugle);

if f_haut >= Fs_us/2
    error('ALIASING : la bande du filtre (%.0f Hz) depasse Fs/2 (%.0f Hz).', f_haut, Fs_us/2);
end
if duree_trame_us >= T_cycle
    error('La trame ultrasons (%.1f ms) depasse le cycle de mesure (%.1f ms).', ...
          duree_trame_us*1e3, T_cycle*1e3);
end
if t_aveugle >= duree_trame_us
    error('La zone aveugle couvre toute la trame.');
end
if N_us ~= 5000
    error('N_us devrait valoir 5000 (25 ms a 200 kHz). Valeur obtenue : %d', N_us);
end

% Émettre huit périodes à 40 kHz
t_us = (0:N_us-1)' * Ts_us;                          % [N_us x 1] s

us_emis = (t_us < T_salve) .* 0.5 .* (1 - cos(2*pi*t_us/T_salve)) ...
          .* sin(2*pi*f_us*t_us);                    % [N_us x 1] V

% Simuler la réception et le bruit
temps_vrai_AR = 2 * d_mesure / v_son;                % [N_cycles x 1] s

t_rel      = t_us - temps_vrai_AR';                  % [N_us x N_cycles] s
dans_salve = (t_rel >= 0) & (t_rel < T_salve);       % 1 pendant l'écho, 0 ailleurs
forme_echo = dans_salve .* 0.5 .* (1 - cos(2*pi*t_rel/T_salve)) ...
             .* sin(2*pi*f_us*t_rel);                % salve retardée (amplitude 1)

amplitude_echo = amplitude_ref * (distance_ref ./ d_mesure).^2;   % [N_cycles x 1] V
us_echo = amplitude_echo' .* forme_echo;             % [N_us x N_cycles]

signal_fuite = amplitude_couplage * exp(-t_us/tau_ringing) .* sin(2*pi*f_us*t_us);  % [N_us x 1]

bruit_us = sigma_bruit_us * randn(N_us, N_cycles);

us_recu = us_echo + signal_fuite + bruit_us;         % signal reçu bruité (fuite ajoutée à chaque colonne)
assert(isequal(size(us_recu), [N_us, N_cycles]), 'Dimensions de us_recu incorrectes.');

SNR_echo_4m_dB = 10*log10(((amplitude_ref*(distance_ref/4)^2)^2/2) / sigma_bruit_us^2);
fprintf('Bruit : sigma = %.3f V ; SNR de l''echo a 4 m (avant filtrage) = %.1f dB\n', ...
        sigma_bruit_us, SNR_echo_4m_dB);

% Filtrer entre 36 et 44 kHz
[b_us, a_us] = butter(ordre_butterworth, [f_bas f_haut]/(Fs_us/2), 'bandpass');
ordre_reel = length(a_us) - 1;

assert(all(abs(roots(a_us)) < 1), 'Filtre Butterworth instable.');
fprintf('Filtre Butterworth           : bande %.0f - %.0f kHz, ordre demande %d -> ordre reel %d (stable)\n', ...
        f_bas/1e3, f_haut/1e3, ordre_butterworth, ordre_reel);

us_filtre = filter(b_us, a_us, us_recu);             % [N_us x N_cycles]

% Extraire l’enveloppe
us_redresse = abs(us_filtre);
[b_env, a_env] = butter(2, fc_enveloppe/(Fs_us/2));  % passe-bas Butterworth d'ordre 2
us_enveloppe = filter(b_env, a_env, us_redresse);    % [N_us x N_cycles]

% Détecter l’écho et corriger le retard
indice_debut = round(t_aveugle * Fs_us) + 1;         % premier échantillon analysé

temps_detection_US = NaN(N_cycles, 1);   % [s] instant où l'enveloppe passe le seuil
us_valide          = false(N_cycles, 1);
seuil_us           = zeros(N_cycles, 1); % [V]

for k = 1:N_cycles
    zone = us_enveloppe(indice_debut:end, k);
    niveau_bruit = median(zone);
    dispersion   = 1.4826 * median(abs(zone - niveau_bruit));   % 1,4826 : équivalent d'un écart-type
    seuil_us(k)  = niveau_bruit + facteur_seuil_us * dispersion;

    position = find(zone >= seuil_us(k), 1, 'first');
    if ~isempty(position)
        indice_detection = indice_debut + position - 1;
        temps_detection_US(k) = (indice_detection - 1) * Ts_us;   % indice 1 <-> t = 0
        us_valide(k) = true;
    end
end

retard_brut  = temps_detection_US - temps_vrai_AR;               % NaN si invalide
retard_chaine = 0;
if calibrer_retard && any(us_valide)
    retard_chaine = median(retard_brut(us_valide));              % [s]
end

temps_vol_US = temps_detection_US - retard_chaine;               % [N_cycles x 1] s

d_US = v_son * temps_vol_US / 2;                                 % [m] (NaN si invalide)

fprintf('Retard systematique de la chaine : %.0f us (= %.1f cm si on ne le corrige pas)\n', ...
        retard_chaine*1e6, retard_chaine*v_son/2*100);

% Contrôler les détections
cycles_hors_portee  = d_mesure > d_max_trame;
cycles_dans_portee  = (d_mesure >= d_aveugle) & (d_mesure <= d_max_trame - 0.15);
fausses_alarmes     = sum(us_valide & cycles_hors_portee);
echos_manques       = sum(~us_valide & cycles_dans_portee);

fprintf('Cycles hors portee (> %.2f m)  : %d -> fausses alarmes = %d\n', ...
        d_max_trame, sum(cycles_hors_portee), fausses_alarmes);
fprintf('Cycles dans la portee         : %d -> echos manques = %d\n', ...
        sum(cycles_dans_portee), echos_manques);
if fausses_alarmes == 0 && echos_manques == 0
    fprintf('TEST PORTEE : OK\n');
else
    fprintf('TEST PORTEE : ATTENTION, verifier sigma_bruit_us et facteur_seuil_us.\n');
end

% Comparer à la référence
erreur_d_US = d_US - d_mesure;                                   % [m] (NaN si invalide)
rmse       = @(e) sqrt(mean(e(~isnan(e)).^2));                   % racine de l'erreur quadratique moyenne
erreur_max = @(e) max(abs(e(~isnan(e))));                        % plus grande erreur absolue

fprintf('Mesures ultrasons valides     : %d / %d (distances %.2f -> %.2f m)\n', ...
        sum(us_valide), N_cycles, max(d_mesure(us_valide)), min(d_mesure(us_valide)));
fprintf('Distance : RMSE = %.1f mm | erreur max = %.1f mm\n', ...
        rmse(erreur_d_US)*1e3, erreur_max(erreur_d_US)*1e3);

% Tracer les résultats
[~, k_demo] = min(abs(d_mesure - distance_demo_us));   % cycle le plus proche de 3 m
t_ms = t_us * 1e3;                                     % axe temps en millisecondes
tau_demo = temps_vrai_AR(k_demo);                      % [s] écho vrai du cycle de démo

[H_us, f_H] = freqz(b_us, a_us, 2048, Fs_us);          % réponse en fréquence du filtre
figure(20); clf;
set(gcf, 'Name', '03 - Ultrasons : signal emis et filtre', 'NumberTitle', 'off');
subplot(2,1,1);
plot(t_us(1:round(4*T_salve*Fs_us))*1e6, us_emis(1:round(4*T_salve*Fs_us)), 'b-o', ...
     'MarkerSize', 3, 'LineWidth', 1.2); grid on;
xlabel('Temps [us]'); ylabel('Amplitude [V]');
title(sprintf('Signal emis : salve de %d periodes a %.0f kHz (%.0f us)', nb_periodes_salve, f_us/1e3, T_salve*1e6));
subplot(2,1,2);
plot(f_H/1e3, 20*log10(abs(H_us) + eps), 'b', 'LineWidth', 1.3); hold on;
xline(f_us/1e3, 'r--'); xline(f_bas/1e3, 'g--'); xline(f_haut/1e3, 'g--');
ylim([-80 5]); xlim([0 Fs_us/2/1e3]); grid on;
xlabel('Frequence [kHz]'); ylabel('Gain [dB]');
title(sprintf('Filtre Butterworth passe-bande (ordre reel %d) : bande 36-44 kHz', ordre_reel));
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '03_ultrasons_emis_filtre.png'));
end

figure(21); clf;
set(gcf, 'Name', '03 - Ultrasons : trame complete', 'NumberTitle', 'off');
subplot(3,1,1);
plot(t_ms, us_recu(:, k_demo), 'Color', [0.4 0.4 0.4]); hold on;
xline(tau_demo*1e3, 'g--');
ylim([-0.4 0.4]); xlim([0 duree_trame_us*1e3]); grid on;
ylabel('Amplitude [V]');
title(sprintf('Signal recu bruite (d = %.2f m) : le debut est sature (zone aveugle)', d_mesure(k_demo)));
subplot(3,1,2);
plot(t_ms, us_filtre(:, k_demo), 'b'); hold on;
xline(tau_demo*1e3, 'g--');
ylim([-0.4 0.4]); xlim([0 duree_trame_us*1e3]); grid on;
ylabel('Amplitude [V]');
title('Signal apres filtrage Butterworth (bruit hors 36-44 kHz elimine)');
subplot(3,1,3);
plot(t_ms, us_enveloppe(:, k_demo), 'm', 'LineWidth', 1.2); hold on;
yline(seuil_us(k_demo), 'k--');
xline(t_aveugle*1e3, 'k:');
xline(tau_demo*1e3, 'g--');
if us_valide(k_demo)
    xline(temps_detection_US(k_demo)*1e3, 'r-');
end
xlim([0 duree_trame_us*1e3]); ylim([0 1.3*max(us_enveloppe(indice_debut:end, k_demo))]);
grid on; xlabel('Temps [ms]'); ylabel('Enveloppe [V]');
title('Enveloppe, seuil (noir), echo vrai (vert), detection (rouge)');
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '03_ultrasons_trame.png'));
end

figure(22); clf;
set(gcf, 'Name', '03 - Ultrasons : zoom sur l''echo', 'NumberTitle', 'off');
fenetre_zoom = [tau_demo - 0.3e-3, tau_demo + 0.9e-3] * 1e3;   % [ms]
subplot(2,1,1);
plot(t_ms, us_filtre(:, k_demo), 'b-o', 'MarkerSize', 2); hold on;
xline(tau_demo*1e3, 'g--');
xlim(fenetre_zoom); grid on; ylabel('Amplitude [V]');
title('Zoom : signal filtre autour de l''echo (ligne verte = arrivee reelle)');
subplot(2,1,2);
plot(t_ms, us_enveloppe(:, k_demo), 'm', 'LineWidth', 1.3); hold on;
yline(seuil_us(k_demo), 'k--');
xline(tau_demo*1e3, 'g--');
if us_valide(k_demo)
    xline(temps_detection_US(k_demo)*1e3, 'r-');
end
xlim(fenetre_zoom); grid on; xlabel('Temps [ms]'); ylabel('Enveloppe [V]');
title(sprintf('Temps de vol detecte = %.3f ms -> d_{US} = %.3f m (vraie : %.3f m)', ...
      temps_vol_US(k_demo)*1e3, d_US(k_demo), d_mesure(k_demo)));
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '03_ultrasons_zoom_echo.png'));
end

figure(23); clf;
set(gcf, 'Name', '03 - Ultrasons : distance', 'NumberTitle', 'off');
subplot(2,1,1);
h_vraie = plot(t_mesure, d_mesure, 'b-', 'LineWidth', 1.3); hold on;
h_us    = plot(t_mesure, d_US, 'ro', 'MarkerSize', 5, 'MarkerFaceColor', 'r');
yline(d_max_trame, 'k--');
ylim([0 10]); grid on; xlabel('Temps [s]'); ylabel('Distance [m]');
title(sprintf('Distance ultrasons : mesurable seulement sous %.2f m (ligne noire)', d_max_trame));
legend([h_vraie, h_us], {'Distance vraie', 'Ultrasons (valide)'}, 'Location', 'northeast');
subplot(2,1,2);
plot(t_mesure, erreur_d_US*1e3, 'ro-', 'MarkerSize', 4); hold on;
yline(0, 'k:');
grid on; xlabel('Temps [s]'); ylabel('Erreur [mm]');
title('Erreur = d_{US} - d_{vraie} (uniquement sur les cycles valides)');
if sauvegarder_figures
    saveas(gcf, fullfile(dossier_results, '03_ultrasons_distance.png'));
end

% Enregistrer les mesures
save(fullfile(dossier_data, 'donnees_ultrasons.mat'), ...
     't_mesure', 'us_emis', 'us_recu', 'us_filtre', 'us_enveloppe', ...
     'd_US', 'us_valide', 'temps_vol_US', 'seuil_us', ...
     'Fs_us', 'f_us', 'v_son', 'b_us', 'a_us');
fprintf('Ultrasons sauvegardes dans 02_DATA/donnees_ultrasons.mat\n');
