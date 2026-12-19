% P04_Camera.m
% Camera monoculaire simplifiee : detection d'une boite englobante
% et estimation de distance par geometrie pinhole.
% La hauteur apparente est exprimée en pixels.

if ~exist('t_mesure','var')
    error('Lancer P01_Generation_Scenario.m avant P04_Camera.m');
end

fprintf('\n=== 04 - CAMERA MONOCULAIRE ===\n');
rng(3); % bruit reproductible, independant du radar

% Parametres de la camera (hypotheses de simulation)
largeur_image = 640;       % pixels
hauteur_image = 480;      % pixels
focale_px = 800;          % focale exprimee en pixels
hauteur_obstacle = 1.5;   % hauteur connue de l'obstacle [m]
sigma_hauteur_px = 2.0;   % incertitude sur la hauteur detectee [pixels]
sigma_distance_px = 0.15; % bruit relatif supplementaire

% Projection perspective : h_px = f_px * H_objet / distance
hauteur_bbox_ideale = focale_px .* hauteur_obstacle ./ d_mesure;
hauteur_bbox_mesuree = hauteur_bbox_ideale + ...
    sigma_hauteur_px .* randn(N_cycles,1);
hauteur_bbox_mesuree = max(hauteur_bbox_mesuree,1);

% Position horizontale simulee de la boite (objet proche du centre)
centre_x_camera = largeur_image/2 + 4*randn(N_cycles,1);
centre_y_camera = hauteur_image/2 + 5*randn(N_cycles,1);

% Estimation de distance par modele de camera a trou d'epingle
d_camera = focale_px .* hauteur_obstacle ./ hauteur_bbox_mesuree;
d_camera = d_camera .* (1 + sigma_distance_px*randn(N_cycles,1));

% Validite : objet visible dans l'image et taille de boite exploitable
camera_valide = isfinite(d_camera) & hauteur_bbox_mesuree >= 20 & ...
    hauteur_bbox_mesuree <= hauteur_image*0.9 & ...
    centre_x_camera >= 0 & centre_x_camera <= largeur_image;

d_camera(~camera_valide) = NaN;

% Estimation de vitesse par regression sur les 5 dernieres mesures valides
M_regression_camera = 5;
v_rel_camera = NaN(N_cycles,1);
v_rel_camera_valide = false(N_cycles,1);
for k = 1:N_cycles
    debut = max(1,k-M_regression_camera+1);
    idx = (debut:k)';
    idx = idx(camera_valide(idx));
    if numel(idx) >= 3
        p = polyfit(t_mesure(idx),d_camera(idx),1);
        v_rel_camera(k) = -p(1);
        v_rel_camera_valide(k) = true;
    end
end

erreur_d_camera = d_camera-d_mesure;
idx_ok = camera_valide;
if any(idx_ok)
    rmse_camera = sqrt(mean(erreur_d_camera(idx_ok).^2));
else
    rmse_camera = NaN;
end
fprintf('Images traitees             : %d\n',N_cycles);
fprintf('Detections camera valides    : %d / %d\n',sum(camera_valide),N_cycles);
fprintf('RMSE distance camera         : %.3f m\n',rmse_camera);

figure(30); clf;
set(gcf,'Name','04 - Camera : estimation de distance','NumberTitle','off');
subplot(2,1,1);
plot(t_mesure,d_mesure,'b-','LineWidth',1.3); hold on;
plot(t_mesure,d_camera,'ro');
grid on; xlabel('Temps [s]'); ylabel('Distance [m]');
title('Distance vraie et distance estimee par la camera');
legend('Distance vraie','Camera','Location','northeast');
subplot(2,1,2);
plot(t_mesure,hauteur_bbox_ideale,'b-'); hold on;
plot(t_mesure,hauteur_bbox_mesuree,'r.');
grid on; xlabel('Temps [s]'); ylabel('Hauteur de la boite [pixels]');
title('Taille apparente de l''obstacle dans l''image');
if sauvegarder_figures
    exportgraphics(gcf,fullfile(dossier_results,'03_camera_distance.png'),'Resolution',150);
end

save(fullfile(dossier_data,'donnees_camera.mat'), ...
    't_mesure','d_camera','camera_valide','v_rel_camera', ...
    'v_rel_camera_valide','hauteur_bbox_mesuree','centre_x_camera', ...
    'centre_y_camera','largeur_image','hauteur_image','focale_px');
fprintf('Camera sauvegardee dans 02_DATA/donnees_camera.mat\n');
