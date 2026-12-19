% P05_Fusion_ADAS.m
% Fusion decisionnelle radar + camera, puis decision ADAS.
% Les mesures invalides sont ignorees. Les distances sont en metres.

if ~exist('d_radar','var') || ~exist('d_camera','var')
    error('Executer P02_Radar.m et P04_Camera.m avant la fusion.');
end

fprintf('\n=== 05 - FUSION MULTI-CAPTEURS ET DECISION ADAS ===\n');

% Poids de confiance (hypotheses de simulation)
poids_radar = 0.60;
poids_camera = 0.40;

d_fusion = NaN(N_cycles,1);
fusion_valide = false(N_cycles,1);
source_fusion = zeros(N_cycles,1); % 0 aucune, 1 radar, 2 camera, 3 les deux

for k = 1:N_cycles
    r_ok = radar_valide(k) && isfinite(d_radar(k));
    c_ok = camera_valide(k) && isfinite(d_camera(k));

    if r_ok && c_ok
        d_fusion(k) = (poids_radar*d_radar(k) + ...
                       poids_camera*d_camera(k))/(poids_radar+poids_camera);
        source_fusion(k) = 3;
        fusion_valide(k) = true;
    elseif r_ok
        d_fusion(k) = d_radar(k);
        source_fusion(k) = 1;
        fusion_valide(k) = true;
    elseif c_ok
        d_fusion(k) = d_camera(k);
        source_fusion(k) = 2;
        fusion_valide(k) = true;
    end
end

% Estimation de vitesse a partir de la distance fusionnee
v_rel_fusion = NaN(N_cycles,1);
v_rel_fusion_valide = false(N_cycles,1);
M_regression_fusion = 5;
for k = 1:N_cycles
    debut = max(1,k-M_regression_fusion+1);
    idx = (debut:k)';
    idx = idx(fusion_valide(idx));
    if numel(idx) >= 3
        p = polyfit(t_mesure(idx),d_fusion(idx),1);
        v_rel_fusion(k) = -p(1);
        v_rel_fusion_valide(k) = true;
    end
end

% Logique d'alerte ADAS basee sur la distance fusionnee.
% Seuils pedagogiques de simulation, pas des seuils certifies automobile.
etat_adas = zeros(N_cycles,1); % 0 NORMAL, 1 ATTENTION, 2 DANGER, 3 DONNEES INDISPONIBLES
for k = 1:N_cycles
    if ~fusion_valide(k)
        etat_adas(k) = 3;
    elseif d_fusion(k) <= 4
        etat_adas(k) = 2;
    elseif d_fusion(k) <= 10
        etat_adas(k) = 1;
    else
        etat_adas(k) = 0;
    end
end

erreur_d_fusion = d_fusion-d_mesure;
idx_ok = fusion_valide;
if any(idx_ok)
    rmse_fusion = sqrt(mean(erreur_d_fusion(idx_ok).^2));
else
    rmse_fusion = NaN;
end
fprintf('Cycles avec fusion valide    : %d / %d\n',sum(fusion_valide),N_cycles);
fprintf('RMSE distance fusionnee      : %.3f m\n',rmse_fusion);
fprintf('Etats : NORMAL=%d, ATTENTION=%d, DANGER=%d, INDISPONIBLE=%d\n', ...
    sum(etat_adas==0),sum(etat_adas==1),sum(etat_adas==2),sum(etat_adas==3));

figure(50); clf;
set(gcf,'Name','05 - Fusion ADAS','NumberTitle','off');
subplot(2,1,1);
plot(t_mesure,d_mesure,'k-','LineWidth',1.4); hold on;
plot(t_mesure,d_radar,'b.');
plot(t_mesure,d_camera,'m.');
plot(t_mesure,d_fusion,'r-','LineWidth',1.5);
yline(10,'--','Seuil attention'); yline(4,'--','Seuil danger');
grid on; xlabel('Temps [s]'); ylabel('Distance [m]');
title('Comparaison des distances et resultat de fusion');
legend('Verite terrain','Radar','Camera','Fusion','Location','northeast');
subplot(2,1,2);
stairs(t_mesure,etat_adas,'LineWidth',1.5);
yticks(0:3); yticklabels({'NORMAL','ATTENTION','DANGER','INDISPONIBLE'});
ylim([-0.3 3.3]); grid on;
xlabel('Temps [s]'); ylabel('Etat ADAS');
title('Decision ADAS au cours du scenario');
if sauvegarder_figures
    exportgraphics(gcf,fullfile(dossier_results,'05_fusion_adas.png'),'Resolution',150);
end

save(fullfile(dossier_data,'donnees_fusion_adas.mat'), ...
    't_mesure','d_fusion','fusion_valide','source_fusion', ...
    'v_rel_fusion','v_rel_fusion_valide','etat_adas', ...
    'erreur_d_fusion','rmse_fusion','poids_radar','poids_camera');
fprintf('Fusion sauvegardee dans 02_DATA/donnees_fusion_adas.mat\n');
