%% Contrôle hors ligne des résultats enregistrés, sans relancer Simulink
racine = fileparts(fileparts(mfilename('fullpath')));
lire = @(nom) load(fullfile(racine,'02_DATA',['donnees_' nom '.mat']));
S = lire('scenario'); R = lire('radar'); C = lire('camera');
U = lire('ultrasons'); F = lire('fusion_adas'); W = lire('pour_simulink');
t = S.t_mesure(:); ref = S.d_mesure(:);
assert(isequal(t,R.t_mesure(:),C.t_mesure(:),U.t_mesure(:),F.t_mesure(:)));
% Les quatre matrices doivent reproduire les signaux avant leur lecture.
noms = {'sim_d_radar','sim_d_camera','sim_d_fusion','sim_etat_adas'};
valeurs = {R.d_radar,C.d_camera,F.d_fusion,double(F.etat_adas)};
for j = 1:4
    assert(isequaln(W.(noms{j}),[t valeurs{j}(:)]),noms{j});
end
% Une valeur absente ne doit pas être prise pour une distance nulle.
mesures = [R.d_radar(:) C.d_camera(:) U.d_US(:) F.d_fusion(:)];
capteurs = {'Radar','Camera','Ultrasons','Fusion'};
erreur = @(x) sqrt(mean(x.^2));
for j = 1:4
    ok = isfinite(mesures(:,j));
    delta = mesures(ok,j)-ref(ok);
    fprintf('%s : %d cycles, RMSE %.6f m, max %.6f m\n', ...
        capteurs{j},nnz(ok),erreur(delta),max(abs(delta)));
end
% Effet du choix du pic sans interpolation sur les trames filtrees.
N = R.N_radar;
h = 0.5*(1-cos(2*pi*(0:N-1)'/N));
freq = (0:N-1)'*R.Fs_radar/N;
bande = find(freq>=60 & freq<=3200);
spectre = abs(fft(R.radar_filtre.*h,N,1));
[~,ind] = max(spectre(bande,:),[],1);
d_bin = 3e8*freq(bande(ind(:)))/(2*R.pente_S);
ok = logical(R.radar_valide(:));
fprintf('Radar sans interpolation %.6f m\n',erreur(d_bin(ok)-ref(ok)));
% Reproduction de P05, puis arrondi des distances avant decision.
x = F.d_fusion(:);
% Contrôler la pondération et les cas où un capteur manque.
r = R.d_radar(:); c = C.d_camera(:);
vr = logical(R.radar_valide(:)) & isfinite(r);
vc = logical(C.camera_valide(:)) & isfinite(c);
attendu = NaN(size(t));
attendu(vr) = r(vr);
attendu(vc) = c(vc);
deux = vr & vc;
attendu(deux) = (F.poids_radar*r(deux) + F.poids_camera*c(deux)) ...
    / (F.poids_radar + F.poids_camera);
assert(isequaln(attendu,x),'Distance fusionnée incohérente.');
etat = @(d) double(d<=10)+double(d<=4)+3*double(~isfinite(d));
assert(isequal(etat(x),double(F.etat_adas(:))));
ok = isfinite(x);
for q = [1 0.5 0.1 0.01]
    xq = q*round(x/q);
    change = etat(xq)~=etat(x);
    fprintf('Pas %.2f m, RMSE arrondi %.6f m, RMSE totale %.6f m, %d changements\n', ...
        q,erreur(xq(ok)-x(ok)),erreur(xq(ok)-ref(ok)),nnz(change));
    if any(change)
        disp(t(change).')
    end
end
