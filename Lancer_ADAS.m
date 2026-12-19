% Lancer depuis MATLAB avec le bouton Run.
projet_adas = fileparts(mfilename('fullpath'));
scripts_adas = fullfile(projet_adas,'01_MATLAB');
if isempty(which('fir1')) || isempty(which('butter'))
    error('Signal Processing Toolbox est nécessaire pour le filtrage.');
end

% Main calcule les alertes. Les ultrasons sont évalués séparément.
run(fullfile(scripts_adas,'Main_ADAS.m'));
run(fullfile(scripts_adas,'P03_Ultrasons.m'));
run(fullfile(scripts_adas,'P07_Verification.m'));

% Les calculs MATLAB restent consultables si Simulink est absent.
if license('test','Simulink') && ~isempty(ver('simulink'))
    run(fullfile(projet_adas,'04_SIMULINK','P06_Construction_Simulink.m'));
else
    warning('Simulink indisponible. Les résultats MATLAB sont enregistrés.');
end
