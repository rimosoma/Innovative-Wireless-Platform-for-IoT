% =========================================================================
% Script Principale: Valutazione Architettura Master-Slave (Infrastructure-Free)
% Ispirato al Paper 1, applicato al Dataset del Paper 2.
% =========================================================================

clear; clc; close all;

%% 1. PARAMETRI DI SIMULAZIONE
num_drones_total = 7; 
num_anchors_fixed = 8;
num_steps = 30; % Numero di punti della traiettoria per ogni file

% Range di Master da valutare (minimo 3 per localizzazione 3D/2D)
master_counts = [3, 4, 5, 6]; 

% Preallocazione risultati RMSE
rmse_baseline = zeros(1, num_steps);
rmse_masters = zeros(length(master_counts), num_steps);

%% 2. CARICAMENTO DATI (Adattato per Env0 - Flying Straight - Ch2)
disp('Tentativo di caricamento file .mat reali...');
try
    % Funzione helper (anonima) per estrarre la variabile dal file .mat 
    % indipendentemente da come è stata nominata internamente all'epoca del salvataggio
    load_mat_var = @(filename) getfield(load(filename), char(fieldnames(load(filename))));
    
    % Caricamento Ground Truth (Droni)
    pos_ground_truth = load_mat_var('Position_label_ch2.mat'); % Atteso: 3x7x30
    
    % Caricamento Distanze Droni-Droni (UWB reciproco) -> Il file che hai caricato
    dist_drone_drone = load_mat_var('Distance_label_label_ch2.mat'); % Atteso: 7x7x30
    
    % Caricamento Dati Baseline (Ancore fisse)
    pos_anchors = load_mat_var('Anchors.mat'); % Atteso: 3x8
    dist_anchor_drone = load_mat_var('Distance_anchor_label_ch2.mat'); % Atteso: 8x7x30
    
    disp('Caricamento dati completato con successo dai file .mat!');
catch ME
    warning('Alcuni file .mat non sono presenti nella cartella corrente. Generazione dati fittizi per procedere con il test.');
    % --- INIZIO GENERAZIONE DATI FITTIZI PER TEST ---
    pos_anchors = rand(3, 8) * 20; % 8 ancore in una stanza 20x20
    pos_ground_truth = rand(3, 7, num_steps) * 10; % 7 droni
    dist_anchor_drone = zeros(8, 7, num_steps);
    dist_drone_drone = zeros(7, 7, num_steps);
    
    for t = 1:num_steps
        for d = 1:num_drones_total
            % Distanze vere + rumore Gaussiano (UWB) per le ancore fisse
            for a = 1:num_anchors_fixed
                dist_anchor_drone(a, d, t) = norm(pos_anchors(:, a) - pos_ground_truth(:, d, t)) + randn()*0.1;
            end
            % Distanze vere + rumore Gaussiano per Drone-to-Drone
            for d2 = 1:num_drones_total
                if d ~= d2
                    dist_drone_drone(d, d2, t) = norm(pos_ground_truth(:, d, t) - pos_ground_truth(:, d2, t)) + randn()*0.1;
                end
            end
        end
    end
    % --- FINE GENERAZIONE DATI FITTIZI ---
end

%% 3. CALCOLO BASELINE (Architettura Paper 2 - Ancore Fisse)
disp('Calcolo della Baseline (Ancore Fisse)...');
for t = 1:num_steps
    error_step = 0;
    for d = 1:num_drones_total
        % Vettori per la multilaterazione
        anchors_pos = pos_anchors;
        
        % MODIFICA QUI: sposta i due punti (:) come primo indice per prendere le 8 distanze
        distances = dist_anchor_drone(:, d, t); 
        
        % Calcolo posizione stimata
        est_pos = solve_multilateration(anchors_pos, distances);
        
        % Errore euclideo (Estrazione Drone x Coordinate x Tempo)
        true_pos = squeeze(pos_ground_truth(d, :, t));
        error_step = error_step + norm(est_pos(:) - true_pos(:))^2;
    end
    % RMSE per questo time-step
    rmse_baseline(t) = sqrt(error_step / num_drones_total);
end
avg_rmse_baseline = mean(rmse_baseline);
fprintf('RMSE Medio Baseline: %.3f m\n', avg_rmse_baseline);

%% 4. CALCOLO ARCHITETTURA PROPOSTA (Master-Slave / Paper 1)
disp('Calcolo Architettura Infrastructure-Free (Master-Slave)...');

for m_idx = 1:length(master_counts)
    N = master_counts(m_idx); % Numero di Master
    
    % --- DEFINIZIONE INDICI (Questa era la parte cancellata/mancante!) ---
    masters_indices = 1:N;
    slaves_indices = (N+1):num_drones_total;
    
    for t = 1:num_steps
        error_step = 0;
        
        % Estrazione posizioni Master: estraiamo e trasponiamo (') per farla diventare 3xN
        pos_masters = squeeze(pos_ground_truth(masters_indices, :, t))';
        
        for s = slaves_indices
            % 1. Distanze perfette prese dal dataset
            dist_perfette = dist_drone_drone(masters_indices, s, t);
            
            % 2. Simuliamo un sensore UWB reale aggiungendo rumore Gaussiano (es. std 15 cm)
            rumore_uwb = randn(length(masters_indices), 1) * 0.15; 
            distances_to_masters = dist_perfette + rumore_uwb;
            
            % 3. Localizzazione
            est_pos_slave = solve_multilateration(pos_masters, distances_to_masters);
            
            % 4. Errore euclideo (Estrazione Slave x Coordinate x Tempo)
            true_pos_slave = squeeze(pos_ground_truth(s, :, t));
            error_step = error_step + norm(est_pos_slave(:) - true_pos_slave(:))^2;
        end
        
        % RMSE per gli slave in questo time-step
        rmse_masters(m_idx, t) = sqrt(error_step / length(slaves_indices));
    end
    fprintf('RMSE Medio con %d Masters: %.3f m\n', N, mean(rmse_masters(m_idx, :)));
end

%% 5. VISUALIZZAZIONE DEI RISULTATI
figure('Name', 'Confronto Prestazioni Localizzazione', 'Color', 'w');
hold on; grid on;

% Plot Baseline
plot(1:num_steps, rmse_baseline, 'k--', 'LineWidth', 2, 'DisplayName', 'Baseline (8 Ancore Fisse)');

% Plot Configurazioni Master
colors = lines(length(master_counts));
for m_idx = 1:length(master_counts)
    plot(1:num_steps, rmse_masters(m_idx, :), 'Color', colors(m_idx,:), ...
         'LineWidth', 1.5, 'DisplayName', sprintf('Sciame: %d Master', master_counts(m_idx)));
end

xlabel('Time Step (Punti della traiettoria)', 'Interpreter', 'latex', 'FontSize', 12);
ylabel('RMSE (Metri)', 'Interpreter', 'latex', 'FontSize', 12);
title('Confronto Architetture: Ancore Fisse vs Sciame Master-Slave', 'FontSize', 14);
legend('Location', 'best');
set(gca, 'FontSize', 11);

% Bar plot riassuntivo
figure('Name', 'RMSE Medio Complessivo', 'Color', 'w');
avg_rmse_all = [avg_rmse_baseline, mean(rmse_masters, 2)'];
labels = {'Baseline (8 Ancore)', '3 Master', '4 Master', '5 Master', '6 Master'};
bar(avg_rmse_all, 'FaceColor', [0.2 0.6 0.8]);
set(gca, 'XTickLabel', labels);
ylabel('RMSE Medio (m)', 'Interpreter', 'latex', 'FontSize', 12);
title('Confronto Prestazioni Medie', 'FontSize', 14);
grid on;