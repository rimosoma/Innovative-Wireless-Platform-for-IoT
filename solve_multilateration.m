function est_pos = solve_multilateration(refs_pos, distances)
% SOLVE_MULTILATERATION Calcola la posizione tramite Minimi Quadrati (Least Squares)
% Implementazione basata sull'equazione (7) del Paper 2.
%
% INPUT:
%   refs_pos: Matrice (3 x N) con le coordinate (x,y,z) dei nodi di riferimento 
%             (Ancore o Droni Master)
%   distances: Vettore colonna (N x 1) delle distanze UWB misurate
%
% OUTPUT:
%   est_pos: Vettore colonna (3 x 1) con la posizione stimata (x,y,z)

    % --- Sanitizzazione degli input ---
    % Rimuoviamo eventuali dimensioni extra in caso di slicing da matrici 3D (es. 3xNx1 diventa 3xN)
    refs_pos = squeeze(refs_pos);
    
    % Forziamo le distanze ad essere rigorosamente un vettore colonna
    distances = distances(:);
    
    % Se la matrice delle posizioni è stata passata trasposta (N x 3 invece di 3 x N), la raddrizziamo
    if size(refs_pos, 1) ~= 3 && size(refs_pos, 2) == 3
        refs_pos = refs_pos';
    end

    % Controllo input
    if size(refs_pos, 2) ~= length(distances)
        error('Il numero di riferimenti (N=%d) deve coincidere con il numero di distanze misurate (N=%d).', size(refs_pos, 2), length(distances));
    end
    
    num_refs = length(distances);
    
    % Servono almeno 4 punti per risolvere in 3D senza ambiguità.
    % Se abbiamo 3 master, il sistema risulterà indeterminato su un asse o 
    % darà un'approssimazione pseudoinversa.
    if num_refs < 3
        warning('Sono necessari almeno 3 riferimenti. Ritorno coordinate nulle.');
        est_pos = [0; 0; 0];
        return;
    end

    % Costruzione delle matrici Gamma (Gamma) ed H (come da Eq 4, 5, 6 del Paper 2)
    % Trasformiamo le equazioni non lineari sferiche in lineari
    Gamma = zeros(num_refs, 4);
    H = zeros(num_refs, 1);
    
    for i = 1:num_refs
        x_i = refs_pos(1, i);
        y_i = refs_pos(2, i);
        z_i = refs_pos(3, i);
        d_i = distances(i);
        
        Gamma(i, :) = [-2*x_i, -2*y_i, -2*z_i, 1];
        H(i) = d_i^2 - x_i^2 - y_i^2 - z_i^2;
    end
    
    % Risoluzione tramite Least Squares Standard (Eq. 7: phi = (Gamma^T * Gamma)^-1 * Gamma^T * H)
    % MATLAB usa l'operatore \ (backslash) per calcolare la pseudoinversa in modo efficiente e stabile
    phi = Gamma \ H;
    
    % Il vettore phi contiene [x, y, z, R]. A noi interessano solo i primi 3
    est_pos = phi(1:3);
    
    % Assicuriamoci definitivamente che l'output sia un vettore colonna 3x1
    est_pos = est_pos(:);

end