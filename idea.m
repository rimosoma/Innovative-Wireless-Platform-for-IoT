% =========================================================================
% SOLVE_MULTILATERATION: Algoritmo di Posizionamento a Minimi Quadrati
% =========================================================================
% 
% SCOPO DEL PROGETTO E DEL DATASET:
% Questo algoritmo fa da ponte tra due concetti teorici esplorati in due 
% paper distinti:
% 1. L'idea (dal Paper 1) di creare uno sciame di droni "infrastructure-free", 
%    dove alcuni droni fungono da ancore mobili ("Master") e altri 
%    calcolano la propria posizione in base a essi ("Slave").
% 2. I dati fisici reali (dal Paper 2), che originariamente fornivano le
%    distanze UWB tra droni e ancore fisse a terra.
%
% Noi usiamo questo dataset in modo "creativo": scartiamo le ancore fisse a 
% terra e diamo in pasto a questo algoritmo solo le distanze UWB misurate 
% tra drone e drone. In questo modo, le posizioni dei droni Master (refs_pos)
% fungono da riferimento per stimare la posizione incognita degli Slave.
%
% COME FUNZIONA L'IMPLEMENTAZIONE (Sezione per Sezione):
% 
% -> 1. Sanitizzazione e Controllo: I dati estratti da matrici 3D (come il
%       nostro dataset 7x3x30) possono arrivare con dimensioni "fantasma" 
%       (es. 3xNx1). La prima parte del codice pulisce gli input (usando 
%       squeeze e trasposizioni) per garantire che la matematica successiva 
%       non generi errori di compatibilità matriciale.
%
% -> 2. Controllo Condizioni Minime: Controlla che le distanze corrispondano
%       ai riferimenti forniti. Per risolvere un punto in 3D senza ambiguità
%       matematiche (es. due intersezioni sferiche possibili), il sistema 
%       richiede un minimo di 4 master (o 3 per una stima pseudoinversa).
%
% -> 3. Linearizzazione (Matrici Gamma e H): La formula della distanza 
%       euclidea è non lineare (comporta radici quadrate e potenze). 
%       Seguendo le Equazioni 4, 5 e 6 del Paper 2, il codice introduce una 
%       variabile fittizia (R = x^2 + y^2 + z^2) per trasformare il problema 
%       in un banale sistema lineare del tipo A*x = b (qui chiamato Gamma*phi = H).
%
% -> 4. Risoluzione ai Minimi Quadrati (Least Squares): Poiché potremmo avere 
%       più equazioni (es. 6 master) che incognite (4 incognite: x,y,z,R), 
%       il sistema è sovradeterminato. L'operatore "\" di MATLAB calcola la 
%       soluzione che minimizza l'errore globale (Eq. 7 del Paper 2).
%
% INPUT:
%   refs_pos  : Matrice (3 x N) con coordinate (x,y,z) dei Master/Ancore.
%   distances : Vettore colonna (N x 1) delle distanze UWB misurate.
%
% OUTPUT:
%   est_pos   : Vettore colonna (3 x 1) con la posizione stimata (x,y,z).
% =========================================================================