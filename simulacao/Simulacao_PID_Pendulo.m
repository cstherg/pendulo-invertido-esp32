%% PENDULO INVERTIDO - ANALISE DO PID
% Controle II
% Analise teorica com os mesmos ganhos utilizados no firmware.
% O degrau normalizado representa pequenas variacoes perto do topo.

clear;
clc;
close all;
format long g;

%% 1. PARAMETROS FISICOS

m = 0.0085;       % Massa adotada: kg
l = 0.29;         % Comprimento: m
g = 9.81;         % Gravidade: m/s^2

J = m*l^2;        % Inercia do modelo: kg*m^2
q = m*g*l;        % Coeficiente gravitacional: N*m

%% 2. GANHOS UTILIZADOS NO FIRMWARE

K = 0.015601;
z = 5.9888;

Kp = K*z;
Ki = 1.5*K*z^2;
Kd = K;

%% 3. FUNCOES DE TRANSFERENCIA

s = tf('s');

% Planta de referencia: torque aplicado -> deslocamento angular.
G = 1/(J*s^2 - q);

% PID continuo ideal.
Gc = tf([Kd Kp Ki], [1 0]);

% Malha aberta.
Gma = Gc*G;

% Malha fechada com realimentacao unitaria negativa.
% Forma explicita, preservando o terceiro polo e os dois zeros.
H = tf([Kd Kp Ki], [J Kd (Kp-q) Ki]);

%% 4. POLOS E ZEROS

polosPlanta = pole(G);
zerosPID = zero(Gc);
polosMF = pole(H);
zerosMF = zero(H);

estavel = all(real(polosMF) < 0);

% Caracteristicas do polo complexo no semiplano superior.
indiceComplexo = find(imag(polosMF) > 0, 1);

if ~isempty(indiceComplexo)
    sd = polosMF(indiceComplexo);
    sigma = -real(sd);
    omegaD = imag(sd);
    omegaN = abs(sd);
    zeta = sigma/omegaN;
else
    sd = NaN;
    sigma = NaN;
    omegaD = NaN;
    omegaN = NaN;
    zeta = NaN;
end

%% 5. RESPOSTA AO DEGRAU NORMALIZADO

dtSim = 0.0001;          % Intervalo entre pontos da simulacao: s
tempoFinal = 12;        % Duracao analisada: s

tempo = (0:dtSim:tempoFinal)';

[y, t] = step(H, tempo);
y = squeeze(y);
y = y(:);
t = t(:);

valorFinal = dcgain(H);

% Maior valor da resposta e instante correspondente.
[pico, indicePico] = max(y);
tempoPico = t(indicePico);

% Sobressinal em relacao ao valor final.
Mp = max(0, 100*(pico-valorFinal)/abs(valorFinal));

%% 6. TEMPO DE ACOMODACAO - FAIXA DE 2%

tolerancia = 0.02*abs(valorFinal);

limiteSuperior = valorFinal + tolerancia;
limiteInferior = valorFinal - tolerancia;

% Localiza todos os pontos fora da faixa.
indicesFora = find(abs(y-valorFinal) > tolerancia);

% Primeiro ponto depois da ultima saida da faixa.
% A permanencia e verificada ate o fim da janela simulada.
if isempty(indicesFora)
    Ts = t(1);
elseif indicesFora(end) < numel(t)
    Ts = t(indicesFora(end)+1);
else
    Ts = NaN;
end

% Indicadores calculados pela funcao do MATLAB.
info = stepinfo(y, t, valorFinal, ...
    'SettlingTimeThreshold', 0.02);

%% 7. RESULTADOS NA COMMAND WINDOW

fprintf('\n============================================\n');
fprintf('       ANALISE DO PID DO PENDULO\n');
fprintf('============================================\n');

fprintf('\nPARAMETROS FISICOS\n');
fprintf('Massa       = %.4f kg\n', m);
fprintf('Comprimento = %.2f m\n', l);
fprintf('Gravidade   = %.2f m/s^2\n', g);
fprintf('J = m*l^2   = %.8f kg*m^2\n', J);
fprintf('q = m*g*l   = %.8f N*m\n', q);

fprintf('\nPARAMETROS DA SINTONIA\n');
fprintf('K = %.6f\n', K);
fprintf('z = %.4f\n', z);

fprintf('\nGANHOS PID\n');
fprintf('Kp = K*z       = %.10f\n', Kp);
fprintf('Ki = 1.5*K*z^2 = %.14f\n', Ki);
fprintf('Kd = K         = %.6f\n', Kd);

disp(' ');
disp('PLANTA G(s):');
G

disp('CONTROLADOR Gc(s):');
Gc

disp('MALHA ABERTA Gc(s)*G(s):');
Gma

disp('MALHA FECHADA H(s):');
H

disp('POLOS DA PLANTA:');
disp(polosPlanta);

disp('ZEROS DO CONTROLADOR PID:');
disp(zerosPID);

disp('POLOS DE MALHA FECHADA:');
disp(polosMF);

disp('ZEROS DE MALHA FECHADA:');
disp(zerosMF);

if estavel
    fprintf('Modelo ideal de malha fechada: ESTAVEL.\n');
else
    fprintf('Modelo ideal de malha fechada: NAO ASSINTOTICAMENTE ESTAVEL.\n');
end

fprintf('\nCARACTERISTICAS DO PAR COMPLEXO\n');
fprintf('Sigma   = %.10f 1/s\n', sigma);
fprintf('Omega_d = %.10f rad/s\n', omegaD);
fprintf('Omega_n = %.10f rad/s\n', omegaN);
fprintf('Zeta    = %.10f\n', zeta);

fprintf('\nRESPOSTA TEORICA DA FT COMPLETA\n');
fprintf('Valor final          = %.7f\n', valorFinal);
fprintf('Pico                 = %.7f\n', pico);
fprintf('Sobressinal Mp       = %.4f %%\n', Mp);
fprintf('Instante do pico     = %.4f s\n', tempoPico);
fprintf('Acomodacao Ts (2%%)   = %.4f s\n', Ts);
fprintf('Faixa de acomodacao  = [%.4f, %.4f]\n', ...
    limiteInferior, limiteSuperior);

fprintf('\nINDICADORES DA FUNCAO STEPINFO\n');
disp(info);

fprintf('Resultados do modelo teorico, nao de medicoes da bancada.\n');
fprintf('============================================\n');

%% 8. TABELAS DE RESULTADOS

nomesGanhos = {'Kp'; 'Ki'; 'Kd'};
valoresGanhos = [Kp; Ki; Kd];

tabelaGanhos = table(nomesGanhos, valoresGanhos, ...
    'VariableNames', {'Ganho', 'Valor'});

disp('TABELA DOS GANHOS:');
disp(tabelaGanhos);

indicadores = { ...
    'Sobressinal Mp (%)'; ...
    'Acomodacao Ts - 2% (s)'; ...
    'Pico normalizado'; ...
    'Instante do pico (s)'};

valores = [Mp; Ts; pico; tempoPico];

tabelaDesempenho = table(indicadores, valores, ...
    'VariableNames', {'Indicador', 'Resultado'});

disp('TABELA DE DESEMPENHO TEORICO:');
disp(tabelaDesempenho);

%% 9. GRAFICO DA RESPOSTA COMPLETA

figure('Name', 'Resposta da FT completa', 'Color', 'w');

hResposta = plot(t, y, 'b', 'LineWidth', 1.6);
hold on;

hFinal = yline(valorFinal, 'k--', 'Valor final');
hSuperior = yline(limiteSuperior, 'r:', '+2%');
hInferior = yline(limiteInferior, 'r:', '-2%');

hPico = plot(tempoPico, pico, 'ro', ...
    'MarkerFaceColor', 'r', 'MarkerSize', 7);

if ~isnan(Ts)
    xline(Ts, '--', sprintf('Ts = %.4f s', Ts), ...
        'Color', [0.1 0.5 0.2], ...
        'HandleVisibility', 'off');
end

text(tempoPico+0.18, pico, ...
    sprintf('Mp = %.2f%%\ntp = %.4f s', Mp, tempoPico), ...
    'VerticalAlignment', 'top');

grid on;
xlim([0 6]);
xlabel('Tempo (s)');
ylabel('Resposta normalizada');
title('Resposta teorica ao degrau - FT completa');

legend([hResposta hFinal hSuperior hInferior hPico], ...
    {'Resposta', 'Valor final', '+2%', '-2%', 'Pico'}, ...
    'Location', 'southeast');

%% 10. DETALHE DA ACOMODACAO

figure('Name', 'Detalhe da acomodacao', 'Color', 'w');

plot(t, y, 'b', 'LineWidth', 1.6);
hold on;

yline(valorFinal, 'k--', 'Valor final');
yline(limiteSuperior, 'r:', '+2%');
yline(limiteInferior, 'r:', '-2%');

if ~isnan(Ts)
    xline(Ts, '--', sprintf('Ts = %.4f s', Ts), ...
        'Color', [0.1 0.5 0.2]);
end

grid on;
xlim([2 6]);
ylim([0.94 1.06]);
xlabel('Tempo (s)');
ylabel('Resposta normalizada');
title('Entrada e permanencia na faixa de acomodacao de 2%');

%% 11. POLOS E ZEROS

figure('Name', 'Polos e zeros', 'Color', 'w');
pzmap(H);
grid on;
title('Polos e zeros da malha fechada ideal');