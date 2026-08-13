%% =====================================================================
%  MP-6159 Interfaces de Comunicaciones — Proyecto Extraclase
%  Equipo 1: PCIe            |            Rol B: CANAL
%  ---------------------------------------------------------------------
%  Modela un canal de interconexion PCIe Gen6 representativo (perdida de
%  insercion de una traza de PCB) con serdes.ChannelLoss, lo aplica a la
%  senal del transmisor (Rol A) y entrega la forma de onda recibida al
%  receptor (Rol C).
%
%  Entregable del Rol B: "modelo de canal parametrizado y justificado con
%  la especificacion del estandar".
%
%  Referencias:
%    - PCIe 6.0 Base Specification (P6BS), PCI-SIG (8.4.1.x).
%    - MathWorks: "PCIe6 Transmitter/Receiver IBIS-AMI Model" (usa 24 dB).
%    - MathWorks: "Analog Channel Loss in SerDes System".
%
%  Requiere: MATLAB + SerDes Toolbox.
%  Uso: ejecutar DESPUES de TX_PCIE6.m (que genera pcie6_tx_waveform.mat).
%% =====================================================================
clear; clc; close all;

%% ------------------------------------------------------------------ %%
%  1) CARGAR LA SENAL DEL TRANSMISOR 
%% ------------------------------------------------------------------ %%
D = load('pcie6_tx_waveform.mat');
txWaveform = D.txWaveform(:);
dt = D.dt;  Ts = D.Ts;  sps = D.sps;  baud = D.baud;  M = D.M;
generation = D.generation;
if isfield(D,'Vswing'), Vswing = D.Vswing; else, Vswing = 0.8; end
fNyq = baud/2;
Nsym = numel(txWaveform)/sps;

% Referencia de simbolos: se pasa al Rol C para medir BER/bathtub.
% Si el TX no la guardo, se regenera con la misma semilla (ver TX_PCIE6.m).
if isfield(D,'txSymbols')
    txSymbols = D.txSymbols(:).';
else
    SEED_REF = 20260730;                 % <-- debe coincidir con TX_PCIE6.m
    rng(SEED_REF);
    b = randi([0 1], 2, Nsym);
    txSymbols = 2*b(1,:) + b(2,:);
    warning('txSymbols no venia en el .mat; regenerado con semilla %d.', SEED_REF);
end

%% ------------------------------------------------------------------ %%
%  2) PARAMETROS DEL CANAL (PCIe Gen6, P6BS)
%% ------------------------------------------------------------------ %%
%  Escenario UNICO y representativo (el enunciado pide alcance acotado, sin
%  barrido de sensibilidad). Perdida de insercion a Nyquist:
%    - Maximo base + tarjeta CEM = 28 dB (P6BS 8.4.1.4)
%    - Ejemplo oficial de MathWorks (PCIe6) usa 24 dB
%    - Aqui: 16 dB = enlace de alcance corto representativo.
%  Se puede subir a 24 para replicar el caso del ejemplo (el ojo exigira el
%  DFE completo de 16 tomas del Rx, que se corre en la app SerDes Designer).
chLoss = 16;          % dB @ Nyquist
Zdiff  = 85;          % Ohm, impedancia diferencial del canal (P6BS 8.4.1.2) [informativo]
Rterm  = 50;          % Ohm, terminacion single-ended del modelo de perdida

channel = serdes.ChannelLoss( ...
    'Loss',            chLoss, ...
    'dt',              dt, ...
    'TargetFrequency', fNyq, ...
    'TxR', Rterm, 'TxC', 1e-14, ...
    'RxR', Rterm, 'RxC', 1e-14);

h = channel.impulse;      % respuesta al impulso del canal
h = h(:);

fprintf('Canal PCIe Gen%d | perdida = %d dB @ %.0f GHz | %d muestras de impulso\n', ...
        generation, chLoss, fNyq/1e9, numel(h));

%% ------------------------------------------------------------------ %%
%  3) PERDIDA DE INSERCION S21 (figura que JUSTIFICA el modelo)
%% ------------------------------------------------------------------ %%
Nfft = 2^nextpow2(16*numel(h));
Hf   = fft(h, Nfft);
f    = (0:Nfft-1) * (1/dt) / Nfft;
half = 1:Nfft/2;
IL   = 20*log10(abs(Hf)/abs(Hf(1)));        % relativo a DC

figure('Name','Canal - Perdida de insercion','Color','w');
plot(f(half)/1e9, IL(half), 'LineWidth', 1.6); grid on; hold on;
xline(fNyq/1e9, '--', 'Nyquist');
yline(-chLoss, ':', sprintf('-%d dB', chLoss));
xlabel('Frecuencia (GHz)'); ylabel('Perdida de insercion S_{21} (dB)');
title(sprintf('Canal PCIe Gen%d - perdida de insercion (%d dB @ %.0f GHz)', ...
      generation, chLoss, fNyq/1e9));
xlim([0 2*fNyq/1e9]); ylim([-60 3]);

%% ------------------------------------------------------------------ %%
%  4) APLICAR EL CANAL A LA SENAL DEL Tx (convolucion lineal)
%% ------------------------------------------------------------------ %%
% Normalizar la respuesta a ganancia DC unitaria: un canal pasivo no atenua
% en DC; la perdida crece con la frecuencia. Asi se preservan los niveles y
% el cierre del ojo se debe solo a la ISI (perdida de alta frecuencia).
hn   = h / sum(h);
rxCh = conv(txWaveform, hn);
rxCh = rxCh(1:numel(txWaveform));     % recortar al largo original

%% ------------------------------------------------------------------ %%
%  5) VISUALIZACION: ojo a la salida del canal (deberia estar CERRADO)
%% ------------------------------------------------------------------ %%
plotEye(txWaveform, sps, dt, Ts, 'Ojo PAM4 a la ENTRADA del canal (salida del Tx)');
plotEye(rxCh,       sps, dt, Ts, sprintf('Ojo PAM4 a la SALIDA del canal (%d dB, sin ecualizar Rx)', chLoss));

%% ------------------------------------------------------------------ %%
%  6) ENTREGA AL ROL C (receptor / validacion)
%% ------------------------------------------------------------------ %%
rxWaveform     = rxCh;                 %  entrada al receptor
channelImpulse = hn;                   %  para adaptar el CTLE del Rx
save('pcie6_ch_waveform.mat', ...
     'rxWaveform','channelImpulse','txSymbols', ...
     'dt','Ts','sps','baud','M','Vswing','generation','chLoss');
fprintf('Salida del canal guardada en pcie6_ch_waveform.mat (%d muestras)\n', numel(rxCh));

%% ==================================================================== %%
%  Funcion local: diagrama de ojo sin dependencias adicionales
%% ==================================================================== %%
function plotEye(sig, sps, dt, Ts, ttl)
    sig    = sig(:).';
    spanUI = 2;
    seg    = spanUI*sps;
    nskip  = 40*sps;                   % descartar transitorio inicial
    s      = sig(nskip+1:end);
    nSeg   = floor(numel(s)/seg);
    E      = reshape(s(1:nSeg*seg), seg, nSeg);
    tUI    = (0:seg-1) * dt / Ts;
    figure('Name','Diagrama de ojo','Color','w');
    plot(tUI, E, 'Color', [0.10 0.40 0.80], 'LineWidth', 0.3); grid on;
    xlabel('Tiempo (UI)'); ylabel('Amplitud (V)');
    title(ttl); xlim([0 spanUI]);
end
