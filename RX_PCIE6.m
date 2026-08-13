%% =====================================================================
%  MP-6159 Interfaces de Comunicaciones — Proyecto Extraclase
%  Equipo 1: PCIe        |     Rol C: RECEPTOR / VALIDACION
%  ---------------------------------------------------------------------
%  Ecualiza la senal recibida (Rol B) con un CTLE de SerDes Toolbox,
%  reabre el ojo PAM4, genera la curva de bathtub y compara los margenes
%  de tiempo y voltaje contra los minimos de conformidad del Rx PCIe Gen6.
%
%  Entregable del Rol C: "diagrama de ojo + curva de bathtub; comparar el
%  margen contra los requisitos de conformidad de PCI-SIG".
%
%  Referencias:
%    - PCIe 6.0 Base Specification (P6BS), PCI-SIG.
%       Minimos de conformidad del Rx (Tabla 8-16): 6.0 mVpp y 0.1 UI.
%    - MathWorks: serdes.CTLE (adaptacion sobre impulso -> aplicacion fija).
%
%  Requiere: MATLAB + SerDes Toolbox.
%  Uso: ejecutar DESPUES de CH_PCIE6.m (que genera pcie6_ch_waveform.mat).
%
%  NOTA: el Rx PCIe Gen6 completo tambien lleva un DFE de 16 tomas (P6BS
%  8.4.1.10). Aqui la ecualizacion es CTLE (lineal); el DFE PAM4 completo y
%  el COM estadistico se corren en la app SerDes Designer para el numero de
%  conformidad final. Este script entrega el ojo, el bathtub y los margenes.
%% =====================================================================
clear; clc; close all;

%% ------------------------------------------------------------------ %%
%  1) CARGAR LA SALIDA DEL CANAL 
%% ------------------------------------------------------------------ %%
D = load('pcie6_ch_waveform.mat');
rxWaveform     = D.rxWaveform(:);
channelImpulse = D.channelImpulse(:);
txSymbols      = D.txSymbols(:).';
dt = D.dt;  Ts = D.Ts;  sps = D.sps;  baud = D.baud;  M = D.M;
generation = D.generation;
if isfield(D,'Vswing'), Vswing = D.Vswing; else, Vswing = 0.8; end
fNyq = baud/2;
Nsym = floor(numel(rxWaveform)/sps);

% Niveles PAM4 de referencia (mismo mapeo Gray del Tx: key -> nivel)
lvlByKey  = [-1, -1/3, +1, +1/3];
refLevels = lvlByKey(txSymbols + 1);       % en {-1, -1/3, 1/3, 1}

%% ------------------------------------------------------------------ %%
%  2) ECUALIZACION DEL Rx: CTLE (SerDes Toolbox)
%% ------------------------------------------------------------------ %%
%  Con WaveType='Sample' el CTLE opera en modo FIJO, asi que:
%    (a) se ADAPTA sobre la respuesta al impulso del canal -> config optima
%    (b) se APLICA esa config fija a la forma de onda recibida
DCGain           = 0:-1:-16;               % 17 configuraciones (0..16)
PeakingGain      = 0:16;                    % ganancia de pico por config (dB)
PeakingFrequency = 0.75*fNyq;               % ~12 GHz en Gen6

ctleAdapt = serdes.CTLE( ...
    'WaveType','Impulse','SampleInterval',dt,'SymbolTime',Ts, ...
    'Mode',2, ...                           % adaptar
    'DCGain',DCGain,'PeakingGain',PeakingGain,'PeakingFrequency',PeakingFrequency, ...
    'PerformanceCriteria','maxEyeHeight');
[~, cfg] = ctleAdapt(channelImpulse);
fprintf('CTLE: configuracion adaptada = %d (de 0..%d)\n', cfg, numel(DCGain)-1);

ctle = serdes.CTLE( ...
    'WaveType','Sample','SampleInterval',dt,'SymbolTime',Ts, ...
    'Mode',1,'ConfigSelect',cfg, ...        % aplicar config fija
    'DCGain',DCGain,'PeakingGain',PeakingGain,'PeakingFrequency',PeakingFrequency);
eqWave = ctle(rxWaveform);
eqWave = eqWave(:).';

% Normalizacion (AGC ideal): llevar el nivel externo a +/-1
as    = sort(abs(eqWave));
scale = as(round(0.999*numel(as)));         % ~ nivel externo
eqN   = eqWave / scale;                      % senal normalizada

%% ------------------------------------------------------------------ %%
%  3) ALINEACION por CORRELACION CRUZADA (robusta al retardo total:
%     FFE del Tx + canal + retardo de grupo del CTLE)
%% ------------------------------------------------------------------ %%
guard   = 12;
refWave = repelem(refLevels, sps);          % forma de onda ideal (fila)
Lw      = min(numel(eqN), numel(refWave));
nfft    = 2^nextpow2(2*Lw);
XC      = real(ifft( fft(eqN(1:Lw), nfft) .* conj(fft(refWave(1:Lw), nfft)) ));
[~, kmax] = max(XC(1:Lw));                   % region de retardo positivo
lag       = kmax - 1;                        % retardo total de eqN vs referencia (muestras)

% Refinar +/-1 simbolo y barrer la fase p con la SER real
bestSER = inf; bestP = 0; bestDlag = lag;
for dd = -1:1
    for p = 0:sps-1
        k   = (guard+1):(Nsym - guard);
        idx = (k-1)*sps + (lag + dd*sps) + p + 1;
        ok  = idx >= 1 & idx <= numel(eqN);
        if ~any(ok), continue; end
        ser = mean(slicePAM4(eqN(idx(ok))) ~= refLevels(k(ok)));
        if ser < bestSER
            bestSER = ser; bestP = p; bestDlag = lag + dd*sps;
        end
    end
end
fprintf('Alineacion: retardo total = %d muestras (%.2f UI), fase optima = %d/%d\n', ...
        bestDlag, bestDlag/sps, bestP, sps);

%% ------------------------------------------------------------------ %%
%  4) DIAGRAMA DE OJO ECUALIZADO
%% ------------------------------------------------------------------ %%
plotEye(eqWave, sps, dt, Ts, sprintf('Ojo PAM4 ECUALIZADO (CTLE cfg %d) - PCIe Gen%d', cfg, generation));

%% ------------------------------------------------------------------ %%
%  5) CURVA DE BATHTUB (SER vs fase de muestreo dentro de 1 UI)
%% ------------------------------------------------------------------ %%
sigma     = 0.04;          % ruido gaussiano representativo (referido al nivel unitario)
serTarget = 1e-2;          % umbral para definir la apertura del ojo
SER = zeros(1, sps);
for p = 0:sps-1
    k   = (guard+1):(Nsym - guard);
    idx = (k-1)*sps + bestDlag + p + 1;
    ok  = idx >= 1 & idx <= numel(eqN);
    kk  = k(ok);
    s   = eqN(idx(ok)) + sigma*randn(1, sum(ok));
    SER(p+1) = max(mean(slicePAM4(s) ~= refLevels(kk)), 1e-6);
end

% Centrar la fase optima en 0 UI para leer el bathtub
shift = round(sps/2) - bestP;
SERc  = circshift(SER, shift);
xUI   = ((0:sps-1) - round(sps/2)) / sps;

figure('Name','Curva de bathtub','Color','w');
semilogy(xUI, SERc, '-o', 'LineWidth', 1.4, 'MarkerSize', 4); grid on; hold on;
yline(serTarget, '--', sprintf('SER = %g', serTarget));
xlabel('Fase de muestreo (UI)'); ylabel('Tasa de error de simbolo (SER)');
title(sprintf('Curva de bathtub - PCIe Gen%d (canal %d dB + CTLE)', generation, D.chLoss));
xlim([-0.5 0.5]); ylim([1e-6 1]);

%% ------------------------------------------------------------------ %%
%  6) MARGENES Y COMPARACION CON CONFORMIDAD PCIe Gen6
%% ------------------------------------------------------------------ %%
% (a) Ancho de ojo horizontal = fraccion de UI con SER < objetivo
eyeWidthUI = sum(SERc < serTarget) / sps;

% (b) Alto de ojo vertical (sin ruido): minima separacion entre niveles
k    = (guard+1):(Nsym - guard);
idx  = (k-1)*sps + bestDlag + bestP + 1;
ok   = idx >= 1 & idx <= numel(eqN);
kk   = k(ok);
s0   = eqN(idx(ok));                          % muestras en el punto optimo (sin ruido)
L    = [-1 -1/3 1/3 1];
gaps = nan(1,3);
for b = 1:3
    hi = s0(refLevels(kk) == L(b+1));
    lo = s0(refLevels(kk) == L(b));
    if ~isempty(hi) && ~isempty(lo), gaps(b) = min(hi) - max(lo); end
end
eyeHeightNorm = min(gaps);
eyeHeightV    = eyeHeightNorm * (Vswing/2); % referido al swing del Tx

% Minimos de conformidad del Rx PCIe Gen6 (P6BS, Tabla 8-16)
minEyeH_V  = 6.0e-3;    % 6.0 mVpp
minEyeW_UI = 0.1;       % 0.1 UI (3.125 ps)

fprintf('\n================ RESUMEN DE CONFORMIDAD (Rol C) ================\n');
fprintf('  SER minima (mejor fase)  : %.2e\n', min(SER));
fprintf('  Ancho de ojo             : %.3f UI   (min PCIe = %.2f UI)   -> %s\n', ...
        eyeWidthUI, minEyeW_UI, passfail(eyeWidthUI >= minEyeW_UI));
fprintf('  Alto de ojo (interno)    : %.1f mV   (min PCIe = %.1f mV)   -> %s\n', ...
        eyeHeightV*1e3, minEyeH_V*1e3, passfail(eyeHeightV >= minEyeH_V));
fprintf('  Timing (ps)              : %.2f ps de %.2f ps de UI\n', eyeWidthUI*Ts*1e12, Ts*1e12);
fprintf('===============================================================\n');
fprintf('NOTA: ojo geometrico sin jitter/ruido del enlace real; el piso de\n');
fprintf('6 mVpp corresponde al ojo del Rx limitado por ruido+jitter (spec).\n');

%% ==================================================================== %%
%  Funciones locales
%% ==================================================================== %%
function d = slicePAM4(s)
    % Decision por vecino mas cercano a los 4 niveles PAM4 normalizados.
    % Se fuerza la salida a VECTOR FILA: en MATLAB, indexar un vector hereda
    % la orientacion del vector indexado (no del indice), por lo que L(ix).'
    % podia quedar en columna y romper las comparaciones dec ~= refLevels(m).
    L = [-1 -1/3 1/3 1];
    [~, ix] = min(abs(s(:) - L), [], 2);   % ix: columna N x 1
    d = reshape(L(ix), 1, []);             % forzar fila 1 x N
end

function str = passfail(tf)
    if tf, str = 'CUMPLE'; else, str = 'NO CUMPLE'; end
end

function plotEye(sig, sps, dt, Ts, ttl)
    sig    = sig(:).';
    spanUI = 2;
    seg    = spanUI*sps;
    nskip  = 60*sps;                   % descartar transitorio (canal + CTLE)
    s      = sig(nskip+1:end);
    nSeg   = floor(numel(s)/seg);
    E      = reshape(s(1:nSeg*seg), seg, nSeg);
    tUI    = (0:seg-1) * dt / Ts;
    figure('Name','Diagrama de ojo','Color','w');
    plot(tUI, E, 'Color', [0.10 0.40 0.80], 'LineWidth', 0.3); grid on;
    xlabel('Tiempo (UI)'); ylabel('Amplitud (V)');
    title(ttl); xlim([0 spanUI]);
end
