%% =====================================================================
%  MP-6159 Interfaces de Comunicaciones — Proyecto Extraclase
%  Equipo 1: PCIe            |            Rol A: TRANSMISOR
%  ---------------------------------------------------------------------
%  Genera y valida una senal PAM4 conforme a PCIe Gen6 (64 GT/s) con el
%  ecualizador FFE de pre-enfasis del transmisor, usando SerDes Toolbox.
%
%  Entregable del Rol A: "script/modelo que genera la senal conforme al
%  estandar" (modulacion, tasa de simbolo, pre-enfasis).
%
%  Referencias:
%    - PCIe 6.0 Base Specification (P6BS), PCI-SIG.
%    - MathWorks: "PCIe6 Transmitter/Receiver IBIS-AMI Model".
%
%  Requiere: MATLAB + SerDes Toolbox (solo se usa serdes.FFE del toolbox;
%  el resto es MATLAB base para que corra sin dependencias extra).
%
%  Uso:   coloque este archivo junto a TxFFEPreset_PCIe_G6.m y ejecute.
%% =====================================================================
clear; clc; close all;
rng(20260730);   % semilla fija -> resultados reproducibles para el video

%% ------------------------------------------------------------------ %%
%  1) PARAMETROS DE CAPA FISICA
%% ------------------------------------------------------------------ %%
generation = 6;      % <-- 6 = Gen6 (64 GT/s) | 7 = Gen7 (128 GT/s)

switch generation
    case 6
        dataRate = 64e9;    % GT/s   (P6BS 4.2.1.1.1)
        Vswing   = 0.8;     % V, VTX-DIFF-PP pico-a-pico diferencial (P6BS Tabla 8-6)
        tr       = 7.5e-12; % s, tiempo de subida 20-80% del driver (P6BS 8.4.2.1)
    case 7
        % Gen7: 128 GT/s, PAM4, 64 GBd. La P7BS es de acceso a miembros
        % PCI-SIG (publicada jun-2025); aqui solo se ajusta la temporizacion.
        % Los presets del FFE se reutilizan de Gen6 como marcador de posicion.
        dataRate = 128e9;
        Vswing   = 0.8;
        tr       = 3.75e-12;
    otherwise
        error('generation debe ser 6 o 7');
end

M          = 4;                      % PAM4 (P6BS 4.2.1.1.1)
bitsPerSym = log2(M);                % 2 bits/simbolo
baud       = dataRate/bitsPerSym;    % 32 GBd en Gen6
Ts         = 1/baud;                 % 31.25 ps en Gen6 (P6BS Tabla 8-6)
sps        = 16;                     % muestras por simbolo (igual que el ejemplo MathWorks)
dt         = Ts/sps;                 % intervalo de muestreo
fNyq       = baud/2;                 % 16 GHz en Gen6

fprintf('PCIe Gen%d | %.0f GT/s | PAM4 | %.1f GBd | Ts = %.3f ps | fNyq = %.1f GHz\n', ...
        generation, dataRate/1e9, baud/1e9, Ts*1e12, fNyq/1e9);

%% ------------------------------------------------------------------ %%
%  2) FUENTE DE DATOS Y MAPEO PAM4 (codificacion Gray)
%% ------------------------------------------------------------------ %%
Nsym = 4096;                          % numero de simbolos a transmitir
bits = randi([0 1], 2, Nsym);         % 2 bits por simbolo  (fila 1 = MSB, fila 2 = LSB)
key  = 2*bits(1,:) + bits(2,:);       % 0..3  ->  {00,01,10,11}

% Mapeo Gray a niveles normalizados: niveles adyacentes difieren en 1 solo bit
%   00 -> -1     01 -> -1/3     11 -> +1/3     10 -> +1
lvlByKey  = [-1, -1/3, +1, +1/3];     % indexado por key (0..3)
symLevels = lvlByKey(key + 1);        % nivel normalizado por simbolo
a = (Vswing/2) * symLevels;           % amplitud en voltios  (niveles en +/- Vswing/2)

%% (opcional) Precodificacion PCIe 1/(1+D) en modulo M.
%  La P6BS exige precodificacion; ayuda al Rx (DFE) frente a rafagas de error,
%  pero NO cambia el histograma de niveles del Tx, asi que para mostrar la
%  senal se deja desactivada. Poner usePrecoder = true para incluirla.
usePrecoder = false;
if usePrecoder
    q = zeros(1, Nsym);
    prev = 0;
    for n = 1:Nsym
        q(n) = mod(key(n) - prev, M);   % 1/(1+D) mod M
        prev = q(n);
    end
    a = (Vswing/2) * lvlByKey(q + 1);
end

%% ------------------------------------------------------------------ %%
%  3) PULSO NRZ + CONFORMADO DE FLANCO (bloque AnalogOut del Tx)
%% ------------------------------------------------------------------ %%
x = repelem(a, sps);                  % ZOH: pulso rectangular de 1 UI (16 muestras/simbolo)

% Aproximacion de 1er orden al tiempo de subida del driver (tr 20-80%).
% Para una respuesta tipo RC:  tr(20-80%) ~= 1.386 * tau  ->  tau = tr/1.386.
tau   = tr/1.386;
alpha = 1 - exp(-dt/tau);
xAO   = filter(alpha, [1 -(1-alpha)], x);   % senal a la salida del AnalogOut

%% ------------------------------------------------------------------ %%
%  4) FFE DEL TRANSMISOR — PRE-ENFASIS  
%% ------------------------------------------------------------------ %%
%  4 tomas: [C(-2) C(-1) C(0) C(+1)] = 2 pre-cursores, 1 main, 1 post-cursor.
%  Se atenua el cursor principal para "levantar" las altas frecuencias
%  (pre-enfasis) y compensar la perdida de insercion del canal (Rol B).
preset     = 7;                                     % Q7 (P6BS Tabla 8-2)
tapWeights = TxFFEPreset_PCIe_G6([0 0 1 0], preset);
fprintf('FFE preset Q%d -> tomas = [%s]\n', preset, num2str(tapWeights));

ffe = serdes.FFE( ...
    'WaveType',       'Sample',   ... % procesa muestra a muestra (dominio del tiempo)
    'SymbolTime',     Ts,         ... % separacion entre tomas = 1 UI
    'SampleInterval', dt,         ...
    'TapWeights',     tapWeights, ...
    'Normalize',      false);         % los presets ya estan normalizados (|suma| = 1)

y = ffe(xAO(:));                       % senal PAM4 pre-enfatizada, lista para transmitir
y = y(:).';


%% ------------------------------------------------------------------ %%
%  5) VISUALIZACION
%% ------------------------------------------------------------------ %%
% (a) Respuesta en frecuencia del FFE (via FFT, sin toolboxes extra):
%     debe mostrar realce hacia Nyquist = pre-enfasis.
hEff = zeros(1, (numel(tapWeights)-1)*sps + 1);
hEff(1:sps:end) = tapWeights;
Nfft  = 8192;
H     = fft(hEff, Nfft);
fAxis = (0:Nfft-1) * (1/dt) / Nfft;
half  = 1:Nfft/2;
figure('Name','FFE Tx - Respuesta en frecuencia','Color','w');
plot(fAxis(half)/1e9, 20*log10(abs(H(half))/max(abs(H(half)))), 'LineWidth', 1.4);
grid on; hold on;
xline(fNyq/1e9, '--', 'Nyquist');
xlabel('Frecuencia (GHz)'); ylabel('Magnitud normalizada (dB)');
title(sprintf('Pre-enfasis del FFE del Tx - PCIe Gen%d, preset Q%d', generation, preset));
xlim([0 2*fNyq/1e9]);

% (b) Formas de onda: antes y despues del FFE (primeros ~40 simbolos)
nShow = 40*sps;
t = (0:nShow-1) * dt * 1e12;   % ps
figure('Name','Formas de onda del Tx','Color','w');
subplot(2,1,1);
plot(t, xAO(1:nShow), 'LineWidth', 1.0); grid on;
ylabel('Voltios'); title('Salida del driver sin FFE - 4 niveles PAM4');
subplot(2,1,2);
plot(t, y(1:nShow), 'LineWidth', 1.0); grid on;
xlabel('Tiempo (ps)'); ylabel('Voltios');
title('Senal transmitida con FFE (pre-enfasis) - transiciones realzadas');

% (c) Diagramas de ojo del Tx (2 UI): sin FFE vs con FFE
plotEye(xAO, sps, dt, Ts, 'Ojo PAM4 a la salida del driver (sin FFE)');
plotEye(y,   sps, dt, Ts, sprintf('Ojo PAM4 del Tx con FFE (Q%d) - PCIe Gen%d', preset, generation));

%% ------------------------------------------------------------------ %%
%  6) ENTREGA A ROL B canal/validacion
%% ------------------------------------------------------------------ %%
txWaveform = y;                                  
save('pcie6_tx_waveform.mat', ...
     'txWaveform','dt','Ts','sps','baud','M','Vswing','tapWeights','preset','generation');
fprintf('Senal del Tx guardada en pcie6_tx_waveform.mat (%d muestras)\n', numel(y));

%% ==================================================================== %%
%  Funcion local: diagrama de ojo sin dependencias adicionales
%% ==================================================================== %%
function plotEye(sig, sps, dt, Ts, ttl)
    spanUI = 2;                       % ancho del ojo en UI
    seg    = spanUI*sps;
    nskip  = 30*sps;                  % descartar transitorio inicial (flanco + FFE)
    s      = sig(nskip+1:end);
    nSeg   = floor(numel(s)/seg);
    E      = reshape(s(1:nSeg*seg), seg, nSeg);
    tUI    = (0:seg-1) * dt / Ts;     % eje en UI
    figure('Name','Diagrama de ojo del Tx','Color','w');
    plot(tUI, E, 'Color', [0.10 0.40 0.80], 'LineWidth', 0.3); grid on;
    xlabel('Tiempo (UI)'); ylabel('Amplitud (V)');
    title(ttl); xlim([0 spanUI]);
end
