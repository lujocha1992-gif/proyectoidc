function TapWeightsOut = TxFFEPreset_PCIe_G6(TapWeightsIn, ConfigSelect)
%TxFFEPreset_PCIe_G6  Presets de coeficientes del FFE del transmisor PCIe Gen6.
%
%   TapWeightsOut = TxFFEPreset_PCIe_G6(TapWeightsIn, ConfigSelect)
%
%   Devuelve el vector de 4 tomas [C(-2) C(-1) C(0) C(+1)] del FFE del
%   transmisor segun el preset seleccionado (Q0..Q10) definido en la
%   PCIe 6.0 Base Specification (P6BS), Tabla 8-2.
%
%   Orden de tomas:
%     C(-2), C(-1) : pre-cursores  (preshoot)
%     C(0)         : cursor principal (main)
%     C(+1)        : post-cursor   (de-enfasis)
%
%   ConfigSelect = -1  -> usa las tomas de entrada (definidas por el usuario)
%   ConfigSelect = 0..10 -> preset Q0..Q10 del estandar
%
%   Cada preset cumple  |C(-2)|+|C(-1)|+|C(0)|+|C(+1)| = 1  (normalizado),
%   que es como el estandar acota la potencia del driver.
%
%   Derivado del ejemplo oficial de MathWorks
%   "PCIe6 Transmitter/Receiver IBIS-AMI Model".

    switch ConfigSelect
        case -1,  TapWeightsOut = TapWeightsIn;                  % Definido por el usuario
        case 0,   TapWeightsOut = [ 0      0      1      0    ]; % Q0
        case 1,   TapWeightsOut = [ 0     -0.083  0.917  0    ]; % Q1
        case 2,   TapWeightsOut = [ 0     -0.167  0.833  0    ]; % Q2
        case 3,   TapWeightsOut = [ 0      0      0.917 -0.083]; % Q3
        case 4,   TapWeightsOut = [ 0      0      0.833 -0.167]; % Q4
        case 5,   TapWeightsOut = [ 0.042 -0.208  0.75   0    ]; % Q5
        case 6,   TapWeightsOut = [ 0.042 -0.125  0.708 -0.125]; % Q6
        case 7,   TapWeightsOut = [ 0.083 -0.208  0.709  0    ]; % Q7 (preset por defecto)
        case 8,   TapWeightsOut = [ 0.083 -0.25   0.667  0    ]; % Q8
        case 9,   TapWeightsOut = [ 0.083 -0.25   0.625 -0.042]; % Q9
        case 10,  TapWeightsOut = [ 0      0      1      0    ]; % Q10
        otherwise, TapWeightsOut = TapWeightsIn;
    end
end
