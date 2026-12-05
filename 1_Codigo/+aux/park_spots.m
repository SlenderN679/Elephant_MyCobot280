function spots = park_spots(cfg, target, clearR, blockH, nSpots, side)
% PARK_SPOTS  Pontos de estacionamento automáticos para desimpedir o alvo:
%             LOGO À VOLTA da zona do alvo, só À FRENTE do robô, onde o braço
%             alcança, afastados uns dos outros.
%
%   spots = aux.park_spots(cfg, target, clearR, blockH)
%   spots = aux.park_spots(cfg, target, clearR, blockH, nSpots)
%   spots = aux.park_spots(cfg, target, clearR, blockH, nSpots, side)
%
%   cfg    : configuração do main_program (BASE_POSITION, BASE_YAW, Links,
%            TABLE_Z, CLEAR_SPACING, ...)
%   target : [x y z] centro do alvo no MUNDO [m]
%   clearR : raio da zona a desimpedir à volta do alvo [m]
%   blockH : altura de um bloco [m] (para testar o alcance à altura certa)
%   nSpots : (opcional) quantos pontos devolver (8 por defeito)
%   side   : (opcional) [dx dy] direção no MUNDO: só aceita pontos desse lado
%            do alvo (ex.: [1 0] = do lado +x do alvo). [] = todos os lados
%   spots  : nSpots x 2 pontos [x y] no MUNDO [m], os mais perto do alvo primeiro
%
% Como escolhe:
%   1. candidatos numa grelha de 1 cm (em anéis à volta da base), só com J1
%      dentro de J1_RANGE (atrás do robô fica a zona morta de J1 e a borda da
%      mesa: nunca se pousa lá);
%   2. fora da zona do alvo, com meia folga CLEAR_SPACING para a peça, e
%      (com side) só do lado escolhido do alvo;
%   3. ordenados pela distância ao alvo, com PREFERÊNCIA pelos que ficam PARA
%      LÁ do alvo (mais longe da base do que a zona do alvo): os primeiros
%      ficam colados à zona do alvo, do lado de fora, e as viagens são curtas;
%   4. por essa ordem, aceita um candidato se estiver a CLEAR_SPACING dos já
%      escolhidos e se o braço lá chegar (can_reach), até ter nSpots.
% Os pontos já ocupados por uma peça são evitados depois pelo clear_area.

    if nargin < 5 || isempty(nSpots), nSpots = 8; end
    if nargin < 6, side = []; end
    J1_RANGE = [-90 135];       % ângulos de J1 permitidos [graus] (0 = frente;
                                % a zona morta de J1 começa em +-165)
    R_MIN = 0.12;  R_MAX = 0.34;   % distância ao eixo da base [m] (alcance ~0,35 m)
    STEP  = 0.01;               % passo da grelha [m]

    b  = cfg.BASE_POSITION(1:2);
    L5 = cfg.Links(5);          % desvio lateral do plano do braço [m]

    % 1-2. candidatos (testes baratos primeiro)
    P = zeros(0, 2);
    for r = R_MIN:STEP:R_MAX
        % com J1 = 0 o braço chega a um objeto a distância r no ângulo
        % atan2(d, L5) (o plano do braço está L5 ao lado do eixo)
        front = cfg.BASE_YAW + atan2(sqrt(r^2 - L5^2), L5);
        a = front + (deg2rad(J1_RANGE(1)):STEP/r:deg2rad(J1_RANGE(2)));
        P = [P; b(1) + r*cos(a(:)), b(2) + r*sin(a(:)), r*ones(numel(a), 1)];   %#ok<AGROW>
    end
    dT = hypot(P(:,1) - target(1), P(:,2) - target(2));
    keep = dT >= clearR + cfg.CLEAR_SPACING/2;                    % fora da zona do alvo
    P = P(keep, :);  dT = dT(keep);
    if ~isempty(side)                                             % só do lado escolhido
        u = side(:)' / norm(side);
        ok = (P(:,1) - target(1))*u(1) + (P(:,2) - target(2))*u(2) >= 0;
        P = P(ok, :);  dT = dT(ok);
    end

    % 3. os mais perto do alvo primeiro; quem fica entre a base e o fundo da
    %    zona do alvo é penalizado pelo que lhe falta para lá chegar
    rT = hypot(target(1) - b(1), target(2) - b(2));               % alvo -> eixo da base
    score = dT + max(0, rT + clearR - P(:,3));
    [~, k] = sort(score);
    P = P(k, 1:2);

    % 4. escolher por essa ordem (can_reach, o teste caro, só quando preciso)
    spots = zeros(0, 2);
    for i = 1:size(P, 1)
        p = P(i, :);
        if ~isempty(spots) && min(hypot(spots(:,1) - p(1), spots(:,2) - p(2))) < cfg.CLEAR_SPACING
            continue;                                            % colado a outro ponto
        end
        if ~aux.can_reach(cfg, [p, cfg.TABLE_Z + blockH/2]), continue; end
        spots(end+1, :) = p;                                     %#ok<AGROW>
        if size(spots, 1) >= nSpots, break; end
    end
end