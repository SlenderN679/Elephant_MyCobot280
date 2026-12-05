function [det, img, cam] = vision_colors(sim_interface, wanted)
% VISION_COLORS  Localiza peças por COR com o sensor de visão (/Vision_sensor).
%
%   det = vision_colors(sim_interface)                    % todas as cores
%   det = vision_colors(sim_interface, 'green')           % só uma cor
%   det = vision_colors(sim_interface, {'red','blue'})    % várias cores
%   [det, img, cam] = vision_colors(...)                  % + imagem e modelo da câmara
%   det = vision_colors('foto.jpg')  ou  vision_colors(img) % TESTE numa imagem real
%         (sem câmara calibrada: world = NaN; yaw e fill medidos na própria
%          imagem, como se a câmara estivesse a olhar a direito para baixo;
%          size em pixeis). Usa os limiares COLORS_REAL. Ver test_cores.m
%
%   Cores disponíveis: 'red', 'orange', 'yellow', 'green', 'blue', 'pink'
%   (editar COLORS abaixo para ajustar os limiares de matiz/saturação).
%
%   det : struct array, um elemento por peça encontrada, com os campos
%         color - nome da cor
%         pixel - [coluna linha] do centro da mancha na imagem
%         area  - nº de pixeis da mancha
%         world - [x y z] estimado no referencial do MUNDO [m], à altura Z_PLANE
%         cam   - [x y z] posição da câmara no MUNDO [m] (para recalcular o
%                 ponto noutra altura: vision.at_height)
%         yaw   - orientação da face de cima no MUNDO [rad], entre -45 e 45
%                 graus (um quadrado repete-se a cada 90 graus); NaN se a
%                 mancha é pequena demais
%         size  - largura média da face de cima, medida à altura Z_PLANE [m]
%                 (lado de um quadrado, diâmetro de um círculo)
%         fill  - área do contorno convexo da face de cima / size^2:
%                 ~1 quadrado, ~0,79 círculo (pi/4)
%         pale  - fração dos pixeis da mancha muito claros (V >= 0,9) e já perto
%                 do limite de saturação desta cor (S < smin + 0,15): luz a
%                 mais, a cor está "lavada" e uma parte da peça pode já ter
%                 ficado de fora da máscara
%   img : imagem RGB (H x W x 3, 0..1) usada na deteção (para show_vision.m)
%   cam : modelo da câmara (W, H, f, Rc, pc, sgn) para vision.cam_map
% Como funciona
%   1. Lê a imagem do sensor e converte para HSV.
%   2. Para cada cor, cria uma máscara e separa em manchas ligadas (uma por
%      peça) com bwconncomp.
%   3. Fica só com a face de cima de cada mancha (os pixeis mais claros).
%   4. O centro da face de cima define um raio a partir da câmara; o ponto da
%      peça é onde esse raio corta a altura Z_PLANE.
%   5. Os pixeis da face de cima, passados para a mesa e desenhados numa grelha
%      de 0,5 mm vista de cima, dão com regionprops a orientação, o tamanho e a
%      forma (diâmetro de Feret mínimo e contorno convexo).
%   Precisa da Image Processing Toolbox (bwconncomp, regionprops).

    %% ===================== CONFIGURAÇÃO =====================
    TABLE_Z   = getappdata(0, 'TABLE_Z');   % altura da mesa [m], guardada pelo
    if isempty(TABLE_Z), TABLE_Z = 0; end    % main_program (setappdata); 0 por defeito
    Z_PLANE   = TABLE_Z + 0.0192;   % altura [m] da face de cima das peças (mundo):
                          % os blocos têm BLOCK_H = 0.0192 (sem os pinos)
    targetOffset = getappdata(0, 'TARGET_OFFSET');   % [dx dy] somado ao alvo verde [m]
    if numel(targetOffset) ~= 2, targetOffset = [0 0]; end
    targetOffset = targetOffset(:)';
    MIN_AREA  = 40;       % manchas com menos pixeis são ignoradas (ruído)
    SIGN      = [-1 -1];  % sinais [x y] do modelo da câmara
    FOV_DEG   = [];       % [] = ler do simulador; ou pôr à mão o ângulo de visão [graus]

    % limiares HSV: {nome, [hmin hmax], smin, vmin}  (H em 0..1; vermelho dá a volta)
    COLORS = { ...
        'red',    [0.95 0.04], 0.45, 0.15; ...
        'orange', [0.05 0.145],0.40, 0.30; ...
        'yellow', [0.145 0.21],0.40, 0.25; ...
        'green',  [0.22 0.47], 0.40, 0.15; ...
        'blue',   [0.55 0.72], 0.45, 0.15; ...
        'pink',   [0.72 0.945],0.12, 0.50 };   % até 0,945: o rosa dos blocos mede H ~0,93
    % (laranja/amarelo: com luz forte o vermelho satura e o laranja "puxa" para
    %  o amarelo: um laranja lavado mede H ~0,12-0,13 e o amarelo ~0,17, por
    %  isso a fronteira está em 0,145 e não há intervalo entre os dois)
    % limiares para as peças REAIS (Duplo), medidos em fotografias com o telemóvel;
    % voltar a medir com a câmara do braço (exposição e balanço de brancos fixos)
    COLORS_REAL = { ...
        'red',    [0.975 0.03], 0.50, 0.30; ...
        'orange', [0.035 0.085],0.50, 0.70; ...   % V alto: separa do castanho (V ~0,58)
        'yellow', [0.09 0.16],  0.50, 0.50; ...
        'green',  [0.25 0.47],  0.40, 0.20; ...
        'blue',   [0.545 0.70], 0.50, 0.30; ...   % exclui o ciano (H ~0,52); até 0,70 para o azul do simulador
        'pink',   [0.85 0.97],  0.50, 0.40 };     % desde 0,85 para o rosa do simulador (H ~0,89)
    TOP_FRAC  = 0.85;     % só conta a face de cima: pixeis com brilho >= TOP_FRAC * brilho
                          % típico da mancha (as faces laterais são mais escuras e
                          % deslocavam o centro). 0 = usar a mancha toda.
    %% =========================================================
    % modo de TESTE: em vez do simulador, uma fotografia (nome do ficheiro ou imagem)
    fromImage = ischar(sim_interface) || isstring(sim_interface) || isnumeric(sim_interface);
    if fromImage || isequal(getappdata(0, 'REAL_CAMERA'), 1)
        COLORS = COLORS_REAL;               % peças reais
    end
    if nargin < 2 || isempty(wanted), wanted = COLORS(:,1)'; end
    if ischar(wanted) || isstring(wanted), wanted = cellstr(wanted); end

    if fromImage
        img = sim_interface;
        if ischar(img) || isstring(img), img = imread(img); end
        img = im2double(img);
        if size(img, 3) == 1, img = repmat(img, [1 1 3]); end
        [H, W, ~] = size(img);
        hsv = rgb2hsv(img);
        cam = [];
        MIN_AREA = max(MIN_AREA, round(0.001*H*W));   % fotografias grandes: mais ruído
        PIX = 0.0003;   % escala fictícia [m/pixel] para medir yaw e forma na imagem
    else
        sim = sim_interface.get_connection().require('sim');
        hSensor = sim.getObject('/Vision_sensor');

        % o sensor só tem imagem depois de a simulação ter dado um passo
        for k = 1:3
            sim_interface.step_simulation();
        end

        %% ---- 1. imagem ----
        % tirar a fotografia agora: se o sensor estiver em "Explicit handling"
        % (para não renderizar a cada passo e não atrasar a simulação), é esta
        % chamada que a faz; senão só renderiza mais uma vez
        try, sim.handleVisionSensor(hSensor); catch, end
        [imageData, res] = sim.getVisionSensorImg(hSensor);
        if iscell(res), W = res{1}; H = res{2}; else, W = res(1); H = res(2); end
        % o sensor devolve os pixeis em linha (R,G,B,R,G,B,...) a começar por baixo:
        % reorganizar numa imagem H x W x 3 com a linha 1 em cima e valores 0..1;
        % depois converter para HSV (matiz, saturação, brilho), mais fácil para cores
        img = flip(permute(reshape(double(imageData(:)), 3, W, H), [3 2 1]), 1) / 255;   % H x W x 3, linha 1 = topo
        hsv = rgb2hsv(img);

        %% ---- 2. modelo da câmara (lido do simulador) ----
        % posição e orientação do sensor no mundo + distância focal f (em pixeis),
        % a partir do ângulo de visão: é o que permite passar de pixel a ponto da mesa
        M  = to_vec(sim.getObjectMatrix(hSensor, -1));      % 12 valores, matriz 3x4 por linhas
        M  = reshape(M, 4, 3)';
        if isempty(FOV_DEG)
            fov = read_fov(sim, hSensor);
        else
            fov = deg2rad(FOV_DEG);
        end
        f = (max(W, H)/2) / tan(fov/2);                     % distância focal [pixeis]
        cam = struct('W', W, 'H', H, 'f', f, 'Rc', M(:, 1:3), 'pc', M(:, 4), 'sgn', SIGN);
    end

    %% ---- 3. deteção por cor ----
    det = struct('color', {}, 'pixel', {}, 'area', {}, 'world', {}, ...
                 'cam', {}, 'yaw', {}, 'size', {}, 'fill', {}, 'pale', {});
    Hh = hsv(:,:,1);  Ss = hsv(:,:,2);  Vv = hsv(:,:,3);
    for ic = 1:size(COLORS, 1)
        name = COLORS{ic, 1};
        if ~any(strcmpi(name, wanted)), continue; end

        % 3a. máscara desta cor: pixeis com matiz no intervalo e saturação/brilho
        %     suficientes
        hr = COLORS{ic, 2};
        if hr(1) <= hr(2), inH = Hh >= hr(1) & Hh <= hr(2);
        else,              inH = Hh >= hr(1) | Hh <= hr(2);   % vermelho: dá a volta
        end
        mask = inH & Ss >= COLORS{ic, 3} & Vv >= COLORS{ic, 4};

        % 3b. separar a máscara em manchas ligadas (uma por peça); ignorar as pequenas
        %     (bwconncomp dá logo os pixeis de cada mancha: rápido mesmo com
        %     milhares de manchas de ruído)
        CC = bwconncomp(mask, 8);
        nBig = sum(cellfun(@numel, CC.PixelIdxList) >= MIN_AREA);
        if CC.NumObjects > 200 || nBig > 20
            fprintf('vision_colors: %s tem %d manchas (%d grandes): a mesa ou a luz têm esta cor?\n', ...
                    name, CC.NumObjects, nBig);
        end
        for b = 1:CC.NumObjects
            px = CC.PixelIdxList{b};
            if numel(px) < MIN_AREA, continue; end
            [rows, cols] = ind2sub([H W], px);

            % 3c. ficar só com a face de cima (os pixeis mais claros da mancha)
            rr = rows;  cc = cols;
            % (o alvo verde é plano: é todo "face de cima"; escolher só os pixeis
            %  mais claros puxava o centro para o lado mais iluminado da placa)
            if TOP_FRAC > 0 && ~strcmpi(name, 'green')
                vals = Vv(sub2ind([H W], rows, cols));
                sv   = sort(vals);
                ref  = sv(max(1, round(0.95*numel(sv))));
                top  = vals >= TOP_FRAC*ref;
                if nnz(top) >= 10, rr = rows(top);  cc = cols(top); end
            end

            % 3d. centro da face de cima -> ponto da mesa (raio da câmara cortado
            %     no plano Z_PLANE)
            u = mean(cc) - 0.5;  v = mean(rr) - 0.5;          % centro da mancha (pixeis)
            if fromImage
                P = [NaN NaN NaN];                            % sem câmara calibrada
            else
                P = vision.cam_map(cam, [u v], Z_PLANE);
                if any(isnan(P)), continue; end
                if strcmpi(name, 'green')                     % correção do alvo, medida à mão
                    P(1:2) = P(1:2) + targetOffset;           % (main_program: TARGET_OFFSET)
                end
            end

            % 3e. orientação, tamanho e forma: os pixeis da face de cima passam
            %     para a mesa (sem a perspetiva da câmara) e mede-se a região
            %     com regionprops
            yaw = NaN;  sz = NaN;  fill = NaN;
            if numel(rr) >= 20
                if fromImage                                  % na imagem (y para cima)
                    Pw = PIX * [cc, -rr];
                else
                    Pw = vision.cam_map(cam, [cc - 0.5 rr - 0.5], Z_PLANE);
                end
                [yaw, sz, fill] = shape_props(Pw(:,1), Pw(:,2));
                if fromImage, sz = sz / PIX; end              % tamanho em pixeis
            end

            % 3f. luz a mais: pixeis muito claros e quase sem saturação suficiente
            idx  = sub2ind([H W], rows, cols);
            pale = mean(Vv(idx) >= 0.9 & Ss(idx) < COLORS{ic, 3} + 0.15);

            % 3g. guardar a deteção
            if fromImage, camPos = [NaN NaN NaN]; else, camPos = cam.pc(:)'; end
            det(end+1) = struct('color', name, 'pixel', [u v], 'area', numel(rows), ...
                                'world', P, 'cam', camPos, ...
                                'yaw', yaw, 'size', sz, 'fill', fill, 'pale', pale);   %#ok<AGROW>
        end
    end

    %% ---- 4. peças reais: uma peça, duas cores ----
    % nas peças reais as faces de lado, à sombra, mudam de matiz (ex.: o lado de
    % um bloco rosa entra no vermelho) e a mesma peça aparece duas vezes. Se os
    % centros de duas manchas de cores diferentes estão a menos de ~0,7 bloco,
    % são a mesma peça: fica a maior. (Blocos encostados têm os centros a um
    % bloco inteiro de distância e ficam os dois.)
    if fromImage || isequal(getappdata(0, 'REAL_CAMERA'), 1)
        keep = true(1, numel(det));
        for i = 1:numel(det)
            for j = 1:numel(det)
                if i == j || ~keep(i) || ~keep(j) || strcmp(det(i).color, det(j).color), continue; end
                side = sqrt(max(det(i).area, det(j).area));          % lado de um bloco [px]
                if norm(det(i).pixel - det(j).pixel) < 0.7*side && det(i).area < det(j).area
                    keep(i) = false;                                  % i é um pedaço de j
                end
            end
        end
        det = det(keep);
    end
end

% =========================================================================
function [yaw, sz, fill] = shape_props(x, y)
% orientação, tamanho e forma da face de cima com regionprops.
% Os pontos (x, y) já estão na MESA [m]: desenham-se numa grelha de 0,5 mm vista
% de cima, onde um quadrado continua quadrado (na imagem da câmara, inclinada,
% não é), e mede-se essa região:
%   yaw  - ângulo do diâmetro de Feret mínimo [rad], entre -45 e 45 graus. Num
%          quadrado o diâmetro mínimo é perpendicular a duas faces, por isso dá
%          também a direção das faces; e um quadrado repete-se a cada 90 graus
%   sz   - diâmetro de Feret mínimo [m]: lado de um quadrado, diâmetro de um círculo
%   fill - área do contorno convexo / sz^2: ~1 quadrado, ~0,79 círculo (pi/4)
% (a 'Orientation' de regionprops não serve: num quadrado a elipse equivalente
%  é um círculo e o ângulo fica indefinido)
    yaw = NaN;  sz = NaN;  fill = NaN;
    % proteção: pontos fora da mesa ou uma mancha enorme (não é uma peça: ex. um
    % objeto do cenário com uma cor parecida) davam uma grelha gigante
    if ~all(isfinite(x)) || ~all(isfinite(y)) || ...
            max(x) - min(x) > 0.15 || max(y) - min(y) > 0.15
        return;
    end
    RES = 0.0005;                                  % 0,5 mm por célula
    c = round((x(:) - min(x)) / RES) + 1;          % colunas: x para a direita
    r = round((max(y) - y(:)) / RES) + 1;          % linhas: a linha 1 é o y máximo,
                                                   % para "cima" na grelha ser +y
    L = zeros(max(r), max(c));
    L(sub2ind(size(L), r, c)) = 1;                 % etiqueta 1 em todas as células:
                                                   % uma só região, mesmo com falhas
    s = regionprops(L, 'MinFeretProperties', 'ConvexArea');
    % MinFeretAngle conta no sentido dos ponteiros do relógio nesta grelha (o
    % eixo das linhas aponta para baixo); no mundo o yaw é anti-horário, daí o
    % sinal menos (confirmado no modo 0 contra o yaw real das peças)
    yaw  = deg2rad(mod(-s(1).MinFeretAngle + 45, 90) - 45);
    sz   = s(1).MinFeretDiameter * RES;
    fill = s(1).ConvexArea / max(s(1).MinFeretDiameter^2, eps);
end

function fov = read_fov(sim, hSensor)
% ângulo de visão (perspetiva) do sensor [rad]; aplica-se ao lado maior da imagem
    try,   id = sim.visionfloatparam_perspective_angle;
    catch, id = 1004;
    end
    try
        [~, v] = sim.getObjectFloatParam(hSensor, id);
    catch
        v = sim.getObjectFloatParam(hSensor, id);
    end
    v = to_vec(v);  v = v(end);
    if ~(v > 0.01 && v < pi)
        error('vision_colors: não consegui ler o ângulo de visão (%g). Definir FOV_DEG à mão.', v);
    end
    fov = v;
end

function v = to_vec(c)
% célula (ou vetor) de números -> vetor linha
    if iscell(c), v = cell2mat(c(:)'); else, v = double(c(:)'); end
end