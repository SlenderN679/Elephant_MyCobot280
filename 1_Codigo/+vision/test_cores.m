% TEST_CORES  Testar a deteção por cor (vision.vision_colors) numa fotografia
%             das peças reais, sem o simulador.
%
% Correr na pasta do projeto (a mesma do main_program). Mostra:
%   1. (opcional) escolher à mão a zona da mesa: o que fica de fora (chão,
%      sofá, moldura do quadro) é apagado e não conta;
%   2. as manchas encontradas, com a cor, o yaw e o "fill" (quadrado ~1,
%      redondo ~0,8), numa figura e numa tabela;
%   3. (opcional) clicar em pontos da imagem para ler o RGB e o HSV, para
%      afinar os limiares COLORS_REAL em vision_colors.m.
%
% Sem câmara calibrada, a ESCALA vem do tamanho conhecido de um bloco Duplo
% 2x2 (BLOCK_MM): mede-se o lado dos blocos na imagem (em pixeis) e daí sai
% quantos mm vale um pixel. Com uma origem e um eixo x escolhidos à mão
% (ex.: o eixo da base do robô e um ponto à frente dele), as posições saem em
% mm nesse referencial. Só é exato com a câmara a olhar a direito para baixo:
% inclinada, a escala muda ao longo da imagem (perspetiva).

clear; close all;

FOTO      = 'foto1.jpeg';         % fotografia a testar (na pasta do projeto)
USAR_ROI  = 0;                   % 1 - desenhar o contorno da mesa antes de detetar
                                 % (0 = usar a imagem toda)
CORES     = {};                  % {} = todas; ex.: {'yellow', 'pink'}
BLOCK_MM  = 31.8;                % lado de um bloco Duplo 2x2 [mm] (passo dos pinos 16 mm)
% referencial automático: origem num CANTO da imagem e eixo x ao longo de um lado
CANTO     = 'inf-dir';           % 'inf-dir', 'inf-esq', 'sup-dir', 'sup-esq'
X_DIR     = 'cima';              % para onde aponta x: 'cima', 'baixo', 'esq', 'dir'
                                 % (y fica 90 graus à esquerda de x, como no mundo)

%% 1. imagem e zona de interesse
img = im2double(imread(FOTO));
imgOrig = img;                           % para mostrar ao lado, sem marcas
if USAR_ROI
    figure('Name', 'Zona da mesa');  imshow(img);
    title('Desenhar o contorno da mesa (clique em cada canto; duplo clique fecha)');
    roi = roipoly;                       % Image Processing Toolbox
    close(gcf);
    img(repmat(~roi, [1 1 3])) = 0;      % fora da mesa: preto (nenhuma cor passa)
end

%% 2. referencial: origem no canto escolhido, x ao longo de um lado da imagem
[Hi, Wi, ~] = size(img);
switch CANTO
    case 'inf-dir', o = [Wi Hi];
    case 'inf-esq', o = [0  Hi];
    case 'sup-dir', o = [Wi 0];
    case 'sup-esq', o = [0  0];
    otherwise, error('CANTO desconhecido: %s', CANTO);
end
switch X_DIR                                   % ângulo do eixo x (imagem com y para cima)
    case 'dir',   ax = 0;
    case 'cima',  ax = pi/2;
    case 'esq',   ax = pi;
    case 'baixo', ax = -pi/2;
    otherwise, error('X_DIR desconhecido: %s', X_DIR);
end

%% 3. deteção (o mesmo código que o robô usa, no modo de teste)
det = vision.vision_colors(img, CORES);

% escala: lado típico dos blocos (quadrados, não encostados) -> mm por pixel
ok = [det.fill] > 0.85 & [det.fill] < 1.15 & ~isnan([det.size]);
s1 = median([det(ok).size]);
ok = ok & abs([det.size] - s1) < 0.25*s1;      % sem blocos encostados nem pedaços
mmPx = BLOCK_MM / median([det(ok).size]);
fprintf('\nescala: lado de um bloco = %.1f px (%d blocos) -> %.3f mm/px\n', ...
        BLOCK_MM / mmPx, nnz(ok), mmPx);

% posição [mm] e yaw no referencial escolhido
c = cos(ax);  s = sin(ax);
for k = 1:numel(det)
    du = det(k).pixel(1) + 0.5 - o(1);
    dv = -(det(k).pixel(2) + 0.5 - o(2));       % y da imagem para cima
    det(k).xy  = mmPx * [c*du + s*dv, -s*du + c*dv];
    det(k).yawR = mod(det(k).yaw - ax + pi/4, pi/2) - pi/4;
end

fprintf('\n%d manchas encontradas em %s\n', numel(det), FOTO);
fprintf('%-7s %8s %8s %7s %6s %8s %8s\n', 'cor', 'x [mm]', 'y [mm]', 'yaw', 'fill', 'lado', 'área');
for k = 1:numel(det)
    d = det(k);
    fprintf('%-7s %8.1f %8.1f %6.1f° %6.2f %6.1fmm %8d\n', d.color, d.xy(1), d.xy(2), ...
            rad2deg(d.yawR), d.fill, mmPx*d.size, d.area);
end

% área de um bloco: as manchas com várias vezes isto são blocos encostados
% (juntam-se numa só mancha: separar as peças ou partir a mancha)
areas = [det.area];
if ~isempty(areas)
    a1 = median(areas);
    juntas = find(areas > 1.6*a1);
    for k = juntas
        fprintf('AVISO: %s em (%.0f, %.0f) tem %.1fx a área típica: blocos encostados?\n', ...
                det(k).color, det(k).pixel(1), det(k).pixel(2), areas(k)/a1);
    end
end

%% figura: cada mancha com a sua cor, o yaw (cruz) e a etiqueta
RGB = struct('red', [1 0 0], 'orange', [1 0.5 0], 'yellow', [1 0.9 0], ...
             'green', [0 0.8 0], 'blue', [0 0.3 1], 'pink', [1 0.4 0.8]);
figure('Name', 'Deteção em imagem real');
tiledlayout(1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax1 = nexttile;  imshow(imgOrig);  title('Original');
ax2 = nexttile;  imshow(img);  hold on;
labs = struct('h', {}, 'u', {}, 'v', {}, 'r', {}, 'c', {});   % etiquetas, arrumadas no fim
for k = 1:numel(det)
    d = det(k);  c = RGB.(d.color);
    u = d.pixel(1) + 0.5;  v = d.pixel(2) + 0.5;
    r = sqrt(d.area / pi);                              % raio de um círculo com a mesma área
    plot(u + r*cos(linspace(0, 2*pi, 40)), v + r*sin(linspace(0, 2*pi, 40)), '-', ...
         'Color', c, 'LineWidth', 2);
    if ~isnan(d.yaw)                                    % cruz alinhada com as faces
        e1 = r*[cos(d.yaw), -sin(d.yaw)];               % (y da imagem para baixo)
        e2 = r*[sin(d.yaw),  cos(d.yaw)];
        plot(u + [-1 1]*e1(1), v + [-1 1]*e1(2), 'w-', 'LineWidth', 1.5);
        plot(u + [-1 1]*e2(1), v + [-1 1]*e2(2), 'w-', 'LineWidth', 1.5);
    end
    h = text(u + r, v, sprintf('%s (%.0f, %.0f) mm\nyaw %.0f°, fill %.2f', d.color, d.xy(1), d.xy(2), ...
                               rad2deg(d.yawR), d.fill), ...
             'Color', 'w', 'BackgroundColor', [0 0 0], 'EdgeColor', c, 'FontSize', 7, 'Margin', 1, ...
             'HorizontalAlignment', 'left', 'VerticalAlignment', 'middle');
    labs(end+1) = struct('h', h, 'u', u, 'v', v, 'r', r, 'c', c);   %#ok<SAGROW>
end
place_labels(labs, size(img, 2), size(img, 1));     % etiquetas sem se taparem
% referencial: origem e eixos (50 mm)
L = 50 / mmPx;
plot(o(1) + [0 L*cos(ax)], o(2) - [0 L*sin(ax)], 'r-', 'LineWidth', 2);
plot(o(1) + [0 -L*sin(ax)], o(2) - [0 L*cos(ax)], 'g-', 'LineWidth', 2);
text(o(1) + 1.1*L*cos(ax), o(2) - 1.1*L*sin(ax), 'x', 'Color', 'r', 'FontWeight', 'bold');
text(o(1) - 1.1*L*sin(ax), o(2) - 1.1*L*cos(ax), 'y', 'Color', 'g', 'FontWeight', 'bold');
title(sprintf('%d manchas (limiares COLORS\\_REAL), escala %.3f mm/px', numel(det), mmPx));
hold off;
linkaxes([ax1 ax2]);                 % zoom e deslocamento iguais nas duas

% =========================================================================
function place_labels(labs, W, H)
% põe cada etiqueta junto da sua mancha sem tapar as outras etiquetas nem as
% manchas: experimenta à direita e à esquerda, cada vez mais acima/abaixo, e
% fica com a primeira posição livre dentro da imagem. Se a etiqueta teve de
% sair do lado da mancha, uma linha da cor da peça liga-as.
    if isempty(labs), return; end
    placed = [[labs.u]' - [labs.r]', [labs.u]' + [labs.r]', ...    % caixas ocupadas:
              [labs.v]' - [labs.r]', [labs.v]' + [labs.r]'];       % as próprias manchas
    [~, ord] = sort([labs.v]);                          % de cima para baixo
    for k = ord
        L = labs(k);
        e = get(L.h, 'Extent');  w = abs(e(3));  hg = abs(e(4));
        best = [];
        for step = 0:15
            for dy = unique([1 -1] * step * (hg + 3))
                for side = [1 -1]                       % 1 = à direita, -1 = à esquerda
                    if side == 1, x1 = L.u + L.r + 4; else, x1 = L.u - L.r - 4 - w; end
                    y = L.v + dy;
                    b = [x1, x1 + w, y - hg/2, y + hg/2];
                    if b(1) < 0 || b(2) > W || b(3) < 0 || b(4) > H, continue; end
                    if ~any(b(1) < placed(:,2) + 2 & b(2) > placed(:,1) - 2 & ...
                            b(3) < placed(:,4) + 2 & b(4) > placed(:,3) - 2)
                        best = [x1, y];  break;
                    end
                end
                if ~isempty(best), break; end
            end
            if ~isempty(best), break; end
        end
        if isempty(best), best = [L.u + L.r + 4, L.v]; end   % sem lugar livre: fica ao lado
        set(L.h, 'Position', [best 0]);
        placed(end+1, :) = [best(1), best(1) + w, best(2) - hg/2, best(2) + hg/2]; %#ok<AGROW>
        if abs(best(2) - L.v) > 1                       % saiu do lado: linha até à mancha
            xe = best(1);  if best(1) < L.u, xe = best(1) + w; end
            plot([L.u xe], [L.v best(2)], '-', 'Color', L.c, 'LineWidth', 1);
        end
    end
end