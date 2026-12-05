%   main_program.m
%   Main program for the control of manipulators
%   Author: Luís Louro, luislouro@algoritmi.uminho.pt
%           Estela Bicho, estela.bicho@dei.uminho.pt
%   % Copyright (C) 2025
%   2025/02/05
%--------------------------------------------------------------------------
% Before running this script, open the scenario in CoppeliaSim, e.g
% Do not run simulation!
%--------------------------------------------------------------------------


% ==========================================================================
% ÍNDICE
%   1. CONFIGURAÇÃO   - escolher o MODO (0..4) e os parâmetros (objetos,
%                       tarefas, poses, opções de visão e de desenho)
%   2. LIGAÇÃO        - ligar ao CoppeliaSim e ao braço (código do professor)
%   3. ARRANQUE       - desenhar as zonas, (teste) pose aleatória, ir para a
%                       pose inicial, abrir a garra
%   4. cfg            - parâmetros do movimento usados por pick_and_place
%   5. POSIÇÕES       - uma fotografia (vision.vision_snapshot) ou as posições
%                       do simulador -> POS (uma linha por objeto) e YAW
%   6. DESIMPEDIR     - tirar do alvo verde o que lá estiver (aux.clear_area)
%   7. CONTEXTO ctx   - juntar tudo o que os modos precisam e chamar
%                       modeFn('init') do modo escolhido (pasta +modes)
%   8. CICLO          - a cada iteração: modeFn('step') faz uma parte do
%                       trabalho; avança a simulação; para quando o modo acaba
% Pastas: +movement (cinemática e movimentos), +aux (pick-and-place,
% desimpedir, colisões, ...), +vision (câmara), +drawing (desenhos na mesa e
% figura), +modes (um ficheiro por modo)
% ==========================================================================
function main()
    clear
    % need to choose the arm to control
    robot_name = '/mycobot280';
    ROSWORKING = 0;
    VISIONWORKING = 0;
    
    % ==========================================================================
    % 1. CONFIGURAÇÃO
    % ==========================================================================
    % Identifiador de cada objeto
    BLUE_CUBE = 1;
    BLUE_CYLINDER = 2;
    RED_CYLINDER = 3;
    TARGET_GREEN = 4;
    BLOCK_BLUE = 5;
    BLOCK_PINK = 6;
    BLOCK_YELLOW = 7;
    BLOCK_RED = 8;
    BLOCK_GREEN = 9;

    BLOCK_H = 0.0192;   % altura dos blocos (m)
%% ======================================================================
% MODO DE FUNCIONAMENTO:
%   0 - DIAGNÓSTICO: leva a garra 6 cm acima de
%       cada objeto e compara direct_kin / inverse_kin com o /graspCenter real
%       do CoppeliaSim; no fim escreve um resumo dos erros
%   1 - PILHA PRÉ-DEFINIDA: executa a lista TASKS (empilhar no alvo verde),
%       com as posições dadas pela câmara                       
%   2 - PILHA DE PARES: vigia a mesa; quando entra um bloco da mesma cor de
%       outro, empilha um em cima do outro
%   3 - PEDIDO DE COR: vigia a mesa; um bloco novo da mesma cor de outro é um
%       pedido: a peça dessa cor ao alcance vai para a pilha do alvo verde
%   4 - COPIAR PILHA: reconhece um modelo deitado na mesa (fila de blocos
%       encostados = pilha na horizontal) e constrói-o na vertical no alvo
%       verde com outras peças das mesmas cores
% (todos limpam o alvo, se CLEAR_TARGET = 1)
%======================================================================
   
    MODE = 4;

%----------------------------------    
    % Display do modo no terminal
    MODE_NAMES = {'Diagnóstico de cinemática', 'Pilha Pré-Definida', 'Pilha de pares', ...
                  'Pedido de cor', 'Copiar pilha'};       % (nomes dos modos 0, 1, 2, 3, 4)
    MODE_NAME = MODE_NAMES{MODE + 1};
    fprintf('MODO %d: %s\n', MODE, MODE_NAME);
    %-------
    % de onde vêm as posições dos objetos (o modo pode obrigar a uma das opções)
    USE_VISION = 1;                         % se lê as posições com a câmera (modo 1)
    if MODE >= 2
        USE_VISION = 1;  % os modos de vigiar precisam da câmara
    elseif MODE == 0
        USE_VISION = 0;  % o diagnóstico compara com as posições reais do simulador
    end
    %-------
    COPY_BOTTOM = 'near';                   % modo 4: a base da pilha é o bloco do modelo
                                            % mais perto do robô ('near') ou mais longe ('far')
    COPY_GAP    = [0.012 0.030];            % modo 4: distância entre centros de dois blocos
                                            % seguidos do modelo [m]. Pilha deitada: ~1 altura
                                            % de bloco (1,92 cm) entre centros

%% ======================================================================
% Configuração do exemplo pick-and-place
%======================================================================
    WORKING = 1;                % 1 - executa o modo escolhido
                                % 0 - se o modo falhar ou acabar
                                            
    % Lista de tarefas (modo 1): cada linha = [objeto, destino, desvio_x, desvio_y, nível]
    %   objeto  : BLUE_CUBE, BLUE_CYLINDER ou RED_CYLINDER (é o /RedCube)
    %   destino : índice do alvo onde pousar (ex.: TARGET_GREEN)
    %   desvio  : deslocamento do ponto de pouso em relação ao centro do
    %             destino [m]
    %   nível   : 1 = em cima do alvo, 2 = em cima do bloco do nível 1, ...
    TASKS = [ BLOCK_RED, TARGET_GREEN, 0, 0, 1;    
              BLOCK_PINK, TARGET_GREEN, 0, 0, 2;    
              BLOCK_YELLOW, TARGET_GREEN, 0, 0, 3;
              BLOCK_BLUE, TARGET_GREEN, 0, 0, 4;];

    % opções gerais (1 = ligado, 0 = desligado)
    IS_CUBE = @(obj) obj ~= BLUE_CYLINDER;  % cubos: J6 alinha os dedos com as faces
    RANDOM_START = 0;                       % 1 - (teste, só simulação) começar numa pose aleatória do braço
    SHOW_ZONES = 1;                         % 1 - desenhar na mesa as zonas de alcance e a zona morta de J1
    CELEBRATE = 1;                          % 1 - dança de celebração quando todas as tarefas correm bem
    END_WHEN_DONE = 1;                      % 1 - parar a simulação quando todas as tarefas acabarem
    ERASE_DRAWINGS = 1;                     % 1 - apagar os desenhos (zonas, marcas da visão) no fim
    SHAKE_HEAD = 1;                         % 1 - abana a cabeça para confirmar a conclusão e tarefas

    % Desimpedir o alvo antes das tarefas: os objetos que estejam dentro de
    % CLEAR_RADIUS do destino são levados para os pontos CLEAR_SPOTS
    CLEAR_TARGET = 1;                       % 1 - desimpedir o alvo no início
    CLEAR_RADIUS = 0.05;                    % raio da zona a desimpedir [m]
    PICKABLE = [BLUE_CUBE BLUE_CYLINDER RED_CYLINDER BLOCK_BLUE BLOCK_PINK BLOCK_YELLOW, BLOCK_RED, BLOCK_GREEN];  % objetos que se podem mover

    % metade da altura de cada objeto [m] (para os pousar à altura certa,
    % mesmo quando são tirados do topo de uma pilha)
    HALF_H = zeros(1, max(PICKABLE));
    HALF_H([BLUE_CUBE BLUE_CYLINDER RED_CYLINDER]) = 0.04/2;      % cubos e cilindro do cenário: 4 cm
    HALF_H([BLOCK_BLUE BLOCK_PINK BLOCK_YELLOW , BLOCK_RED, BLOCK_GREEN]) = BLOCK_H/2;   % blocos
    CLEAR_SPOTS = [ -0.042  0.226;          % pontos de estacionamento [x y] no MUNDO [m]
                    -0.101  0.220;          
                    -0.155  0.198;          
                    -0.201  0.162 ];      

    % Montagem - o que se sabe do espaço de trabalho. O código abaixo não usa
    % informação escondida do simulador, por isso serve também para o braço
    % real: o estado do robô vem só das leituras das juntas (encoders) e os
    % objetos de get_target_position (sistema de visão). 
    % Valores por defeito = mycobot280_vision.ttt;
    % !!!MEDIR na montagem real!!!
    % onde está o robô e a mesa (referencial do MUNDO do CoppeliaSim)
    BASE_POSITION  = [-0.0497 0.0165 0.03]; % origem da base do robô [m]
    BASE_YAW       = -pi/2;                 % rotação da base do robô [rad]
    TABLE_Z        = 0;                     % altura da superfície da mesa [m]
    USE_OBJECT_YAW = (ROSWORKING == 0);     % orientação do cubo (alinhamento de J6): lida do simulador;

    SHIFT = [-0.69867 -0.16446 0.734] - BASE_POSITION;
    BASE_POSITION = BASE_POSITION + SHIFT;
    TABLE_Z       = TABLE_Z + SHIFT(3);
    CLEAR_SPOTS   = CLEAR_SPOTS + SHIFT(1:2);

    setappdata(0, 'TABLE_Z', TABLE_Z);   % para a visão (vision_colors) usar a mesma altura da mesa

    % Visão (vision_colors.m): posições dos objetos pela câmara
    %   A orientação (yaw) dos cubos também vem da câmara
    % (USE_VISION é escolhido pelo MODE, no início do programa)
    % opções da visão e cor de cada objeto (as cores têm de existir em
    % vision_colors.m: red, orange, yellow, green, blue, pink)
    COMPARE_VISION = 1;                    % 1 - escrever o erro visão vs. simulador (só testes)
    SHOW_VISION    = 1;                    % 1 - mostrar o resultado da visão (figura + marcas na mesa)

    OBJ_NAME = {'BlueCube','BlueCylinder','RedCylinder','TargetGreen','BLOCK_BLUE','BLOCK_PINK','BLOCK_YELLOW', 'BLOCK_RED', 'BLOCK_GREEN'};
    % cor de cada objeto (índice = número do objeto). !!!CONFIRMAR no cenário!!!
    OBJ_COLOR = cell(1, BLOCK_GREEN);
    OBJ_COLOR{BLUE_CUBE}     = 'blue';
    OBJ_COLOR{BLUE_CYLINDER} = 'blue';
    OBJ_COLOR{RED_CYLINDER}  = 'red';
    OBJ_COLOR{TARGET_GREEN}  = 'green';
    OBJ_COLOR{BLOCK_BLUE}  = 'blue';
    OBJ_COLOR{BLOCK_PINK}    = 'pink';
    OBJ_COLOR{BLOCK_YELLOW}  = 'yellow';
    OBJ_COLOR{BLOCK_RED}  = 'red';
    OBJ_COLOR{BLOCK_GREEN} = 'green';
    % se há várias peças da mesma cor, a visão separa-as (vision_snapshot):
    %   1. pela FORMA da face de cima: 'square' (cubo, bloco), 'round' (cilindro)
    %   2. pelo TAMANHO da face de cima [m] (0 = não usar); os valores medidos
    %      aparecem no campo size de vision.vision_colors (braço fora da vista)
    %   3. só se não houver forma nem tamanho: pela área na imagem (1 = a maior)
    OBJ_SHAPE = repmat({''}, 1, BLOCK_GREEN);
    OBJ_SHAPE{BLUE_CUBE}     = 'square';
    OBJ_SHAPE{BLUE_CYLINDER} = 'round';
    OBJ_SHAPE{RED_CYLINDER}  = 'square';   % é o /RedCube (quadrado, 4 cm de altura)
    OBJ_SHAPE{BLOCK_RED}     = 'square';
    OBJ_SIZE = zeros(1, BLOCK_GREEN);
    % os dois vermelhos são quadrados: só o tamanho os separa. !!!PREENCHER com
    % os valores medidos por vision.vision_colors!!! (ex.: 0.040 e 0.031)
    OBJ_SIZE(RED_CYLINDER)   = 0.040;      % cubo de 4 cm
    OBJ_SIZE(BLOCK_GREEN)      = 0.031;      % bloco (sem tamanho, uma cópia vermelha era tomada pelo cubo)
    OBJ_RANK = ones(1, BLOCK_GREEN);
    OBJ_RANK(BLOCK_GREEN) = 2;               % sem tamanhos: o cubo vermelho (4 cm de altura,
                                           % vê-se também dos lados) aparece maior que o bloco
    USE_VISION_YAW = 1;                    % 1 - alinhar a garra com o yaw medido pela câmara

    % Modos 2-4 (+modes/vigiar, copiar_pilha): cores dos
    % blocos que contam e intervalo entre fotografias dos modos de vigiar
    WATCH_COLORS  = {'yellow', 'pink', 'blue'};   % cores dos blocos a emparelhar
    WATCH_PERIOD  = 1.0;                   % intervalo entre fotografias [s de simulação]

    % poses fixas do braço (em GRAUS; converter com deg2rad antes de usar)
    HOME_POSE     = [0 0 -90 0 0 0];       % pose inicial [GRAUS] (J1..J6); [0 0 0 0 0 0] = braço vertical
    VISION_POSE   = [0 0 0 90 0 0];        % pose para a fotografia [GRAUS] (fora da vista da câmara)
    FAIL_POSE     = [90 0 0 90 0 0];       % pose de ERRO [GRAUS]: braço vertical com a garra a
                                           % apontar para cima; o robô vai para lá, abana a garra
                                           % e para as tarefas quando uma tarefa falha
%% ======================================================================
% /Configuração do exemplo pick-and-place/
%======================================================================

    %----------------------------------------------------------------------
    % Creation of a communication class object with the simulator
    % Try to connect to simulator
    % Input:
    % VISIONWORKING - enable commucation with vision system
    % Output:
    % sim_interface - pointer to class simulator_interface
    % error_sim = 1 - impossible to connect to simulator
    %----------------------------------------------------------------------
    % ==========================================================================
    %% 2. LIGAÇÃO ao simulador e ao braço (código do professor)
    % ==========================================================================
    [sim_interface,error_sim] = simulator_interface(VISIONWORKING);
    if(error_sim==1)
        return;
    end
    
    cleanup = onCleanup(@()myCleanupFun(sim_interface, ERASE_DRAWINGS));
    
    %----------------------------------------------------------------------
    %Creation of a communication class object with the manipulator arm
    % Input:
    % sim - pointer to class simulator_interface
    % robot_name - name of arm CoppeliaSim model
    % ROSWORKING - enable commucation with real arm using ROS
    % Output:
    % robot_arm - pointer to class arm_interface
    % error_man = 1 - impossible to connect to simulator
    %----------------------------------------------------------------------
    [robot_arm,error_man] = mycobot_interface(sim_interface,robot_name,ROSWORKING);
    if error_man == 1
        sim_interface.terminate();
        return;
    end
    
    sim_interface.start_simulation(); % start simulation in CoppeliaSim

    % ==========================================================================
    %% 3. ARRANQUE
    % ==========================================================================
    %----------------------------------------------------------------------
    % Informations of arm characteristics
    % Output:
    % nJoints - number of arm joints.
    % Links - dimensions of the links between the axes of rotation
    % MinPositionJoint - array with minimum position for joint 1-6
    % MaxPositionJoint - array with maximum position for joint 1-6
    %----------------------------------------------------------------------
    [nJoints,Links,MinPositionJoint,MaxPositionJoint] = robot_arm.get_RobotCharacteristics();

%% ======================================================================
% Inicialização do exemplo pick-and-place
%======================================================================
    % Comprimentos dos elos medidos em mycobot280_vision.ttt
    % (os valores acima são os do datasheet; estes coincidem exatamente com
    % o robô simulado). Ver direct_kin.m para o significado de cada um.
    Links = [0.1316 0.1104 0.0960 0.0731 0.0646 0.0456 0.1057];

    %% desenhar as zonas de alcance na mesa (só visual)
    if SHOW_ZONES == 1
        drawing.draw_zones(sim_interface, BASE_POSITION, BASE_YAW, TABLE_Z, deg2rad(165), Links);
    else
        drawing.erase_drawings(sim_interface);   % apagar desenhos de execuções anteriores
    end

    % atalhos para as chamadas que se repetem (poses em GRAUS)
    goHome = @(pose) movement.go_home(SHAKE_HEAD, robot_arm, sim_interface, Links, ...
                                      MinPositionJoint, MaxPositionJoint, [], deg2rad(pose));
    fail   = @() aux.signal_failure(SHAKE_HEAD, robot_arm, sim_interface, Links, ...
                                    MinPositionJoint, MaxPositionJoint, FAIL_POSE);

    %---------------------------------
    %% TESTE (só simulação): começar numa pose aleatória em vez
    % da guardada no cenário, para verificar que o go_home funciona de qualquer pose
    if RANDOM_START == 1 && ROSWORKING == 0   % ROSWORKING indica se é simulação ou não
        movement.random_start(robot_arm, sim_interface, Links, MinPositionJoint, MaxPositionJoint, ...
                     TABLE_Z - BASE_POSITION(3));
        pause(3);
    end
    %---------------------------------

    % Levar o braço à pose inicial de forma suave,
    % seja qual for a pose de partida: primeiro sobe a garra se
    % estiver baixa, depois move todas as juntas em conjunto e espera que chegue.
    if ~goHome(HOME_POSE)
        disp('AVISO: pose inicial não alcançada');
    end

    % Inicializar as juntas
    armJoints(1)=HOME_POSE(1)*pi/180; 
    armJoints(2)=HOME_POSE(2)*pi/180;    
    armJoints(3)=HOME_POSE(3)*pi/180;    
    armJoints(4)=HOME_POSE(4)*pi/180;     
    armJoints(5)=HOME_POSE(5)*pi/180;
    armJoints(6)=HOME_POSE(6)*pi/180;
%% ======================================================================
% /Inicialização do exemplo pick-and-place/
%======================================================================
    %Initialize arm with all the joint with 0 degrees
    % armJoints(1)=0*pi/180; 
    % armJoints(2)=0*pi/180;    
    % armJoints(3)=0*pi/180;    
    % armJoints(4)=0*pi/180;     
    % armJoints(5)=0*pi/180;
    % armJoints(6)=0*pi/180;
    %------------------------------------------------------------------
    % Function to send values to arm joints
    % Input:
    % armJoints - array with joint angles (1..4)
    % Output:
    % error - true if joint value outside the limits of the joint
    %-----------------------------------------------------------------
    error = robot_arm.set_joints(armJoints) %send value for arm Joints in rad
    if error==1
        return;
    end

    %------------------------------------------------------------------
    % Functions that allows open the hand
    %------------------------------------------------------------------
    %robot_arm.open_hand();      %send Open Hand

%% ======================================================================
% Configuração do movimento (estrutura cfg, usada por pick_and_place / move_linear)
%======================================================================
    %% 4. cfg: tudo o que pick_and_place / move_linear / plan_vertical precisam
    cfg.Links = Links;  cfg.qMin = MinPositionJoint;  cfg.qMax = MaxPositionJoint;
    cfg.BASE_POSITION = BASE_POSITION;  cfg.BASE_YAW = BASE_YAW;  cfg.TABLE_Z = TABLE_Z;
    cfg.LIFT   = 0.1;         % elevação por cima dos objetos [m]
    cfg.V_SLOW = 0.01;        % velocidade da garra a descer/subir junto aos objetos [m/s]
    cfg.ACC    = 0.10;        % aceleração/travagem [m/s^2] (movimentos suaves)
    cfg.FINGER_EXTRA = 0.015; % quanto as pontas dos dedos passam do centro de preensão [m]
    cfg.CLEARANCE    = 0.005; % folga entre as pontas dos dedos e a mesa [m]
    cfg.T_CLOSE = 1.5;        % tempo para a garra fechar [s]
    cfg.T_OPEN  = 1.0;        % tempo para a garra abrir [s]
    cfg.DROP_ON_PLACE = 1;    % 1 - larga o objeto um pouco acima do destino (empilhar sem forçar)
                              % 0 - pousa o objeto e só depois abre a garra
    cfg.DROP_HEIGHT   = 0.015;% altura da queda quando DROP_ON_PLACE = 1 [m]
    cfg.CLEAR_SPACING = 0.05; % distância mínima livre à volta de um ponto de estacionamento [m]
    cfg.CHECK_COLLISIONS = 1; % 1 - rejeitar poses em que o braço choca consigo próprio (arm_collision)
    cfg.CHECK_PLACE = 1;      % 1 - antes de pousar numa pilha, confirmar com a câmara onde
                              %     ela está e corrigir se foi mexida (vision.check_place)
    cfg.SHOW_CLEAR = 1;       % 1 - desenhar na mesa a zona a desimpedir, os
                              % estacionamentos e a peça a retirar (clear_area)
    cfg.TARGET_SIZE = NaN;    % tamanho do alvo verde [m]: medido na fotografia inicial
                              % (5a); check_place só confia numa mancha verde deste tamanho
    cfg.STACK_YAW = 0;        % orientação (yaw) com que TODAS as peças ficam na pilha, no
                              % MUNDO [rad] (0 = faces alinhadas com os eixos x/y);
                              % NaN = cada peça fica com o yaw com que foi apanhada


%% ======================================================================
% Posições dos objetos (POS: linha = número do objeto, MUNDO)
%======================================================================
    % Com visão: uma fotografia com o braço na vertical (fora da vista da
    % câmara), antes de mexer em qualquer peça. Depois as posições são
    % atualizadas pelo próprio programa sempre que move uma peça (uma peça
    % empilhada tapa a de baixo, por isso não se volta a fotografar).
    %% 5. POSIÇÕES DOS OBJETOS
    ALL_OBJ = 1:BLOCK_GREEN;  % todos os objetos (índice = número do objeto)
    HALF_ALL = [HALF_H, zeros(1, BLOCK_GREEN - numel(HALF_H))];
    HALF_ALL(TARGET_GREEN) = 0.001;        % o alvo é plano
    % descrição de cada objeto para a visão (índice = número do objeto)
    OBJ = struct('name', OBJ_NAME, 'color', OBJ_COLOR, 'shape', OBJ_SHAPE, ...
                 'size', num2cell(OBJ_SIZE), 'rank', num2cell(OBJ_RANK), ...
                 'halfH', num2cell(HALF_ALL));
    % dados da fotografia inicial, para voltar a mostrar o plano
    % (no modo 1 as marcas seguem as posições guardadas em POS)
    VIS = struct('img', [], 'det', [], 'cam', [], 'pix', [], 'truth', [], 'truthYaw', []);
    hPlan = [];                            % desenhos do plano no CoppeliaSim
    if USE_VISION == 1
        % 5a. fotografia com o braço fora da vista (poses em GRAUS -> deg2rad)
        goHome(VISION_POSE);
        [POS, YAW, found, VIS] = vision.locate_objects(sim_interface, OBJ, TABLE_Z, ...
            struct('useYaw', USE_VISION_YAW == 1, 'compare', COMPARE_VISION == 1, 'isCube', IS_CUBE));
        % tamanho do alvo verde nesta fotografia (braço fora da vista: vê-se inteiro);
        % é a mancha verde mais perto da posição do alvo
        if ~isempty(VIS.det) && found(TARGET_GREEN)
            g = VIS.det(strcmp({VIS.det.color}, 'green'));
            if ~isempty(g)
                w = cell2mat(arrayfun(@(d) d.world(:)', g(:), 'UniformOutput', false));
                [~, k] = min(hypot(w(:,1) - POS(TARGET_GREEN, 1), w(:,2) - POS(TARGET_GREEN, 2)));
                cfg.TARGET_SIZE = g(k).size;
                fprintf('visão: alvo verde com %.0f mm\n', 1000*cfg.TARGET_SIZE);
            end
        end

        % 5b. feedback visual (no modo 1 o plano das TASKS é mostrado antes de cada tarefa)
        if SHOW_VISION == 1 && MODE ~= 1
            hPlan = show_first_photo(sim_interface, VIS, OBJ, POS, found, YAW, MODE, MODE_NAME);
        end

        % 5c. sem as peças das tarefas (ou o destino) não se pode continuar
        [missing, CLEAR_TARGET] = missing_objects(found, MODE, TASKS, TARGET_GREEN, CLEAR_TARGET);
        if ~isempty(missing)
            fprintf('ERRO: a visão não encontrou o(s) objeto(s) %s\n', mat2str(missing));
            fail();
            WORKING = 0;
        end
        PICKABLE = PICKABLE(found(PICKABLE));  % peças não encontradas ficam fora da zona a desimpedir
        if WORKING == 1      % (se falhou, fica na pose de erro)
            goHome(HOME_POSE);
        end
    else
        % sem visão: posições lidas do simulador
        POS = zeros(BLOCK_GREEN, 3);
        YAW = nan(BLOCK_GREEN, 1);               % orientação [rad] (NaN = desconhecida)
        for k = ALL_OBJ
            POS(k,:) = sim_interface.get_target_position(k);
        end
    end
    getPos = @(id) POS(id, :);             % posições guardadas (usadas por clear_area)

    % de onde vem a orientação dos cubos: câmara ou simulador
    % (ao estacionar (clear_area) a peça mantém o yaw: a garra pousa-a com o
    %  mesmo ângulo com que a apanhou; ao empilhar fica com cfg.STACK_YAW)
    if USE_VISION == 1
        yawSource = @(id) YAW(id);
    else
        yawSource = USE_OBJECT_YAW;
    end

%% ======================================================================
% Desimpedir o alvo (comum a todos os modos)
%======================================================================
    % a pilha de pares (modo 2) não usa o alvo; os outros modos fazem lá a pilha
    %% 6. DESIMPEDIR O ALVO
    needTarget = (MODE ~= 2 );
    if MODE == 0, CLEAR_TARGET = 0; end    % o diagnóstico não mexe nas peças
    if WORKING == 1 && needTarget && any(isnan(POS(TARGET_GREEN, :)))
        disp('ERRO: o alvo verde não foi encontrado; não posso fazer a pilha');
        fail();
        WORKING = 0;
    end
    PARK_N = 6;                            % quantos pontos de estacionamento
    PARK_SIDE = [1 0];                     % só deste lado do alvo [dx dy] no MUNDO:
                                           % +x = à esquerda do alvo (como na imagem da câmara)
    if ~isnan(cfg.TARGET_SIZE)
        CLEAR_RADIUS = max(CLEAR_RADIUS, cfg.TARGET_SIZE/sqrt(2) + 0.015);   
    end
    if WORKING == 1 && CLEAR_TARGET == 1 && ~any(isnan(POS(TARGET_GREEN, :)))
        CLEAR_SPOTS = aux.park_spots(cfg, POS(TARGET_GREEN, :), CLEAR_RADIUS, BLOCK_H, PARK_N, PARK_SIDE);
    end
    if WORKING == 1 && CLEAR_TARGET == 1
        % além dos objetos com nome, também saem as peças SEM nome que a câmara
        % vê em cima do alvo (ex.: cópias de blocos): ficam com números a seguir
        % aos objetos com nome, só para o clear_area
        nN = size(POS, 1);
        clrIds = PICKABLE;  clrPos = POS;  clrYaw = YAW;
        clrHalf = [HALF_H, zeros(1, nN - numel(HALF_H))];
        clrYawFn = yawSource;
        if USE_VISION == 1 && ~any(isnan(POS(TARGET_GREEN, :)))
            [Pex, Yex] = unnamed_in_zone(VIS, found, POS(TARGET_GREEN, :), CLEAR_RADIUS, ...
                                         TABLE_Z, BLOCK_H, 0.031);
            for m = 1:size(Pex, 1)
                clrPos(nN+m, :) = Pex(m, :);  clrYaw(nN+m) = Yex(m);
                clrHalf(nN+m) = BLOCK_H/2;    clrIds(end+1) = nN + m; %#ok<AGROW>
            end
            clrYawFn = @(id) clrYaw(id);
        end
        clrGet = @(id) clrPos(id, :);
        [~, okC, whyC, parked] = aux.clear_area(robot_arm, sim_interface, cfg, clrIds, ...
                   POS(TARGET_GREEN, :), CLEAR_RADIUS, ...
                   CLEAR_SPOTS, IS_CUBE, clrYawFn, clrHalf(clrIds), clrGet);
        for m = 1:size(parked, 1)          % guardar onde ficaram as peças retiradas (com nome)
            if parked(m,1) <= nN, POS(parked(m,1), :) = parked(m, 2:4); end
        end
        % confirmar com uma fotografia nova (braço fora da vista): uma peça
        % meio tapada por outra na fotografia inicial só se vê depois de a outra
        % sair. Repete até a zona ficar livre (no máximo 3 vezes)
        for rnd = 1:3
            if ~(okC && USE_VISION == 1), break; end
            goHome(VISION_POSE);
            detR = vision.vision_colors(sim_interface);
            VR = struct('det', detR, 'pix', zeros(0, 2));
            [Pex, Yex] = unnamed_in_zone(VR, false(0, 1), POS(TARGET_GREEN, :), CLEAR_RADIUS, ...
                                         TABLE_Z, BLOCK_H, 0.031);
            if isempty(Pex)
                disp('visão: zona do alvo livre');
                break;
            end
            % estacionamentos já ocupados (qualquer mancha por perto) ficam de fora
            spotsR = CLEAR_SPOTS;
            for j = 1:numel(detR)
                w = detR(j).world;
                spotsR(hypot(spotsR(:,1) - w(1), spotsR(:,2) - w(2)) < cfg.CLEAR_SPACING, :) = [];
            end
            nE = size(Pex, 1);
            [~, okC, whyC] = aux.clear_area(robot_arm, sim_interface, cfg, 1:nE, ...
                       POS(TARGET_GREEN, :), CLEAR_RADIUS, spotsR, @(id) true, ...
                       @(id) Yex(id), repmat(BLOCK_H/2, 1, nE), @(id) Pex(id, :));
        end
        if ~okC
            fprintf('ERRO ao desimpedir o alvo: %s\n', whyC);
            fail();
            if needTarget, WORKING = 0; end   % sem o alvo livre não há pilha
        end
    end

%% ======================================================================
% Contexto para os modos (pasta +modes): tudo o que precisam de saber
%======================================================================
    %% 7. CONTEXTO: os modos não veem as variáveis do main; recebem tudo em ctx
    ctx.robot_arm = robot_arm;  ctx.sim_interface = sim_interface;  ctx.cfg = cfg;
    ctx.Links = Links;  ctx.qMin = MinPositionJoint;  ctx.qMax = MaxPositionJoint;
    ctx.HOME_POSE = HOME_POSE;  ctx.VISION_POSE = VISION_POSE;  ctx.FAIL_POSE = FAIL_POSE;
    ctx.MODE = MODE;  ctx.MODE_NAME = MODE_NAME;  ctx.robot_name = robot_name;
    ctx.BASE_YAW = BASE_YAW;
    ctx.BASE_POSITION = BASE_POSITION;  ctx.TABLE_Z = TABLE_Z;  ctx.BLOCK_H = BLOCK_H;
    ctx.TARGET_GREEN = TARGET_GREEN;  ctx.TASKS = TASKS;  ctx.IS_CUBE = IS_CUBE;
    ctx.OBJ_NAME = OBJ_NAME;  ctx.OBJ_COLOR = OBJ_COLOR;
    ctx.HALF_H = HALF_H;  ctx.HALF_ALL = HALF_ALL;
    ctx.POS = POS;  ctx.YAW = YAW;  ctx.VIS = VIS;  ctx.hPlan = hPlan;
    ctx.USE_VISION = USE_VISION;  ctx.USE_VISION_YAW = USE_VISION_YAW;  ctx.USE_OBJECT_YAW = USE_OBJECT_YAW;
    ctx.SHOW_VISION = SHOW_VISION;  ctx.CELEBRATE = CELEBRATE;
    ctx.WATCH_COLORS = WATCH_COLORS;  ctx.WATCH_PERIOD = WATCH_PERIOD;
    ctx.COPY_BOTTOM = COPY_BOTTOM;  ctx.COPY_GAP = COPY_GAP;
    ctx.SHAKE = SHAKE_HEAD;

    % cada modo é uma função da pasta +modes com duas ações:
    % 'init' - prepara & 'step' - um passo do trabalho
    % escolher a função do modo (MODE + 1 porque o MATLAB conta a partir de 1)
    % e prepará-la ('init'); se falhar logo aqui, o modo não corre
    % (os modos 2 e 3 são o mesmo vigia, modes.vigiar, com 'pairs' ou 'request')
    MODE_FNS = {@modes.diagnostico_, @modes.pilha_pre_definida, ...
                @(a, S, c) modes.vigiar(a, S, c, 'pairs'), ...
                @(a, S, c) modes.vigiar(a, S, c, 'request'), @modes.copiar_pilha};   % modos 0..4
    modeFn = MODE_FNS{MODE + 1};
    modeState = [];
    if WORKING == 1
        [modeState, status] = modeFn('init', [], ctx);
        if strcmp(status, 'failed'), WORKING = 0; end
    end

    PRINT_PERIOD = 1.0;       % intervalo entre a escrita do tempo de simulação [s]
    lastPrint = -inf;
%% ======================================================================
% /Configuração do movimento/
%======================================================================

    start = tic;
    % ==========================================================================
    %% 8. CICLO PRINCIPAL: ler sensores (código do professor), um 'step' do modo,
    %    avançar a simulação; termina quando stop = 1 ou a simulação para
    % ==========================================================================
    told=-1
    m=1;
    stop=0;
    sim_interface.step_simulation();
    while stop==0
        %----------------------------------------------------------------------
        % Read Joints function
        % Output:
        % ReadArmJoints - get joint value (rad) for arm
        %_-----------------------------------------------------------------
        ReadArmJoints = robot_arm.get_joints();
        ReadArmJointsDegree = ReadArmJoints * 180/pi; %convert to degrees
    
        %_-----------------------------------------------------------------
        %Read Arm base position
        % Output:
        % armPosition - get robot position
        %_-----------------------------------------------------------------
        armPosition = robot_arm.get_robot_position();
    
        %_-----------------------------------------------------------------
        % Get information from cameraVISIONWORKING
        % Output:
        % image - matrix with image information
        % resolution - resolution information 
        %_-----------------------------------------------------------------
        if VISIONWORKING==1
            [image,resolution] = sim_interface.get_camera_information();
            imshow(image)
            drawnow;
        end

        %_-----------------------------------------------------------------
        % Get Target position information
        % Input:
        % ID of the object (BLUE_CUBE,BLUE_CYLINDER,RED_CYLINDER)
        % Output:
        % targetPosition - get target position
        %_-----------------------------------------------------------------
        %targetPosition=sim_interface.get_target_position(BLUE_CUBE);
        targetPosition=sim_interface.get_target_position(BLUE_CYLINDER);
        %targetPosition=sim_interface.get_target_position(RED_CUBE);
        targetPosition1=sim_interface.get_target_position(TARGET_GREEN);
    
        %----------------------------------------------------------------------
        % --- YOUR CODE --- %
        %-----------------------------------------------------------------

    %% ======================================================================
    % Modo escolhido (MODE): uma parte do trabalho por iteração
    %======================================================================
        if WORKING == 1
            % o modo faz uma parte do trabalho e diz como está:
            %   'running' - continuar | 'finished' - acabou bem | 'failed' - parou com erro
            [modeState, status] = modeFn('step', modeState, ctx);
            if strcmp(status, 'failed')
                WORKING = 0;        % parar o modo (a simulação continua)
            elseif strcmp(status, 'finished')
                WORKING = 0;
                if END_WHEN_DONE == 1
                    pause(2);
                    stop = 1;   % sai do ciclo while -> sim_interface.terminate() para a simulação
                end
            end
        end
    %% ======================================================================
    % /Modo escolhido/
    %======================================================================

        %------------------------------------------------------------------
        % Function to send values to arm joints
        % Input:
        % armJoints - array with joint angles (1..4)
        % Output:
        % error - true if joint value outside the limits of the joint
        %-----------------------------------------------------------------
        %     armJoints(1)=0*pi/180;
        %     armJoints(2)=0*pi/180;
        %     armJoints(3)=0*pi/180;
        %     armJoints(4)=0*pi/180;
        %     armJoints(5)=0*pi/180;
        %     armJoints(6)=0*pi/180;
        %     %------------------------------------------------------------------
        %     % Function to send values to arm joints
        %     % Input:
        %     % armJoints - array with joint angles (1..4)
        %     % Output:
        %     % error - true if joint value outside the limits of the joint
        %     %-----------------------------------------------------------------
        %     error = robot_arm.set_joints(armJoints) %send value for arm Joints in rad
        %     if error==1
        %         return;
        %     end
        % end

        %------------------------------------------------------------------
        % Functions that allows open/close the hand
        %------------------------------------------------------------------
        % robot_arm.open_hand();     %open
        % robot_arm.close_hand();    %close

        m=m+1;
        %%------------- END OF YOUR CODE -------------
        % avançar um passo da simulação (~50 ms) e esperar para ir a tempo real
        sim_interface.step_simulation();
        time = toc(start);
        if time<0.05
            pause(0.05-time);
        end
        start = tic;
        t = sim_interface.get_simulation_time();
        % se o tempo de simulação não avançou, a simulação foi parada no CoppeliaSim
        if t==told
            if ERASE_DRAWINGS == 1, drawing.erase_drawings(sim_interface); end
            sim_interface.terminate();   % era sim.terminate()
            disp("Simulation stopped");
            return
        end
        told=t;
        if t - lastPrint >= PRINT_PERIOD - 1e-6   % escreve só a cada PRINT_PERIOD (s)
            fprintf('Simulation time: %.2f [s]\n', t);
            lastPrint = t;
        end
        %----------------------------------------------------------------------
    end
    if ERASE_DRAWINGS == 1, drawing.erase_drawings(sim_interface); end
    sim_interface.terminate();
    disp('stop simulation')
end

% --------------------------------------------------------------------------
% Corre sempre que main termina (fim normal, erro ou Ctrl+C) - ver onCleanup
function myCleanupFun(sim_interface, eraseDrawings)
    % corre também quando há um erro ou terminação: apagar os desenhos
    if nargin > 1 && eraseDrawings == 1
        drawing.erase_drawings(sim_interface);
    end
    %-------
    disp('stop simulation')
    sim_interface.terminate();
    return
end


%-------

% =========================================================================
function hPlan = show_first_photo(sim_interface, VIS, OBJ, POS, found, YAW, MODE, MODE_NAME)
% mostrar a fotografia inicial com os objetos com nome (janela "Visão" e
% marcas na mesa); o feedback é só visual: um erro aqui só dá um aviso
    hPlan = [];
    try
        info = {sprintf('MODO %d: %s', MODE, upper(MODE_NAME)), ...
                'fotografia inicial: objetos com nome', ...
                'a seguir: desimpedir o alvo'};
        hPlan = drawing.show_vision(sim_interface, VIS.img, VIS.det, {OBJ.name}, {OBJ.color}, ...
                    POS, VIS.pix, found, VIS.truth, YAW, VIS.truthYaw, [], ...
                    sprintf('Modo %d: fotografia inicial', MODE), ...
                    struct('cam', VIS.cam, 'info', {info}));
    catch errS
        fprintf(2, 'AVISO show_vision: %s\n', errS.message);
        fprintf(2, '  em %s (linha %d)\n', errS.stack(1).name, errS.stack(1).line);
    end
end

function [P, Y] = unnamed_in_zone(VIS, found, center, radius, tableZ, blockH, blockSize)
% manchas dentro da zona do alvo que não são nenhum objeto com nome (ex.:
% cópias de blocos pousadas no alvo): centro [m, MUNDO] e yaw de cada uma.
% Só conta o que parece um bloco pousado (face quadrada, do tamanho de um
% bloco à altura de um bloco); o verde não conta (é o próprio alvo)
    P = zeros(0, 3);  Y = zeros(0, 1);
    if isempty(VIS) || isempty(VIS.det), return; end
    used = VIS.pix(found(:) & ~any(isnan(VIS.pix), 2), :);   % manchas já com nome
    for j = 1:numel(VIS.det)
        d = VIS.det(j);
        if strcmpi(d.color, 'green'), continue; end
        if ~isempty(used) && min(hypot(used(:,1) - d.pixel(1), used(:,2) - d.pixel(2))) < 1
            continue;
        end
        zTop = tableZ + blockH;
        s = d.size * (d.cam(3) - zTop) / (d.cam(3) - d.world(3));
        if ~(d.fill >= 0.88) || abs(s - blockSize) > 0.2*blockSize, continue; end
        top = vision.at_height(d, zTop);
        if hypot(top(1) - center(1), top(2) - center(2)) >= radius, continue; end
        P(end+1, :) = [top(1:2), tableZ + blockH/2];   %#ok<AGROW>
        Y(end+1, 1) = d.yaw;                           %#ok<AGROW>
        fprintf('visão: peça sem nome (%s) em cima do alvo em [%.3f %.3f]: também vai ser retirada\n', ...
                d.color, top(1:2));
    end
end

function [missing, clearTarget] = missing_objects(found, MODE, TASKS, TARGET_GREEN, clearTarget)
% objetos necessários que a visão não encontrou
%   modo 1   : as peças e os destinos das TASKS
%   modos 2-4: nenhum; mas sem o alvo não se pode desimpedir a zona dele
    if MODE == 1
        needed  = unique([TASKS(:,1); TASKS(:,2)])';
        missing = needed(~found(needed));
    else
        missing = [];
        if clearTarget == 1 && ~found(TARGET_GREEN)
            disp('AVISO: a visão não encontrou o alvo; não vou desimpedir a zona do alvo');
            clearTarget = 0;
        end
    end
end