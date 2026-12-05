function [S, status] = pilha_pre_definida(action, S, ctx)
% PILHA_PRE_DEFINIDA  MODO 1: executa a lista TASKS (empilhar no alvo verde),
%                     uma tarefa por chamada de 'step'.
%
%   [S, status] = modes.pilha_pre_definida('init', [], ctx)
%   [S, status] = modes.pilha_pre_definida('step', S, ctx)
%
%   ctx    : contexto criado em main_program (robô, simulador, cfg, objetos,
%            posições guardadas POS/YAW, fotografia inicial VIS, opções)
%   S      : estado do modo (tarefa seguinte, posições atualizadas, desenhos)
%   status : 'running'  - ainda há trabalho
%            'finished' - todas as tarefas feitas (já celebrou e voltou a casa)
%            'failed'   - uma tarefa falhou (já assinalou a falha)
%
% As posições vêm de ctx.POS (câmara ou simulador, lidas uma vez no início)
% e são atualizadas aqui sempre que uma peça muda de sítio.

    status = 'running';
    switch action
        case 'init'
            % INIT: começa na tarefa 1, com uma cópia das posições (que vai sendo atualizada)
            S = struct('iTask', 1, 'POS', ctx.POS, 'YAW', ctx.YAW, 'hPlan', ctx.hPlan);
            setappdata(0, 'VISION_LAST_IMG', []);   % ainda não há fotografias de confirmação

        case 'step'
            % STEP: uma tarefa da lista TASKS por chamada; quando acabam, celebra e termina
            T = ctx.TASKS;
            if S.iTask <= size(T, 1)
                if ctx.SHOW_VISION == 1                 % plano das TASKS
                    S.hPlan = show_tasks(ctx, S);
                end
                obj = T(S.iTask, 1);
                fprintf('\n--- tarefa %d de %d ---\n', S.iTask, size(T, 1));

                % onde está o objeto e onde o pousar (referencial do MUNDO)
                objPos   = S.POS(obj, :);
                placePos = S.POS(T(S.iTask, 2), :) ...
                           + [T(S.iTask, 3), T(S.iTask, 4), (T(S.iTask, 5) - 1)*ctx.BLOCK_H];

                % orientação do cubo (para alinhar os dedos com as faces)
                objYaw = [];
                if ctx.IS_CUBE(obj) && ctx.USE_VISION == 1
                    if ~isnan(S.YAW(obj)), objYaw = S.YAW(obj); end       % yaw da câmara
                elseif ctx.IS_CUBE(obj) && ctx.USE_OBJECT_YAW
                    o = ctx.sim_interface.get_target_orientation(obj);
                    objYaw = o(3);
                end

                % apanhar e pousar (bloqueante: só volta quando acabou ou falhou)
                [okT, whyT, placeUsed] = aux.pick_and_place(ctx.robot_arm, ctx.sim_interface, ctx.cfg, ...
                                                 objPos, placePos, objYaw, ctx.HALF_H(obj), top_color(ctx, T, S.iTask), ...
                                                 pick_color(ctx, obj), ctx.cfg.STACK_YAW);
                if ~okT
                    fprintf('ERRO na tarefa %d: %s\n', S.iTask, whyT);
                    aux.signal_failure(ctx.SHAKE, ctx.robot_arm, ctx.sim_interface, ctx.Links, ...
                                       ctx.qMin, ctx.qMax, ctx.FAIL_POSE);
                    status = 'failed';
                    return;
                end
                % se a pilha tinha sido mexida, o destino mudou com ela
                tgt = T(S.iTask, 2);
                S.POS(tgt, 1:2) = S.POS(tgt, 1:2) + placeUsed(1:2) - placePos(1:2);
                % a peça está agora no destino (guardar o seu centro)
                S.POS(obj, :) = [placeUsed(1:2), ctx.TABLE_Z + (T(S.iTask, 5) - 1)*ctx.BLOCK_H + ctx.HALF_H(obj)];
                if ~isnan(ctx.cfg.STACK_YAW), S.YAW(obj) = ctx.cfg.STACK_YAW; end   % e com o yaw da pilha
                S.iTask = S.iTask + 1;
            else
                % todas as tarefas feitas: mostrar, celebrar e voltar à pose inicial
                if ctx.SHOW_VISION == 1
                    S.hPlan = show_tasks(ctx, S);
                end
                if ctx.CELEBRATE == 1
                    aux.celebrate(ctx.robot_arm, ctx.sim_interface, ctx.Links, ctx.qMin, ctx.qMax, ctx.SHAKE);
                end
                movement.go_home(ctx.SHAKE, ctx.robot_arm, ctx.sim_interface, ctx.Links, ctx.qMin, ctx.qMax, ...
                                 [], deg2rad(ctx.HOME_POSE));
                status = 'finished';
            end
    end
end

% =========================================================================
% Visualização: plano das TASKS sobre a fotografia inicial (as marcas seguem
% as posições guardadas em S.POS: uma peça já empilhada aparece no alvo,
% mesmo que a imagem seja a de antes)
% =========================================================================
function hOut = show_tasks(ctx, S)
    % monta uma seta por tarefa (feitas a cinzento, a próxima grossa) sobre a
    % fotografia inicial e chama drawing.show_vision
    hOut = S.hPlan;
    try
        POS = S.POS;  T = ctx.TASKS;  iTask = S.iTask;
        n = size(POS, 1);
        top = [POS(:,1:2), POS(:,3) + ctx.HALF_ALL(:)];      % face de cima de cada objeto
        pix = vision.cam_map(ctx.VIS.cam, top);
        found = all(~isnan(POS), 2);
        names = ctx.OBJ_NAME(1:n);
        steps = struct('from', {}, 'to', {}, 'color', {}, 'label', {});
        for i = 1:size(T, 1)
            obj = T(i, 1);  tgt = T(i, 2);
            to = POS(tgt, :) + [T(i, 3), T(i, 4), (T(i, 5) - 1)*ctx.BLOCK_H];
            from = POS(obj, :);
            if i < iTask, from = to; end                     % já feita: a peça está no destino
            steps(end+1) = struct('from', from, 'to', to, 'color', ctx.OBJ_COLOR{obj}, ...
                                  'label', sprintf('%s -> nível %d', ctx.OBJ_NAME{obj}, T(i, 5))); %#ok<AGROW>
            if i < iTask, names{obj} = sprintf('%s (nível %d)', ctx.OBJ_NAME{obj}, T(i, 5)); end
        end
        if ctx.USE_VISION == 1, src = 'câmara'; else, src = 'simulador'; end
        info = {'MODO 1: PILHA PRÉ-DEFINIDA', sprintf('posições: %s', src)};
        extras = vision.plan_view(ctx.VIS.cam, steps, iTask, info);
        % a fotografia mais recente (a última de confirmação, se já houver): as
        % marcas seguem S.POS, por isso ficam certas; sem as manchas antigas
        img = getappdata(0, 'VISION_LAST_IMG');  det = ctx.VIS.det;
        if isempty(img), img = ctx.VIS.img; else, det = []; end
        hOut = drawing.show_vision(ctx.sim_interface, img, det, names, ...
                   ctx.OBJ_COLOR(1:n), POS, pix, found, ctx.VIS.truth, S.YAW, ctx.VIS.truthYaw, ...
                   S.hPlan, sprintf('Modo 1: tarefa %d de %d', min(iTask, size(T, 1)), size(T, 1)), extras);
    catch errS
        fprintf(2, 'AVISO show_tasks: %s\n', errS.message);
    end
end

% -------------------------------------------------------------------------
function c = top_color(ctx, T, i)
% cor do que está no topo do destino da tarefa i, para a confirmação antes
% de pousar (vision.check_place): no nível 1 o próprio destino (o alvo verde),
% senão a peça pousada no nível anterior do mesmo destino. false = não confirmar
    c = false;
    if ctx.USE_VISION ~= 1, return; end
    tgt = T(i, 2);  lvl = T(i, 5);
    if lvl <= 1
        c = ctx.OBJ_COLOR{tgt};
    else
        j = find(T(1:i-1, 2) == tgt & T(1:i-1, 5) == lvl - 1, 1, 'last');
        if isempty(j), c = true; else, c = ctx.OBJ_COLOR{T(j, 1)}; end
    end
end

function c = pick_color(ctx, obj)
% cor da peça a apanhar, para a confirmar com a câmara antes de a ir buscar
% ('' = não confirmar: sem visão)
    c = '';
    if ctx.USE_VISION == 1, c = ctx.OBJ_COLOR{obj}; end
end