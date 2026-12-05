function h = draw_cross(sim_interface, p, r, color)
% X por cima de um objeto
    %
    %   h = drawing.draw_cross(sim_interface, p, r, color)
    %
    %   p     : centro do objeto [x y z] no MUNDO [m]
    %   r     : meio comprimento de cada traço do X [m]
    %   color : [r g b] entre 0 e 1
    %   h     : identificador do desenho (para drawing.erase); 0 se falhar
    h = 0;
    try
        sim = drawing.get_sim(sim_interface);
        tz = getappdata(0, 'TABLE_Z');  if isempty(tz), tz = 0; end   % altura da mesa (main_program)
        z = tz + max(2*(p(3) - tz), 0) + 0.004; % um pouco acima da face de cima
        h = double(sim.addDrawingObject(sim.drawing_lines, 5, 0, -1, 2, color));
        sim.addDrawingObjectItem(h, [p(1) - r p(2) - r z, p(1) + r p(2) + r z]);    % desenha 1/2 da cruz
        sim.addDrawingObjectItem(h, [p(1) - r p(2) + r z, p(1) + r p(2) - r z]);    % desenha 1/2 da cruz
    catch

    end
end