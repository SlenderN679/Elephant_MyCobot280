function wait_sim(sim_interface, T)
% WAIT_SIM  Espera T segundos de tempo de simulação (ex.: dar tempo à garra
%           para abrir ou fechar).
%
%   aux.wait_sim(sim_interface, T)
    t0 = sim_interface.get_simulation_time();
    while sim_interface.get_simulation_time() - t0 < T
        sim_interface.step_simulation();
    end
end