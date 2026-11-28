"""
Controle de velocidade six-step com o modelo medio do inversor.
"""
from .velocidade import simulation_bldc_velocidade


def simulation_bldc_velocidade_medio(args):
    """
    Mesmo controle de velocidade six-step de simulation_bldc_velocidade()
    (PID em pu, partida V/f opcional, vetor de referencia), mas com o
    MODELO MEDIO do inversor: inverter_output_voltage() com os duty cycles
    de six_step_duties() e bldc_step(). Sem portadora, o passo de integracao
    pode ser maior que no modelo chaveado (informe Dt > 0).
    """
    return simulation_bldc_velocidade(args, modelo_medio=True)
