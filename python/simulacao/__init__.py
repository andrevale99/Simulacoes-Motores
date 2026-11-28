"""
Simulacoes do motor BLDC, uma por arquivo:

    malha_corrente_velocidade.py  simulation_bldc_malha_corrente_velocidade (FOC + SVPWM)
    velocidade.py                 simulation_bldc_velocidade (six-step, PID em pu)
    velocidade_medio.py           simulation_bldc_velocidade_medio (idem, inversor medio)
    velocidade_vf.py              simulation_bldc_velocidade_vf (so V/f, malha aberta)
    constantes.py                 constantes compartilhadas (V/f, alinhamento six-step)
"""
from .malha_corrente_velocidade import simulation_bldc_malha_corrente_velocidade
from .velocidade import simulation_bldc_velocidade
from .velocidade_medio import simulation_bldc_velocidade_medio
from .velocidade_vf import simulation_bldc_velocidade_vf

__all__ = [
    "simulation_bldc_malha_corrente_velocidade",
    "simulation_bldc_velocidade",
    "simulation_bldc_velocidade_medio",
    "simulation_bldc_velocidade_vf",
]
