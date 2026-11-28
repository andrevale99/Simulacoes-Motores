"""
Constantes compartilhadas pelas simulacoes do motor BLDC.
"""
import math

# ajustar conforme os limites reais do projeto original (nao enviados)
PI_IQ_MIN, PI_IQ_MAX = -50.0, 50.0

# Alinhamento da comutacao six-step com a FCEM do bldc.py (equivalente ao
# posicionamento dos sensores Hall). No bldc.py, a FCEM de cada fase e
# f = -trapezoidal(theta_e + phi), e a tabela de six_step_commutation()
# assume o setor 1 em 0-60 graus. Para torque positivo, as chaves devem
# comutar em theta_e = 30, 90, 150... graus, o que equivale a somar 150 graus
# (5*pi/6) ao angulo antes de buscar o setor. Medido por varredura em
# 0-360 graus: maximo torque exatamente em 150 graus.
SIX_STEP_THETA_OFFSET = 5.0 * math.pi / 6.0

# Partida em rampa V/f do six-step (usada quando MalhaAberta = true), com os
# valores do firmware (ENV_MOTOR_*). u e o duty da fase alta, em pu de Vdc
# (u = 1 -> tensao de linha = Vdc). Ao atingir VF_RAMP_END_RPM, passa para o
# PI de velocidade.
VF_ALIGN_U = 0.15          # pu - amplitude do alinhamento
VF_ALIGN_T = 0.5           # s - cada um dos 2 passos do alinhamento
VF_START_RPM = 60.0        # rpm mecanico - inicio da rampa
VF_RAMP_END_RPM = 500.0    # rpm mecanico - fim da rampa: entra na malha fechada
VF_RAMP_RPM_PER_S = 300.0  # rpm/s - taxa da rampa
VF_U_OFFSET = 0.10         # pu - amplitude em 0 rpm
VF_U_PER_RPM = 0.0002      # pu/rpm - inclinacao V/f
VF_U_MAX = 0.50            # pu - limite da amplitude
