"""
Controle de velocidade do motor BLDC com comutacao six-step (PID em pu),
com inversor chaveado (perna a perna) ou medio.
"""
import bisect
import math

from lib.pid_controller import pid_controller_init, pid_controller_update
from lib.inverter import (
    Inverter,
    inverter_output_voltage,
    inverter_carrier,
    six_step_sector,
    six_step_gates,
    six_step_duties,
)
from models.bldc import BLDCMotor, TimeSimulation, bldc_step, bldc_step_switched
from lib.auxs import rpm_to_rads, TWO_PI
from lib.progressbar import progress_bar_init, progress_bar_update, progress_bar_finish
from lib.vf_ramp import VfRamp

from .constantes import (
    SIX_STEP_THETA_OFFSET,
    VF_ALIGN_U, VF_ALIGN_T, VF_START_RPM, VF_RAMP_END_RPM,
    VF_RAMP_RPM_PER_S, VF_U_OFFSET, VF_U_PER_RPM, VF_U_MAX,
)


def simulation_bldc_velocidade(args, modelo_medio=False):
    """
    Controle de velocidade do motor BLDC com comutacao six-step.

        referencia -> PID de velocidade (em pu) -> amplitude -> six-step

    O PID trabalha em por unidade (referencia = 1, realimentacao =
    omega_r / omega_ref) e sua saida, limitada a [0, 1], e a AMPLITUDE da
    tensao (0 = sem tensao, 1 = onda quadrada plena). Apenas rotacao no
    sentido positivo (rpm > 0) e suportada.

    Com MalhaAberta = true, a partida e feita em rampa V/f (VF_*): alinhamento
    em 2 passos e comutacao forcada pelo angulo comandado, sem usar a posicao
    do rotor. Ao atingir VF_RAMP_END_RPM, passa para o PI de velocidade.

    Referencia: args.rpmRef = [(t0, rpm0), (t1, rpm1), ...] em degraus (cada
    rpm vale de t_i ate t_(i+1)); se vazio, usa args.rpm constante. A base do
    pu e o maior rpm da referencia. Na troca V/f -> PI, a referencia sai da
    velocidade medida e vai em rampa (VF_RAMP_RPM_PER_S) ate o valor do vetor
    naquele instante; dai em diante segue os degraus do vetor.

    Inversor:
      * modelo_medio=False: perna a perna (chaves + diodos, bldc_step_switched),
        com o PWM H_PWM-L_ON resolvido a cada passo pela portadora;
      * modelo_medio=True: modelo medio (inverter_output_voltage + bldc_step),
        com os duty cycles de six_step_duties() (fase alta 0.5 + d/2, baixa
        0.5 - d/2, flutuante 0.5). A tensao de linha media e a mesma (d*Vdc),
        mas sem o ripple do PWM e com a fase "flutuante" ligada ao ponto
        medio do barramento (ela conduz, em vez de ficar aberta).
    """

    motor = BLDCMotor(
        R=args.R, L=args.L, M=args.M, Ke=args.Ke,
        J=args.J, B=args.B, P=args.P, Kt=args.Kt,
    )

    # Vetor de referencia [(t, omega)] em degraus; sem vetor, args.rpm constante
    pontos_ref = args.rpmRef if args.rpmRef else [(0.0, args.rpm)]
    if any(rpm <= 0.0 for _, rpm in pontos_ref):
        print("Erro: o controle six-step em pu exige rpm > 0.")
        return 1
    ref_tempos = [t for t, _ in pontos_ref]
    ref_omegas = [rpm_to_rads(rpm) for _, rpm in pontos_ref]

    def omega_alvo(t):
        """Referencia do vetor no instante t (degraus)."""
        i = bisect.bisect_right(ref_tempos, t) - 1
        return ref_omegas[max(i, 0)]

    # Base do pu do PI: o maior rpm da referencia
    omega_ref = max(ref_omegas)

    Ts = 1/args.Fsw
    if args.Dt > 0.0:
        dt = args.Dt
        # No modelo medio nao ha portadora: dt so precisa resolver a dinamica
        if dt > Ts/2.0 and not modelo_medio:
            print(f"Aviso: Dt={dt:.6e} s e maior que metade do periodo de "
                  f"chaveamento (Ts={Ts:.6e} s).")
    else:
        dt = Ts / args.PwmSamples

    time_sim = TimeSimulation(t0=0.0, tf=args.Tf, dt=dt)
    total_steps = int((time_sim.tf - time_sim.t0)/dt + 0.5) + 1

    print(f"\nInversor: {'modelo medio' if modelo_medio else 'chaveado (perna a perna)'}")
    print(f"Periodo de chaveamento (Ts) = {Ts:.9e} s")
    print(f"Passo de integracao (dt)    = {dt:.9e} s")
    print(f"Total de passos da simulacao ~ {total_steps}\n")

    if total_steps > 5_000_000:
        print(f"Aviso: {total_steps} passos -- a simulacao pode demorar bastante.")

    inverter = Inverter(Vdc=args.Vdc)

    dtOmega = 1e-3

    print("Referencia de velocidade (degraus):")
    for t_i, rpm_i in pontos_ref:
        print(f"  t >= {t_i:.3f} s -> {rpm_i:.2f} RPM")
    print(f"omega base do pu = {omega_ref:.6f} rad/s")

    # PID de velocidade em pu: Kp = 5, Ki = 1, saida (duty) em [0, 1]
    # pi_omega = pid_controller_init(args.KpOmega, args.KiOmega, 0.0, dtOmega,
    #                                True, 0.0, True, 1.0)
    pi_omega = pid_controller_init(args.KpOmega, args.KiOmega, args.KdOmega, dtOmega,
                                   True, 0.0, True, 1.0)

    t_next_omega = time_sim.t0
    duty_ref = 0.0      # duty da chave superior da fase alta, em [0, 1]

    # Referencia de velocidade vista pelo PI. Sem V/f, segue o vetor desde o
    # inicio; com V/f, parte da velocidade da troca e vai em rampa ate o vetor
    omega_cmd = omega_alvo(time_sim.t0)
    omega_cmd_rate = rpm_to_rads(VF_RAMP_RPM_PER_S)    # rad/s por segundo
    rampa_troca = False    # True enquanto omega_cmd ainda nao alcancou o vetor

    vf = None
    if args.MalhaAberta:
        # Alinhamento no meio dos setores 1 (A alto, B baixo) e 2 (A alto,
        # C baixo), como no firmware; a rampa segue a partir do setor 2
        vf = VfRamp(P=motor.P, v_base=1.0,
                    u_align=VF_ALIGN_U, t_align=VF_ALIGN_T,
                    rpm_start=VF_START_RPM, rpm_end=VF_RAMP_END_RPM,
                    rpm_per_s=VF_RAMP_RPM_PER_S, u_offset=VF_U_OFFSET,
                    u_per_rpm=VF_U_PER_RPM, u_max=VF_U_MAX,
                    align_angles=(math.pi/6.0, math.pi/2.0))
        print(f"Partida V/f: alinhamento 2 x {VF_ALIGN_T} s (u = {VF_ALIGN_U}), "
              f"rampa de {VF_START_RPM:.0f} a {VF_RAMP_END_RPM:.0f} rpm "
              f"a {VF_RAMP_RPM_PER_S:.0f} rpm/s")

    try:
        log_file = open(args.filename, "w")
    except OSError as e:
        print(f"Erro ao criar o arquivo de log: {e}")
        return 1

    log_file.write("time;Va;Vb;Vc;ia;ib;ic;ea;eb;ec;Te;theta_r;"
                   "omega_r;duty_ref;sector;vf;omega_cmd;da;db;dc\n")

    pb = progress_bar_init(time_sim.t0, time_sim.tf, time_sim.dt)

    for k in range(total_steps):
        t = time_sim.t0 + k*dt

        if t > time_sim.tf:
            break

        # Degrau de carga: a partir de Ttl, o torque de carga passa a Tlnew
        if t >= args.Ttl:
            args.Tl = args.Tlnew

        motor.theta_e = (motor.P * motor.theta_r) % TWO_PI

        if vf is not None and not vf.finished:
            # Partida em malha aberta: setor pelo angulo comandado da rampa,
            # sem usar a posicao do rotor
            vf.update(dt, motor.omega_r)
            duty_ref = vf.u
            sector = six_step_sector(vf.theta_v)

            if vf.finished:
                # Transferencia sem degrau: a referencia parte da velocidade
                # atual (erro nulo) e o integrador comeca no duty atual
                print(f"\nRampa V/f concluida em t = {t:.4f} s "
                      f"({motor.omega_r*60/TWO_PI:.1f} rpm, u = {vf.u:.3f}) "
                      f"-> malha fechada.\n")
                omega_cmd = motor.omega_r
                rampa_troca = True
                pi_omega.integral = duty_ref
                t_next_omega = t + dt
        else:
            # Malha de velocidade em pu (base omega_ref)
            if t >= t_next_omega:
                alvo = omega_alvo(t)
                if rampa_troca:
                    # Depois da troca, vai em rampa ate o vetor, nos 2 sentidos
                    # (fim da rampa por distancia, nao por igualdade de float:
                    # omega_cmd + (alvo - omega_cmd) nem sempre da alvo exato)
                    passo = omega_cmd_rate*dtOmega
                    if abs(alvo - omega_cmd) <= passo:
                        omega_cmd, rampa_troca = alvo, False
                    else:
                        omega_cmd += math.copysign(passo, alvo - omega_cmd)
                else:
                    omega_cmd = alvo
                duty_ref = pid_controller_update(pi_omega, omega_cmd/omega_ref,
                                                 motor.omega_r/omega_ref)
                t_next_omega += dtOmega

            # Setor de comutacao (com o alinhamento da FCEM)
            sector = six_step_sector(motor.theta_e + SIX_STEP_THETA_OFFSET)

        da, db, dc = six_step_duties(sector, duty_ref)

        if modelo_medio:
            # Inversor medio: tensoes de fase pelos duty cycles, sem portadora
            Vabc = inverter_output_voltage(inverter, da, db, dc)
            bldc_step(Vabc, motor, time_sim, args.Tl, True)
        else:
            # Inversor + motor (fase flutuante aberta, roda livre pelos diodos)
            carrier = inverter_carrier(Ts, t)
            gates = six_step_gates(sector, duty_ref, carrier)
            Vabc = bldc_step_switched(gates, inverter, motor, time_sim, args.Tl, True)

        progress_bar_update(pb, t)

        log_file.write(
            f"{t:.6f};{Vabc[0]:.3f};{Vabc[1]:.3f};{Vabc[2]:.3f};"
            f"{motor.iabc[0]:.4f};{motor.iabc[1]:.4f};{motor.iabc[2]:.4f};"
            f"{motor.eabc[0]:.4f};{motor.eabc[1]:.4f};{motor.eabc[2]:.4f};"
            f"{motor.Te:.4f};{motor.theta_r:.3f};"
            f"{motor.omega_r:.4f};{duty_ref:.4f};{sector};"
            f"{int(vf is not None and not vf.finished)};{omega_cmd:.4f};"
            f"{da:.4f};{db:.4f};{dc:.4f}\n"
        )

    progress_bar_finish(pb)
    log_file.close()

    # Libera as variaveis que nao serao mais usadas (so args.filename segue
    # para o plot). As do laco so existem se ele executou o trecho em que
    # sao criadas.
    del (motor, pontos_ref, ref_tempos, ref_omegas, omega_alvo, omega_ref,
         Ts, dt, time_sim, total_steps, inverter, dtOmega, t_i, rpm_i,
         pi_omega, t_next_omega, duty_ref, omega_cmd, omega_cmd_rate,
         rampa_troca, vf, log_file, pb)
    if "Vabc" in locals():
        del k, t, sector, da, db, dc, Vabc
    if "gates" in locals():
        del carrier, gates
    if "alvo" in locals():
        del alvo
    if "passo" in locals():
        del passo

    print(f"\n\nSimulacao concluida. Resultados em \"{args.filename}\".\n")

    return 0
