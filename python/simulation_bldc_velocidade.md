# `simulation_bldc_velocidade`: funções de `bldc.py` e `inverter.py`

Este documento descreve as funções dos módulos [models/bldc.py](models/bldc.py) e
[lib/inverter.py](lib/inverter.py) usadas pela simulação de controle de velocidade
do BLDC com comutação six-step,
[`simulation_bldc_velocidade`](simulacao/velocidade.py#L29).

## Visão geral: um passo da simulação

A cada passo `dt`, o laço principal ([simulacao/velocidade.py:151-224](simulacao/velocidade.py#L151-L224)) faz:

```
theta_e = (P * theta_r) mod 2pi                       # posição elétrica do rotor
        |
        v
setor   = six_step_sector(theta_e + SIX_STEP_THETA_OFFSET)   # malha fechada
          six_step_sector(vf.theta_v)                         # partida V/f
        |
        v
carrier = inverter_carrier(Ts, t)                     # portadora triangular do PWM
gates   = six_step_gates(setor, duty_ref, carrier)    # estado das chaves (+1, -1, 0)
        |
        v
Vabc    = bldc_step_switched(gates, inverter, motor, time_sim, Tl, True)
          (inversor com diodos + motor: correntes, torque, velocidade, posição)
```

O `duty_ref` vem do PI de velocidade (malha fechada) ou da rampa V/f
(partida em malha aberta). Ele é a única grandeza de "controle". O resto é
a planta: inversor e motor.

### Variante com o modelo médio do inversor

[`simulation_bldc_velocidade_medio`](simulacao/velocidade_medio.py#L7) chama a mesma
função com `modelo_medio=True`. O controle (PID, V/f, setores) é igual. Só
muda a planta, que passa a ser:

```
da, db, dc = six_step_duties(setor, duty_ref)        # alta 0.5+d/2, baixa 0.5-d/2, flutuante 0.5
Vabc       = inverter_output_voltage(inverter, da, db, dc)   # polo = d*Vdc, sem portadora
bldc_step(Vabc, motor, time_sim, Tl, True)           # as 3 fases sempre ligadas
```

A tensão de linha média entre a fase alta e a baixa é a mesma (`duty*Vdc`),
mas sem o ripple do PWM. Não há diodos nem fase aberta: a fase "flutuante"
fica no meio do barramento e conduz corrente. Sem portadora, o passo `dt`
pode ser bem maior (por exemplo, `--dt 1e-5`).

---

## `models/bldc.py`

### `BLDCMotor` (dataclass)

Guarda os parâmetros e o estado do motor.

| Campo | Significado |
|---|---|
| `R`, `L`, `M` | resistência, indutância própria e mútua de fase |
| `Ke`, `Kt` | constante de FCEM [V/(rad/s)] e de torque [N.m/A] |
| `J`, `B` | inércia e atrito viscoso |
| `P` | pares de polos |
| `iabc`, `eabc` | correntes e FCEMs das três fases (estado) |
| `theta_e`, `omega_e` | ângulo e velocidade elétricos |
| `theta_r`, `omega_r` | ângulo e velocidade mecânicos |
| `Te` | torque eletromagnético |

Na simulação, o motor é criado com os valores de `lib/params.py` e atualizado
in-place por `bldc_step_switched()`.

### `TimeSimulation` (dataclass)

Agrupa `t0`, `tf` e `dt`. `bldc_step_switched()` usa só o `dt`.

### `trapezoidal_back_emf(theta)`

Forma de onda **normalizada** (amplitude 1) da FCEM trapezoidal, com período
2π:

| Faixa de `theta` | Valor |
|---|---|
| 0° – 30° | sobe de 0 a 1 |
| 30° – 150° | 1 (patamar) |
| 150° – 210° | desce de 1 a −1 |
| 210° – 330° | −1 (patamar) |
| 330° – 360° | sobe de −1 a 0 |

Cada patamar dura 120°, que é o intervalo de condução de uma fase no
six-step. Em `bldc_step_switched()`, a função de forma de cada fase é
`f_k = -trapezoidal_back_emf(theta_e + phi_k)`, com `phi_a = 0`,
`phi_b = -120°` e `phi_c = +120°`. O sinal negativo e essa defasagem
explicam o deslocamento de 150° em
[`SIX_STEP_THETA_OFFSET`](simulacao/constantes.py#L16): é o ângulo que faz a
comutação coincidir com os patamares da FCEM, como fariam os sensores Hall.

### `bldc_step_switched(gates, inverter, motor, time, Tl, trapezoidal_back_emf_flag)`

[models/bldc.py:71](models/bldc.py#L71). **É a função central da simulação:** integra
um passo de `dt` do conjunto inversor + motor, com neutro isolado (estrela
sem fio de neutro). Ela não recebe tensões prontas: as tensões dependem do
estado das chaves **e** do sentido das correntes, por causa dos diodos de
roda livre.

A parte elétrica do inversor (chaves, diodos e neutro) fica no `inverter.py`:
o motor só recebe a tensão de cada fase e integra os seus estados.

Etapas:

1. **Posição e FCEM.** Calcula `theta_e = P*theta_r`, `omega_e = P*omega_r`,
   as funções de forma `f_k` e as FCEMs `e_k = Ke * omega_r * f_k`.

2. **Tensão do inversor em cada fase.** Chama
   [`inverter_phase_voltages()`](#inverter_phase_voltagesinverter-gates-iabc-eabc-r),
   que devolve `v_k = polo_k - vn` (tensão da fase em relação ao neutro) para
   as fases que conduzem e `None` para as abertas, além do estado dos diodos.

3. **Dinâmica elétrica (Euler).** Para cada fase que conduz:

   ```
   di_k/dt = (v_k - R*i_k - e_k) / (L - M)
   ```

   Com menos de duas fases conectadas não há caminho para a corrente, e
   todas são zeradas.

4. **Bloqueio dos diodos.** Chama
   [`inverter_diode_blocking()`](#inverter_diode_blockingdiode-iabc) sobre as
   correntes novas: a corrente de uma perna que conduzia por diodo e cruzou
   zero vai a zero (a fase abre), e as duas que restam são ajustadas para
   valores iguais e opostos (`ia + ib + ic = 0`).

5. **Dinâmica mecânica (Euler explícito).** O torque e a derivada da
   velocidade são calculados no início do passo, com as correntes e a
   velocidade do instante `k`, antes da atualização das correntes:

   ```
   Te        = Kt * sum(i_k[k] * f_k)
   domega_r  = (Te - Tl - B*omega_r[k]) / J
   theta_r  += omega_r[k] * dt
   omega_r  += domega_r * dt
   ```

**Retorno:** `Vabc`, as tensões de terminal de cada fase em relação ao
neutro do motor (`v_k = polo_k - vn`). Para uma fase aberta, o valor
retornado é a própria FCEM. É o que vai para as colunas `Va`, `Vb` e `Vc` do CSV.

O modelo reproduz naturalmente:

- a roda livre durante o PWM (fase alta com a chave desligada conduz pelo
  diodo inferior);
- a corrente de comutação, que continua pelo diodo na fase que acabou de
  sair de condução até se extinguir;
- a condução por diodo de uma fase "flutuante" quando a FCEM a leva para
  fora do barramento.

---

## `lib/inverter.py`

### `Inverter` (dataclass)

Guarda só a tensão do barramento CC, `Vdc`. `__post_init__` rejeita
`Vdc <= 0`. A simulação cria `Inverter(Vdc=args.Vdc)` e o repassa a
`bldc_step_switched()`.

### `inverter_carrier(Ts, t)`

Portadora triangular simétrica de período `Ts = 1/Fsw`, normalizada entre
0 e 1:

```
fase = (t mod Ts) / Ts
carrier = 2*fase          se fase < 0.5   (sobe 0 -> 1)
          2 - 2*fase      caso contrário  (desce 1 -> 0)
```

É comparada com o `duty_ref` para gerar o PWM da fase alta.

### `six_step_sector(theta_e)`

Converte um ângulo elétrico [rad] no setor de comutação, de 1 a 6, com
60° por setor:

```
setor = int((theta_e mod 2pi) / (pi/3)) + 1     (limitado a 6)
```

Na simulação, o ângulo de entrada depende da fase:

- **Malha fechada:** `motor.theta_e + SIX_STEP_THETA_OFFSET`, a posição real
  do rotor alinhada à FCEM (equivalente aos sensores Hall).
- **Partida V/f:** `vf.theta_v`, o ângulo comandado pela rampa, sem
  realimentação de posição.

### `SIX_STEP_TABLE`

Tabela que diz, para cada setor, o papel de cada fase:
`1` = alta (ligada a `Vdc`), `-1` = baixa (ligada a 0 V), `0` = flutuante.

| Setor | Faixa | A | B | C |
|---|---|---|---|---|
| 1 | 0° – 60° | alta | baixa | flutuante |
| 2 | 60° – 120° | alta | flutuante | baixa |
| 3 | 120° – 180° | flutuante | alta | baixa |
| 4 | 180° – 240° | baixa | alta | flutuante |
| 5 | 240° – 300° | baixa | flutuante | alta |
| 6 | 300° – 360° | flutuante | baixa | alta |

### `six_step_gates(sector, duty, carrier)`

[lib/inverter.py:228](lib/inverter.py#L228). Traduz o setor e o duty no comando das
chaves de cada perna, no esquema **H_PWM-L_ON**:

| Papel da fase | Comando da perna |
|---|---|
| alta | `+1` (chave superior ligada) se `duty > carrier`, senão `0` (as duas desligadas) |
| baixa | `-1` (chave inferior sempre ligada) |
| flutuante | `0` (as duas desligadas) |

Retorna `(ga, gb, gc)`. Com `duty = 1` a fase alta fica sempre ligada (onda
quadrada plena). Com `duty < 1`, ela é chaveada na frequência `Fsw`, e a
tensão média aplicada fica proporcional ao duty. Quando a chave superior
desliga, a corrente da fase alta continua pelo diodo inferior da mesma
perna (roda livre).

Por dentro, usa `inverter_gate_state(duty, carrier)`, que só faz a
comparação `1 if duty > carrier else 0`.

### `inverter_phase_voltages(inverter, gates, iabc, eabc, R)`

[lib/inverter.py:323](lib/inverter.py#L323). Chamada por `bldc_step_switched()`.
Resolve o inversor perna a perna com o motor em estrela e neutro isolado:

1. tensão de polo de cada perna com
   [`inverter_pole_voltages()`](#inverter_pole_voltagesinverter-gates-currents):
   `Vdc`, `0` ou aberta (`None`);
2. tensão do neutro: com o conjunto `C` das pernas que conduzem e
   `u_k = polo_k - R*i_k - e_k`, faz `vn = média de u_k em C`, o que garante
   `ia + ib + ic = 0`. Para cada perna aberta, verifica com
   [`inverter_open_leg_clamp()`](#inverter_open_leg_clampinverter-v_open)
   se a tensão que a FCEM imporia no polo (`vn + e_k`) saiu de `[0, Vdc]`;
   se saiu, o diodo correspondente passa a conduzir e `vn` é recalculado.

Retorna `(vabc, diode)`: `vabc[k] = polo_k - vn` para as pernas que conduzem
e `None` para as abertas, e o estado dos diodos, usado depois por
`inverter_diode_blocking()`.

### `inverter_diode_blocking(diode, iabc)`

[lib/inverter.py:371](lib/inverter.py#L371). Chamada por `bldc_step_switched()`
depois da integração das correntes. Um diodo só conduz num sentido: se a
corrente de uma perna que conduzia por diodo cruzou zero, ela vai a zero (a
fase abre). Se restarem duas correntes, elas são ajustadas para valores
iguais e opostos; com menos de duas, todas vão a zero. Retorna as correntes
corrigidas.

### `inverter_pole_voltages(inverter, gates, currents)`

[lib/inverter.py:279](lib/inverter.py#L279). Chamada dentro de
`inverter_phase_voltages()`. Determina a tensão de polo de cada perna (em relação
ao negativo do barramento) a partir do comando e do sentido da corrente:

| Comando | Corrente | Polo | Diodo |
|---|---|---|---|
| `+1` | qualquer | `Vdc` | `0` |
| `-1` | qualquer | `0` | `0` |
| `0` | `> 0` (saindo para o motor) | `0` (diodo inferior conduz) | `-1` |
| `0` | `< 0` (entrando no inversor) | `Vdc` (diodo superior conduz) | `+1` |
| `0` | `= 0` | `None` (perna aberta) | `0` |

Retorna `(poles, diode)`. O vetor `diode` é usado depois para detectar o
bloqueio do diodo quando a corrente cruza zero (`inverter_diode_blocking()`).

### `inverter_open_leg_clamp(inverter, v_open)`

[lib/inverter.py:308](lib/inverter.py#L308). Também é chamada dentro de
`inverter_phase_voltages()`. Uma perna aberta só continua aberta enquanto a
tensão que a FCEM impõe no seu polo (`v_open = vn + e_k`) estiver dentro do
barramento:

| `v_open` | Resultado |
|---|---|
| `> Vdc` | diodo superior conduz → `(Vdc, +1)` |
| `< 0` | diodo inferior conduz → `(0.0, -1)` |
| em `[0, Vdc]` | continua aberta → `(None, 0)` |

---

## Funções desses módulos que esta simulação **não** usa

(Com `modelo_medio=True`, ela usa `bldc_step()` e `inverter_output_voltage()`
no lugar de `bldc_step_switched()` e da portadora; veja acima.)

- `bldc_step()`: recebe as tensões de fase prontas (as três pernas sempre
  comandadas). Não modela diodos nem fase aberta. É usada na simulação FOC
  (`simulation_bldc_malha_corrente_velocidade`).
- `inverter_output_voltage()` e `switching_output_voltage()`: modelo médio e
  PWM das três pernas (SVPWM/senoidal).
- `six_step_commutation()`: six-step simplificado, que aproxima a fase
  flutuante por duty 0.5 (meio barramento). Aparece só em `exemplos.py` e
  no autoteste do `inverter.py`.
- `line_to_line_voltages()`: tensões de linha a partir das de fase.
