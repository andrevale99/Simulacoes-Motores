# NoBreakMotors

Simulador de motores BLDC (e, em parte, DC) em Python, com modelos de
inversor trifásico, modulação SVPWM e six-step, controladores PID e
partida em malha aberta por rampa V/f. O repositório também traz arquivos
de parâmetros de motores retirados da literatura e scripts para gerar os
gráficos das simulações e compará-las com ensaios de bancada.

## Estrutura

```
.
├── python/                          simulador
│   ├── main.py                      ponto de entrada
│   ├── exemplos.py                  exemplos de uso do inversor e do BLDC
│   ├── simulacao/                   laços de simulação, um por arquivo
│   │   ├── malha_corrente_velocidade.py   FOC + SVPWM
│   │   ├── velocidade.py            six-step com inversor perna a perna
│   │   ├── velocidade_medio.py      six-step com o modelo médio do inversor
│   │   ├── velocidade_vf.py         só a partida V/f (malha aberta)
│   │   └── constantes.py            constantes da partida V/f e do six-step
│   ├── models/
│   │   ├── bldc.py                  modelo do motor BLDC
│   │   └── dc.py                    modelo do motor DC com escovas
│   ├── lib/
│   │   ├── params.py                parâmetros: defaults, arquivo de config e CLI
│   │   ├── inverter.py              inversor de dois níveis, six-step e perna a perna
│   │   ├── svpwm.py                 modulação vetorial (SVPWM)
│   │   ├── transforms.py            transformadas de Clarke e Park
│   │   ├── pid_controller.py        PID com anti-windup e PID não linear (NPID)
│   │   ├── vf_ramp.py               partida em malha aberta por rampa V/f
│   │   ├── ganhos.py                cálculo dos ganhos dos PIs a partir do motor
│   │   ├── progressbar.py           barra de progresso da simulação
│   │   └── auxs.py                  conversões rpm <-> rad/s
│   ├── tools/                       gráficos a partir do CSV das simulações
│   ├── rodar-simulacoes.sh          roda várias simulações e gera os gráficos
│   ├── comparar-ensaio.sh           compara simulações com ensaios de bancada
│   ├── simulation_bldc_velocidade.md   documentação da simulação six-step
│   └── test/                        logs de ensaio (stm32/) e resultados
└── motors/
    ├── bldc/                        arquivos de parâmetros de motores BLDC
    └── dc/                          arquivo de parâmetros de motor DC
```

## Requisitos

- Python 3 com `numpy`, `pandas` e `matplotlib`;
- uma instalação de LaTeX, porque os gráficos de `tools/` usam
  `text.usetex = True`.

```bash
pip install numpy pandas matplotlib
```

## Como usar

Os módulos são importados a partir da pasta `python/` (`lib.*`,
`models.*`, `simulacao`), então rode tudo de dentro dela:

```bash
cd python
python3 main.py -c ../motors/bldc/bldc_barros.txt
```

A simulação grava um CSV (separado por `;`) com uma linha por passo de
integração. Ela não gera gráficos: eles são feitos depois, a partir do
CSV, pelos scripts de [tools/](python/tools/) (ver
[Ferramentas auxiliares](#ferramentas-auxiliares)).

### Parâmetros

Cada parâmetro é resolvido nesta ordem de prioridade:

1. argumento de linha de comando;
2. arquivo de configuração passado com `-c`;
3. valor padrão em `DEFAULTS` ([lib/params.py](python/lib/params.py)).

O arquivo de configuração usa o formato `CHAVE = VALOR` (ou
`CHAVE VALOR`), com comentários iniciados por `#`. Exemplo de sobrescrita
pela linha de comando:

```bash
python3 main.py -c ../motors/bldc/a2212.txt --rpm 800 --Tf 1.0 -o saida.csv
```

| Grupo | Chaves |
|---|---|
| Planta | `motor` (`bldc` ou `dc`) |
| Motor | `R`, `L`, `M`, `Ke`, `Kt`, `J`, `B`, `P` (pares de polos), `Tl` |
| Chaveamento | `Fsw`, `PwmSamples` |
| Tempo | `Tf`, `Dt` (`Dt = 0` usa `1/Fsw / PwmSamples`); a simulação sempre começa em t = 0 |
| Degrau de carga | `Ttl` (instante), `Tlnew` (novo torque) |
| Barramento | `Vdc` |
| Controladores | `KpOmega`, `KiOmega`, `KdOmega`, `KpId`, `KiId`, `KdId`, `KpIq`, `KiIq`, `KdIq` |
| Referência | `rpm`, `rpmRef` (degraus `"t0:rpm0, t1:rpm1, ..."`) |
| Partida | `MalhaAberta` (`true`/`false`, `1`/`0`, ...) |
| Saída | `file` (ou `-o`/`--file`) |

`python3 main.py -h` lista todas as opções. `python3 lib/params.py -c arquivo.txt`
mostra os valores finais depois de combinar as três fontes.

### Escolha da simulação

A simulação BLDC executada é escolhida em [main.py](python/main.py), pela
constante `SIMULACAO_BLDC`, que recebe uma das chaves do dicionário
`SIMULACOES_BLDC`. Hoje ela vale `"velocidade_medio"`.

| Chave | Função | Controle | Modelo da planta |
|---|---|---|---|
| `malha_corrente_velocidade` | `simulation_bldc_malha_corrente_velocidade` | FOC: PI de velocidade (1 ms) → `iq_ref`; PIs de `id` e `iq` (a cada `Ts`) → SVPWM | `bldc_step`: tensões de fase vindas das chaves das três pernas |
| `velocidade` | `simulation_bldc_velocidade` | Six-step H_PWM-L_ON; PID de velocidade em pu com saída (duty) em `[0, 1]`; partida V/f opcional (`MalhaAberta`) e referência em degraus (`rpmRef`) | `bldc_step_switched`: inversor perna a perna com diodos de roda livre e fase flutuante aberta |
| `velocidade_medio` | `simulation_bldc_velocidade_medio` | O mesmo controle de `velocidade` | `bldc_step` com o modelo médio do inversor (`six_step_duties` + `inverter_output_voltage`); aceita `Dt` maior |
| `velocidade_vf` | `simulation_bldc_velocidade_vf` | Só a partida V/f em malha aberta: alinhamento, rampa até `rpm` e permanência nessa velocidade, sem PI | `bldc_step` com o modelo médio do inversor |

As constantes da partida V/f (`VF_*`) e o deslocamento de comutação
`SIX_STEP_THETA_OFFSET` ficam em
[simulacao/constantes.py](python/simulacao/constantes.py). A simulação
six-step é descrita em detalhes em
[simulation_bldc_velocidade.md](python/simulation_bldc_velocidade.md).

**Motor DC:** o modelo existe em [models/dc.py](python/models/dc.py), mas
no momento não há simulação de motor DC em `simulacao/`. Com
`motor = dc`, o `main.py` termina com uma mensagem de erro.

### Colunas do CSV

- FOC: `time;Va;Vb;Vc;ia;ib;ic;ea;eb;ec;id;iq;Te;theta_r;omega_r;iq_ref;vd_ref;vq_ref;vf;omega_cmd`
- Six-step e V/f: `time;Va;Vb;Vc;ia;ib;ic;ea;eb;ec;Te;theta_r;omega_r;duty_ref;sector;vf;omega_cmd;da;db;dc`

`vf` vale 1 enquanto a partida V/f está ativa. `da`, `db` e `dc` são os
duties de cada fase na convenção do firmware (fase centrada em 50%), para
comparação com o ensaio.

## Modelos

### Motor BLDC ([models/bldc.py](python/models/bldc.py))

Motor trifásico em estrela com neutro isolado e FCEM trapezoidal (ou
senoidal, pela flag `trapezoidal_back_emf_flag`). Para cada fase:

```
e_k      = Ke * omega_r * f_k(theta_e)
di_k/dt  = (v_k - R*i_k - e_k - vn) / (L - M)
Te       = Kt * sum(i_k * f_k)
J*domega_r/dt = Te - Tl - B*omega_r
```

`vn` é a tensão do neutro que mantém `ia + ib + ic = 0`. A integração é
por Euler explícito. `bldc_step_switched` também resolve o estado de cada
perna do inversor: chave superior, chave inferior, diodo conduzindo ou
perna aberta. Com isso, a roda livre no PWM e a corrente de comutação
aparecem naturalmente.

### Inversor ([lib/inverter.py](python/lib/inverter.py)) e SVPWM ([lib/svpwm.py](python/lib/svpwm.py))

- modelo médio (duty → tensão de fase) e chaveamento com portadora
  triangular;
- comutação six-step (120°) pela tabela `SIX_STEP_TABLE`;
- modelo perna a perna com diodos (`six_step_gates`,
  `inverter_phase_voltages`, `inverter_diode_blocking`);
- SVPWM por injeção de sequência zero (`svpwm_modulate`). Na simulação
  FOC, o vetor de tensão é limitado à região linear `|v| <= Vdc/sqrt(3)`.

### Controladores ([lib/pid_controller.py](python/lib/pid_controller.py))

- `PIDController`: PID com derivada sobre a medida (sem *derivative
  kick*) e anti-windup por saturação. Com `Kd = 0` é um PI.
- `NPIDController`: PID não linear, com ganhos que variam com `|e|` entre
  um mínimo e um máximo, por funções de forma crescentes ou decrescentes.

### Partida V/f ([lib/vf_ramp.py](python/lib/vf_ramp.py))

Alinhamento em dois passos (para não parar no ponto morto), seguido de uma
rampa de velocidade com amplitude `u = min(u_offset + u_per_rpm*rpm, u_max)`.
Não usa realimentação de posição. Termina quando a velocidade medida
atinge `rpm_end`.

### Motor DC ([models/dc.py](python/models/dc.py))

Modelo de armadura com uma malha elétrica e uma mecânica, integrado por
Euler explícito. `python3 -m models.dc` (de dentro de `python/`) executa
um autoteste em malha aberta e salva `dc_motor_autoteste.png`.

## Ferramentas auxiliares

Todos os comandos abaixo rodam de dentro de `python/`.

- **Ganhos dos PIs** ([lib/ganhos.py](python/lib/ganhos.py)): a partir de
  um arquivo de parâmetros, calcula os ganhos das malhas de corrente
  (banda em `Fsw/20`) e de velocidade (5 vezes mais lenta) e imprime as
  linhas prontas para colar no arquivo de configuração.

  ```bash
  python3 lib/ganhos.py ../motors/bldc/bldc_barros.txt
  ```

- **Exemplos** ([exemplos.py](python/exemplos.py)): seis exemplos de uso
  do inversor e do BLDC, do modelo médio ao six-step acionando o motor.

  ```bash
  python3 exemplos.py              # todos
  python3 exemplos.py 4 5          # só os exemplos 4 e 5
  python3 exemplos.py --salvar img # salva os gráficos em img/
  ```

- **Autoteste do inversor**: `python3 lib/inverter.py` plota o PWM
  senoidal e o six-step ideal.

- **Gráficos** ([tools/](python/tools/)): cada script lê o CSV de uma
  simulação e salva um PDF. A referência de RPM sai do número no nome do
  arquivo (`simulacao-1150.csv` → 1150 rpm). Use `-h` em cada um para ver
  as opções (`-i`/`-f` para recortar o tempo, `--fundo` para marcar a
  malha aberta e a fechada etc.).

  | Script | Conteúdo |
  |---|---|
  | `graf-simulacao-eabc-iabc-te-rpm.py` | FCEM, correntes, torque e RPM |
  | `graf-dabc-rpm.py` | RPM e duty de cada fase |
  | `graf-ffts-iabc.py` | FFT das correntes de fase |
  | `graf-te-idq-rpm.py` | RPM, `id`/`iq` e torque (simulação FOC) |
  | `graf-comparacao-entre-simu.py` | RPM e corrente de 2 a 8 simulações |
  | `graf-comparacao-simu-exp.py` | RPM e duties do ensaio (log do firmware) e da simulação |

  ```bash
  python3 tools/graf-dabc-rpm.py simulacao-1150.csv img/dabc-1150.pdf
  ```

- **Várias simulações de uma vez**
  ([rodar-simulacoes.sh](python/rodar-simulacoes.sh)): roda uma simulação
  por conjunto de ganhos (listas no início do script) e gera o gráfico de
  cada uma em `test/simulacoes/`.

  ```bash
  ./rodar-simulacoes.sh 900 1150 1700     # um rpm por simulação
  ```

- **Comparação com a bancada**
  ([comparar-ensaio.sh](python/comparar-ensaio.sh)): para cada par
  configurado no início do script (log do ensaio em `test/stm32/`,
  CSV da simulação e PDF de saída), roda `graf-comparacao-simu-exp.py`.

## Motores disponíveis

Arquivos em [motors/bldc/](motors/bldc/). A maioria cita, no cabeçalho, o
artigo de onde vieram os parâmetros.

| Arquivo | Origem | P | Vdc [V] | rpm |
|---|---|---|---|---|
| `a2212.txt` | motor A2212, com partida V/f | 7 | 11 | 1150 |
| `bldc_1.txt` | parâmetros padrão do simulador | 4 | 24 | 20 |
| `bldc_2.txt` | — | 7 | 36 | 955 |
| `bldc_abeykoon.txt` | Shanthar, Abeykoon e Maithripala (CDSR 2022) | 7 | 22 | 2000 |
| `bldc_ahmed.txt` | Majid et al. (IMPACT 2026) | 4 | 350 | 1000 |
| `bldc_barros.txt` | Barros e Maximo (SBR/WRE 2025) | 8 | 18 | 800 |
| `bldc_gael.txt` | mesmos parâmetros de `bldc_1.txt` | 4 | 24 | 20 |
| `bldc_hani.txt` | Prasetyo, Rohman e Santabudi (ICSITech 2017) | 4 | 24 | 500 |
| `bldc_kumar.txt` | Kumar, Gupta e Gupta | 4 | 220 | 900 |

[motors/dc/motor_teste.txt](motors/dc/motor_teste.txt) traz os parâmetros
de um motor DC, que hoje não tem simulação associada.

## Licença

[MIT](LICENSE).
