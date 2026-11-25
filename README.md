# Rob-tic-Introduction

Trabalho laboratorial de **Introdução à Robótica** (FEUP): localização e controlo de um robô de tração diferencial (Raspberry Pi Pico W + Pico4drive).

Este ficheiro descreve as alterações feitas ao firmware base, commit a commit.

---

## `8099e69` — Correção da distância entre rodas (`wheel_dist`)

**Ficheiro:** [`src/robot.cpp`](src/robot.cpp) — construtor `robot_t::robot_t()`

```diff
- wheel_dist = 0.05996;
+ wheel_dist = 0.12;
```

**Porquê:** o `wheel_dist` (`b` nas equações) é a distância entre os pontos de contacto das duas rodas com o chão. É usado em dois sítios:

- na **odometria** (`odometry()`), para calcular a velocidade angular do robô:
  `ω = (v1 − v2) / b`  →  `Δθ = (d1 − d2) / b`
- no **controlo cinemático** (`calcMotorsVoltage()`), para converter (v, ω) em velocidades de cada roda:
  `v1 = v + ω·b/2`,  `v2 = v − ω·b/2`

O valor anterior (≈ 6 cm) era cerca de metade da distância real entre rodas. Com ele, o robô estimava rodar o **dobro** do ângulo que realmente rodava, o que estragava a estimativa de θ e, por arrasto, de x e y. O novo valor (12 cm) foi confirmado medindo com régua e com um ensaio de rotação no sítio (u1 = 1, u2 = −1), comparando o ângulo real com o estimado.

---

## `1a71889` — Ponto 6: controlo PID da velocidade das rodas

**Ficheiro:** [`src/PID.cpp`](src/PID.cpp) — método `PID_t::calc()`

```diff
  if ((m > m_max && e > 0) || (m < m_min && e < 0)) {
    // undo integration
-   //Se -= e * ppars->dt;
+   Se -= e * ppars->dt;
  }
```

**O que faz:** liga o **anti-windup** do PID.

Quando o controlador pede uma tensão acima do limite do motor (±5.8 V), a saída satura. Sem anti-windup, o termo integral (`Se`) continua a acumular erro durante a saturação. Quando a velocidade finalmente chega à referência, o integral está "cheio" e provoca um **overshoot** grande. Com esta linha, se a saída estiver saturada e o erro estiver a empurrar ainda mais para a saturação, a integração desse ciclo é desfeita, e o integral deixa de crescer.

Durante o ponto 6 a linha esteve comentada, para observar o efeito (degrau de 0 → 0.45 m/s com overshoot), e depois foi descomentada, que é o estado final.

**Procedimento seguido:**
1. Estado 101, com Kf = Ki = Kd = 0, aumentando Kp até ao limite de estabilidade. Com só proporcional, o erro em regime permanente nunca chega a zero e diminui com Kp; as oscilações aumentam com Kp.
2. Kp fixado (≈ ¼ do máximo estável) e Ki aumentado progressivamente.

**Resultados:** degrau de velocidade linear de 0 → 0.1 m/s com Kp = 2 e Ki = 1, 2 e 3:

| Kp = 2, Ki = 1 | Kp = 2, Ki = 2 | Kp = 2, Ki = 3 |
|---|---|---|
| ![Kp=2 Ki=1](images/kp2-ki1.png) | ![Kp=2 Ki=2](images/kp2-ki2.png) | ![Kp=2 Ki=3](images/kp2-ki3.png) |
| ~3.5 s até aos 0.1 m/s | ~1.5 s | ~0.7 s |

Conclusões:
- Com o termo integral, o **erro em regime permanente é praticamente nulo**: a velocidade estabiliza nos 0.1 m/s em todos os casos.
- Aumentar o Ki torna a resposta **mais rápida**, sem overshoot visível nestes valores.

---

## `1b46181` — Ponto 8: seguir a pista

### 8 a) Seguidor de linha simples — estado 103

**Ficheiro:** [`src/control.cpp`](src/control.cpp) — `main_fsm_t::state_actions_rules()`, estado 103

```cpp
if (robot.IRLine.seing_line) {
  float w = 0;
  for (int i = 0; i < 5; i++) {
    w += robot.IRLine.IR_values[i] * robot.IR_W_gain[i];
  }
  robot.w_req = w;
}
```

A velocidade angular é uma **soma pesada das leituras dos 5 sensores IR**:

`ω = Σ IR_values[i] × IR_W_gain[i]`,  i = 0…4

- Em cima do preto o sensor lê alto (~800–900); em cima do branco lê baixo (~50–80).
- Os ganhos são **antissimétricos**, `[+g2, +g1, 0, −g1, −g2]`, por exemplo `0.002, 0.001, 0, −0.001, −0.002`. Linha à esquerda dá ω > 0 (vira à esquerda); linha à direita dá ω < 0; linha ao centro dá ω ≈ 0.
- As pontas têm um ganho maior porque aí o desvio é maior.
- A velocidade linear `v_req` não é alterada aqui: é definida no ComRobot com "Set V,W".
- Se a linha se perder durante menos de `no_line_interval` (0.5 s), mantém v e ω; depois disso, para.

### 8 b) Seguidor de pista pela posição da linha — estado 114 (`as_follow_track`)

**Ficheiro:** [`src/actions.cpp`](src/actions.cpp) — `action_t::follow_track()`

```cpp
if (robot.IRLine.found_center) {
  robot.v_req = v_nom;
  robot.w_req = ktrack * robot.IRLine.pos_center;
} else {
  robot.v_req = 0;
  robot.w_req = w0 * sign(robot.w_req);
}
```

Em vez de usar as leituras em bruto, usa a **posição da linha em mm** (`pos_center`), calculada em `IRLine_t::calcIRLineCenter()` como uma média pesada (centro de massa) das posições dos sensores:

`pos_center = Σ (IR[i] − WaterLevel) · (i − 2) · sensor_dist  /  Σ (IR[i] − WaterLevel)`

- **Linha detetada:** o robô anda a `v_nom` e roda proporcionalmente ao desvio, com `ω = ktrack · pos_center`. O `ktrack` é **negativo** porque uma linha do lado do sensor 0 dá `pos_center` negativo, e para a corrigir é preciso ω positivo.
- **Linha perdida:** o robô para (`v = 0`) e roda no sítio a `w0`. Roda para o lado para onde estava a virar, porque `w_req` ainda guarda o valor do ciclo anterior, e esse é provavelmente o lado para onde a linha fugiu.

**Parâmetros do sensor:**

| Variável | Significado | Valor |
|---|---|---|
| `IR_WaterLevel` | Nível de fundo (leitura em cima do branco). É subtraído a cada sensor para o branco valer 0 e não pesar na média. | 50 |
| `sensor_dist` | Distância entre sensores adjacentes, em mm. Converte o índice do sensor numa posição física (−32, −16, 0, 16, 32 mm). | 16 mm |
| `IR_tresh` | Limiar acima do qual se considera que a linha está a ser vista (`found_center`). Tem de ficar entre o total em cima do branco e o total em cima do preto. | 400 |

Exemplo de cálculo, com as leituras `65, 881, 830, 75, 64` e WaterLevel = 50:
valores corrigidos `15, 831, 780, 25, 14`, total 1665 →
`pos_center = (15·(−32) + 831·(−16) + 0 + 25·16 + 14·32) / 1665 = −12928 / 1665 ≈ −7.76 mm`

**Parâmetros de controlo (ComRobot):** `v_nom` (célula 17,8), `ktrack` (célula 18,8) e `w0` (célula 19,8).

Estado do ComRobot durante o teste no estado 114 (Vnom = 0.1, Ktrack = −0.1, w0 = 3, linha centrada, `Line pos` ≈ 0.23 mm):

![ComRobot no estado 114](images/image.png)

---

## `eb77744` + `6935431` — Ponto 9: correção da pose usando a pista

- `eb77744`: versão inicial, com os 3 segmentos da pista do guião (baixo, direita e esquerda).
- `6935431`: adaptação à **nossa pista**, que tem também um troço reto horizontal em cima. Foi acrescentado esse segmento (índice 2), e o lado esquerdo passou para o índice 3.

**Ficheiros:** [`src/actions.cpp`](src/actions.cpp) (`fill_track_segment_list()` e `track_localization()`) e [`src/control.cpp`](src/control.cpp) (estado 114)

**Problema:** a odometria integra pequenos erros a cada ciclo (escorregamento das rodas, erro no `wheel_radius` e no `wheel_dist`), por isso ao fim de algumas voltas a pose estimada afasta-se da real.

**Ideia:** quando o robô segue um troço reto da pista, sabe-se o seu **ângulo** e **uma das coordenadas**. Esta informação é usada para corrigir a estimativa.

### Segmentos registados

```cpp
// index 0: bottom, going right, theta = 0
Seg.set_points(-0.16, -0.15,   0.16, -0.15);
// index 1: right side, going up, theta = +90º
Seg.set_points( 0.235, -0.075,  0.235,  0.10);
// index 2: top, going left, theta = 180º
Seg.set_points( 0.16,  0.15,  -0.16,  0.15);
// index 3: left side, going down, theta = -90º
Seg.set_points(-0.235,  0.10,  -0.235, -0.075);
```

| Índice | Segmento | Sentido | Ângulo | Coordenada conhecida |
|---|---|---|---|---|
| 0 | Em baixo | → | 0° | y = −0.15 |
| 1 | Lado direito | ↑ | +90° | x = 0.235 |
| 2 | Em cima | ← | 180° | y = 0.15 |
| 3 | Lado esquerdo | ↓ | −90° | x = −0.235 |

O ângulo de cada segmento é calculado em `segment_t::refresh()` com `atan2(Pf.y − Pi.y, Pf.x − Pi.x)`, por isso a **ordem dos pontos define o sentido**. O robô percorre a pista no sentido anti-horário, começando em P0 = (0, −0.15) com θ = 0: em baixo anda para a direita, sobe pela direita, em cima anda para a esquerda e desce pela esquerda.

Só a coordenada **perpendicular** a cada segmento entra na correção. Os outros valores (o x nos troços horizontais, o y nos verticais) só servem para definir a direção do segmento.

### Deteção de movimento estável

Em cada ciclo, `action_t::update_mean_abs_w()` guarda ω numa lista circular com as últimas **16 amostras** (16 × 40 ms = 0.64 s) e calcula a média dos valores absolutos:

`ma_w(k) = (1/n) · Σ |ω(i)|`

A correção só é aplicada quando se verificam três condições:
1. `mean_abs_w < 0.5 rad/s`: o robô está a andar a direito;
2. `mean_abs_w < prev_mean_abs_w`: o movimento está a estabilizar, e não a entrar numa curva;
3. `|θ_estimado − ângulo_do_segmento| < 20°`: identifica em que segmento o robô está.

Os 4 segmentos estão separados por 90°, muito mais do que a tolerância de 20°, por isso cada orientação corresponde a um único segmento. O ângulo de 180° funciona dos dois lados da descontinuidade ±π, porque `dif_angle()` normaliza a diferença: um θ estimado de −179° também é reconhecido como o troço de cima.

### Correção aplicada

```cpp
robot.thetae = seg.angle;               // angle of the segment
if (robot.align_index == 0) {           // Bottom: y is known
  robot.ye = seg.Pi.y;
} else if (robot.align_index == 1) {    // Right side: x is known
  robot.xe = seg.Pi.x;
} else if (robot.align_index == 2) {    // Top: y is known
  robot.ye = seg.Pi.y;
} else if (robot.align_index == 3) {    // Left side: x is known
  robot.xe = seg.Pi.x;
}
```

- O **ângulo** é forçado ao do segmento.
- Só é corrigida a coordenada **perpendicular** ao segmento: o y nos troços horizontais e o x nos verticais. A coordenada ao longo do segmento não é conhecida, por isso mantém-se a da odometria.
- Na primeira versão havia um erro no troço de cima, `robot.xe = seg.Pi.y`, que punha o y no x. Foi corrigido para `robot.ye = seg.Pi.y`.
- Quando a correção é aplicada, o **LED acende**. No estado 114 o piscar normal está desligado (`LED_fsm.state = 4`), por isso o LED indica só a localização.

No estado 114 (`as_follow_track`), a chamada `track_localization(robot, w_list);` foi descomentada.

### Teste

1. Colocar o robô em P0 = (0, −0.15) com θ = 0 e introduzir esta pose no ComRobot ("Set xyθ").
2. Estado 114 e 3 voltas à pista.
3. Comparar a pose estimada (células 13–15, coluna 7) e o desenho no separador UserChart, com e sem a correção.
