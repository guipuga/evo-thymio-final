![Capa do Relatório Evo-Thymio — Universidade Lusófona](./relatorio_figuras/capa_evo_thymio.jpg)

# Relatório Técnico — Sistema Autónomo de Perceção e Fusão Sensorial (M2 + M3) no Robot Thymio II

> **Instituição:** Universidade Lusófona  
> **Realizado por:** Guilherme Puga (`a22607662`) e Miguel Gouveia (`a22603257`)  
> **Docente:** Professor João Carvalho  
> **Projeto:** `Evo-Thymio` (`c:\evo_thymio`) — Modo `FUSION` (M2 + M3)  
> **Run Final de Validação:** `m2_m3_runs/run_fusion_1797199960.json` — **2/2 objetos identificados (`CONFIRMED`) em 104,5 s**, 0 revisitas, 0 falsos positivos.

---

## 1. Resumo Executivo

Este relatório documenta o desenho, implementação, calibração experimental e validação completa de um sistema de robótica móvel baseado no robot educacional **Thymio II**, concebido para explorar autonomamente uma arena delimitada, localizar dois objetos sem conhecimento prévio da sua posição, forma ou cor, e distinguir o objeto-alvo (**cilindro/círculo laranja**) de um objeto distrator (**caixa/quadrado amarelo**).

O sistema combina dois módulos percetuais complementares sob uma restrição rigorosa de independência sensorial:

- **Módulo M2 (Geometria por IR — 100% autónomo no Thymio):** determina a posição relativa dos objetos, gere a memória de objetos visitados e classifica a respetiva forma geométrica recorrendo **exclusivamente** aos sensores de proximidade infravermelhos (`prox.horizontal`) e aos encoders internos das rodas (`motor.left.speed`, `motor.right.speed`).
- **Módulo M3 (Visão de Cor — câmara overhead com FOV frontal simulado):** identifica a cor predominante dos objetos no espaço HSV, restringindo a observação a um polígono de campo de visão (*Field of View*) projetado imediatamente à frente do nariz do Thymio. A câmara superior assegura ainda a calibração métrica da arena por ArUco, a parede virtual de segurança (*geofence*) e o registo de *ground truth* para visualização e avaliação.

Ao longo de **22 ensaios experimentais registados** (`m2_m3_runs/`), o sistema evoluiu de uma versão inicial limitada a ~2,2 FPS com classificações sistematicamente ambíguas para uma arquitetura madura a **7,2 FPS** que combina **órbitas estacionárias a intensidade IR constante (Iso-IR)** com **análise de curvatura local nos 3 sensores frontais**. Na run final de validação (`m2_m3_runs/run_fusion_1797199960.json`), o Thymio percorreu $6{,}39\text{ m}$ em $104{,}5\text{ s}$, identificou o `OBJ#1` como **`quadrado (CONFIRMED)` + `yellow`** (`flat_face_frames = 24/95`, $\text{RMS} = 9{,}35\text{ mm}$), ignorou-o de seguida, localizou o `OBJ#2` e confirmou **`circulo (CONFIRMED)` + `orange`** (`flat_face_frames = 0/58`, $\text{RMS} = 3{,}74\text{ mm}$), concluindo a missão com LEDs verdes, dança de celebração e reprodução de *Jingle Bells* (`p0.wav`) a partir do microSD. Em validação cruzada sobre as últimas 7 runs reais (12 inspeções completas, incluindo a run final), o classificador atingiu **12/12 decisões corretas**.

---

## 2. Enquadramento, Objetivos e Requisitos

### 2.1 Objetivos da Missão
1. **Exploração autónoma e segura** de uma arena quadrada de $1{,}0\text{ m} \times 1{,}0\text{ m}$ sem colidir com objetos nem sair dos limites virtuais.
2. **Descoberta e memória de múltiplos objetos** (`EXPECTED_OBJECTS = 2`) sem fornecer ao robot as suas coordenadas, formas nem cores iniciais.
3. **Classificação geométrica independente (M2):** distinguir superfícies cilíndricas (`circulo`) de superfícies prismáticas/planas (`quadrado`) usando apenas os sensores IR e a odometria das rodas do Thymio.
4. **Classificação cromática localizada (M3):** detetar a cor do objeto que se encontra dentro do campo de visão frontal do robot (`orange`, `yellow`, `green`, `blue`).
5. **Fusão M2 + M3 e feedback multimodal:** fundir a decisão geométrica com a votação de cor; após identificar ambos os objetos distintos, celebrar com LEDs verdes, rotação de vitória, áudio gravado no cartão microSD (`p0.wav`) e encerrar automaticamente a missão gravando toda a telemetria em JSON.
6. **Observabilidade em tempo real:** apresentar lado a lado o vídeo anotado da câmara e um **mapa virtual 2D em pontos** construído a partir das leituras IR do Thymio.

### 2.2 Separação Estrita de Responsabilidades (Integridade Científica)

Uma premissa fundamental do projeto foi **nunca usar a pose da câmara overhead para ajudar a classificação de forma (M2) nem para localizar objetos na memória do Thymio**.

| Funcionalidade | Fonte de Dados Utilizada | Usa Câmara Overhead? |
|---|---|---|
| Classificação de forma (`circulo` vs `quadrado`) | `prox.horizontal[0..4]` + encoders das rodas (`local_pose`) | **Não (100% Thymio)** |
| Posição estimada e memória de objetos (`known_objects`) | Odometria contínua interna (`odom_pose`) + IR | **Não (100% Thymio)** |
| Deteção de cor no campo de visão frontal (M3) | Segmentação HSV + polígono FOV projetado via $H^{-1}$ | Sim (M3) |
| Parede virtual de segurança (`BORDER_TURN`, `SAFETY_NO_POSE`) | Homografia ArUco (`ID 1..4` + `ID 0`) | Sim (Segurança) |
| Cobertura por quadrantes e visualização (`MAPA IR`) | Pose de *ground truth* da câmara + leituras IR | Sim (Navegação/UI) |

---

## 3. Montagem Experimental, Hardware e Arquitetura de Software

### 3.1 Hardware e Ambiente Físico
- **Robot:** Thymio II ligado ao PC via Thymio Device Manager (`tdmclient`, protocolo assíncrono):
  - **Raio do corpo:** $R_{\text{robot}} = 0{,}054\text{ m}$;
  - **5 sensores IR frontais** (`prox.horizontal[0..4]`) dispostos aos ângulos $[+0{,}70,\; +0{,}35,\; 0{,}0,\; -0{,}35,\; -0{,}70]\text{ rad}$ ($\approx +40^\circ,\; +20^\circ,\; 0^\circ,\; -20^\circ,\; -40^\circ$), com alcance efetivo útil entre $\sim 2\text{ cm}$ (`raw ≈ 4500`) e $\sim 14\text{ cm}$ (`raw ≈ 0`);
  - **Motores diferenciais** com leitura direta dos encoders (`motor.left.speed`, `motor.right.speed`), limitados por software a $[-260, +260]$;
  - **Cartão microSD** inserido no Thymio com o ficheiro `p0.wav` na raiz (áudio *Jingle Bells* convertido para o formato nativo do firmware).
- **Sistema de Visão Overhead:** smartphone a transmitir stream MJPEG sobre Wi-Fi (`http://192.168.1.92:8080/video`), **segurado manualmente** acima da arena (introduzindo ligeira trepidação e perspetiva oblíqua que tiveram de ser tratadas por software).
- **Arena:** área de $1{,}0\text{ m} \times 1{,}0\text{ m}$ sobre pavimento de madeira clara, delimitada por 4 marcadores ArUco `DICT_4X4_50` nos cantos (`ID 1` = topo-esquerdo, `ID 2` = topo-direito, `ID 3` = fundo-direito, `ID 4` = fundo-esquerdo) e marcador `ID 0` colado no topo do Thymio.
- **Objetos Testados:**
  - **Alvo (`circulo + orange`):** copo cilíndrico branco de diâmetro $\varnothing \approx 7\text{ cm}$ e altura $\approx 10\text{ cm}$, com abertura superior interior em tom laranja/salmão claro.
  - **Distrator (`quadrado + yellow`):** inicialmente um cubo amarelo de $5 \times 5\text{ cm}$; posteriormente substituído por uma **caixa amarela de $\approx 12 \times 12\text{ cm}$** após análise física das limitações dos sensores IR (ver Secção 6.3).

### 3.2 Estrutura Modular do Código

| Ficheiro | Dimensão | Responsabilidade Principal |
|---|---|---|
| `run_m2_m3.py` | ~42 KB | Orquestrador assíncrono (`ThymioM2M3Mission` + `main`): ligação TDM, máquina de estados, odometria interna, memória de objetos, fusão M2+M3, som microSD e gravação de logs JSON |
| `m2_geometry.py` | ~13 KB | Algoritmos geométricos de M2: ajuste circular de Kasa, classificador por órbita Iso-IR + harmónico de 4 cantos + assinatura de face plana larga (`classify_constant_ir_views`) |
| `m3_color_detector.py` | ~6 KB | Segmentação HSV calibrada (`OverheadColorDetector`), máscara do corpo do robot, projeção do polígono FOV frontal e seleção do objeto mais próximo |
| `arena_tracker.py` | ~8 KB | Captura sem lag em thread dedicada (`LatestFrameStream`), deteção ArUco com CLAHE + sub-pixel e homografia estabilizada (`ArenaTracker`) |
| `virtual_ir_map.py` | ~13 KB | Painel radar 2D em tempo real (`VirtualIRMap`): acumulação de pontos IR, rasto do robot, raios IR instantâneos e etiquetas de classificação por objeto |

---

## 4. Arquitetura Global do Sistema

```mermaid
flowchart LR
    subgraph THYMIO["Hardware Thymio II (Autonomo)"]
        IR["5 Sensores IR Frontais (prox.horizontal)"]
        ENC["Encoders Motores (left/right.speed)"]
        ACT["Motores, LEDs RGB e Som microSD (p0.wav)"]
    end

    subgraph CAM["Visao Overhead (IP Webcam)"]
        STR["LatestFrameStream (Thread + Resize 800px)"]
        ARU["ArenaTracker (ArUco IDs 1..4 + ID 0, Homografia H)"]
        M3["OverheadColorDetector (HSV + Poligono FOV)"]
    end

    subgraph CORE["Nucleo de Controlo e Fusao (run_m2_m3.py)"]
        ODOM["Odometria Interna (odom_pose + local_pose)"]
        M2["Classificador M2 (m2_geometry.py)"]
        MEM["Memoria Autonoma (known_objects)"]
        FSM["Maquina de Estados e Fusao M2+M3"]
    end

    subgraph UI["Observabilidade e Registo"]
        MAP["VirtualIRMap (Radar IR Lado-a-Lado)"]
        LOG["Telemetria JSON (m2_m3_runs/)"]
    end

    IR --> ODOM
    ENC --> ODOM
    IR --> M2
    ODOM --> M2
    ODOM --> MEM
    M2 --> FSM
    MEM --> FSM
    STR --> ARU
    STR --> M3
    ARU --> M3
    ARU -->|"Seguranca (Geofence / NO_POSE)"| FSM
    M3 -->|"Cor no FOV (M3)"| FSM
    FSM --> ACT
    ARU --> MAP
    IR --> MAP
    FSM --> MAP
    FSM --> LOG
```

---

## 5. Funcionamento Detalhado de Cada Módulo

### 5.1 Rastreio da Arena e Estabilização da Câmara (`arena_tracker.py`)

1. **Eliminação de latência (`LatestFrameStream`):** a leitura de streams MJPEG em OpenCV acumula frames antigos no buffer interno do FFmpeg, provocando atrasos de vários segundos. Foi criada uma *thread* produtora em segundo plano que descarta continuamente frames obsoletos e entrega ao ciclo principal apenas o frame mais recente.
2. **Redimensionamento automático para 800 px:** logo após `cap.read()` em `run_m2_m3.py`, qualquer imagem com largura superior a `800 px` (ex.: Full HD `1920×1080`) é reduzida mantendo a proporção. Isto triplicou a taxa de execução de ~2,2 FPS para **7,2 FPS** estáveis.
3. **Deteção robusta de ArUcos:** aplica equalização de contraste local (**CLAHE**, `clipLimit=2.0`, grelha $8\times 8$) seguida de `CORNER_REFINE_SUBPIX` com tolerância de erro elevada (`errorCorrectionRate = 0.8`).
4. **Estabilização da homografia para câmara na mão:** a matriz de homografia $H$ projeta coordenadas de píxel $(u, v)$ para metros $(x_m, y_m)$ na arena $[0, 1] \times [0, 1]\text{ m}$. Para evitar saltos bruscos quando o utilizador mexe ligeiramente a mão:
   - Se o deslocamento máximo dos 4 cantos for $\le 12\text{ px}$, aplica-se uma média móvel exponencial suave:
     $$P_{\text{suave}} = 0{,}90\, P_{\text{ant}} + 0{,}10\, P_{\text{novo}}$$
   - Se um glitch momentâneo deslocar os cantos $> 12\text{ px}$, o sistema ignora 1–2 frames espúrios e só aceita o reposicionamento após **3 frames consecutivos** consistentes (`_corner_jump_count >= 3`).

---

### 5.2 Perceção Autónoma de Forma M2 — Órbita Iso-IR e Curvatura Local (`m2_geometry.py`)

#### A) Modelo Cinemático e Calibração Empírica da Odometria
A pose interna do Thymio é integrada continuamente em `_integrate_pose` usando exclusivamente os encoders `sp_l` e `sp_r`:

$$v = \frac{sp_l + sp_r}{2} \cdot v_k, \qquad \omega = (sp_r - sp_l) \cdot \omega_k$$

$$x_{t+1} = x_t + v\cos(\theta_t)\,\Delta t, \qquad y_{t+1} = y_t + v\sin(\theta_t)\,\Delta t, \qquad \theta_{t+1} = \operatorname{atan2}\!\big(\sin(\theta_t + \omega\Delta t),\,\cos(\theta_t + \omega\Delta t)\big)$$

As constantes $v_k = 0{,}00029\text{ m/(s}\cdot\text{unid.)}$ e $\omega_k = 0{,}00283\text{ rad/(s}\cdot\text{unid.)}$ foram calibradas diretamente por regressão sobre mais de 1.500 frames reais comparando os encoders do Thymio com o *ground truth* da câmara sobre o piso de madeira real da arena.

#### B) Estratégia de Inspeção por Órbita a Intensidade IR Constante (Iso-IR)
Durante o estado `INSPECT_SCAN`, o robot executa **7 vistas estacionárias** distribuídas em arco à volta do objeto através de 5 sub-fases:

1. **`CENTER`:** centra o nariz (`ir[2]`) no objeto equilibrando os sensores laterais (`ir[0]+ir[1]` vs `ir[3]+ir[4]`) e ajusta a distância radial até estabilizar a leitura central numa faixa constante ($2100 \le \text{ir}[2] \le 2650$, correspondente a $\sim 5\text{–}7\text{ cm}$ da superfície).
2. **`SAMPLE`:** pára completamente durante $0{,}15\text{ s}$ (`cmd = (0, 0)`) para recolher uma amostra estacionária limpa $(x_i, y_i, \theta_i, \text{ir}_{2,i})$ na odometria local `local_pose`.
3. **`STEP_OUT`:** roda no sítio para a direita (`155, -155` durante $1{,}20\text{ s}$, $\approx 75^\circ$) para ganhar folga angular e contornar paredes planas largas de 12 cm sem lhes tocar.
4. **`STEP_ARC`:** descreve um arco compacto para a esquerda (`115, 220` durante $1{,}55\text{ s}$, parando mais cedo se `max(ir[:4]) > 2200` após $0{,}45\text{ s}$), avançando $\approx 22^\circ\text{–}28^\circ$ ao longo do perímetro do objeto.
5. **`STEP_LOCK`:** roda à esquerda (`-150, 150`) até o sensor central `ir[2] >= 1000` voltar a apontar para o objeto, regressando a `CENTER` até completar **7 vistas**.

**Vantagem física crucial:** como todas as 7 vistas são medidas à mesma intensidade refletida $\overline{\text{IR}}_2$, o método torna-se **invariante à refletividade (albedo) da cor do objeto e à não-linearidade da curva IR**.

#### C) Formulação Matemática do Classificador `classify_constant_ir_views`
Dadas as $N$ vistas estacionárias $\{(x_i, y_i, \theta_i, \text{ir}_{2,i})\}_{i=1}^{N}$:

1. **Compensação linear fina de intensidade:** projeta cada pose para a curva exata de intensidade média $\overline{\text{IR}}_2$:
   $$\mathbf{p}_i = (x_i, y_i) + (\overline{\text{IR}}_2 - \text{ir}_{2,i}) \cdot 0{,}000022 \cdot (\cos\theta_i,\; \sin\theta_i)$$
2. **Ajuste circular de Kasa (mínimos quadrados):** resolve o sistema linear $[2x_i,\; 2y_i,\; 1]\,[c_x, c_y, c]^T = x_i^2 + y_i^2$, obtendo o centro $(c_x, c_y)$, o raio orbital $R_{\text{rob}} = \sqrt{c_x^2 + c_y^2 + c}$, o ângulo polar $\phi_i = \operatorname{atan2}(y_i - c_y, x_i - c_x)$, o raio individual $r_i = \|\mathbf{p}_i - (c_x, c_y)\|$ e o arco efetivo percorrido $\Delta\phi$ (`arc_deg`).
3. **Erro radial circular puro vs Harmónico de 4 cantos (simetria quadrada):**
   - **Modelo Círculo:** raio constante $r(\phi) = \bar{r}$, com resíduo:
     $$\text{RMS}_{\text{circle}} = \sqrt{\frac{1}{N}\sum_{i=1}^{N}(r_i - \bar{r})^2}$$
   - **Modelo Quadrado:** ajusta o harmónico de simetria $C_4$ correspondente aos 4 cantos de um quadrado ($r(\phi) = a_0 + a_1\cos(4\phi) + a_2\sin(4\phi)$), obtendo a amplitude dos cantos $A_4 = \sqrt{a_1^2 + a_2^2}$, o resíduo $\text{RMS}_{\text{square}}$ e o ganho de explicação de variância:
     $$R_4^2 = \max\!\left(0,\; 1 - \left(\frac{\text{RMS}_{\text{square}}}{\text{RMS}_{\text{circle}}}\right)^2\right)$$
4. **Assinatura Física de Curvatura Local nos 3 Sensores Frontais (`flat_face_frames`):**
   - Durante todos os frames centrados em `CENTER` e `SAMPLE` em que $\text{ir}[2] \ge 1800$ (`centered_frames`), conta-se quantas vezes os dois sensores adjacentes a $\pm 20^\circ$ disparam em simultâneo:
     $$\text{ir}[1] \ge 750 \;\land\; \text{ir}[2] \ge 1800 \;\land\; \text{ir}[3] \ge 750$$
   - A $6\text{ cm}$ de distância, os feixes de `ir[1]` e `ir[3]` afastam-se cerca de $8{,}2\text{ cm}$ entre si: num **cilindro de $\varnothing 7\text{ cm}$** a superfície curva escapa-se lateralmente e este evento ocorre **0 vezes em 636 frames reais**; numa **face plana de $\approx 12\text{ cm}$** todos os três sensores recebem reflexão forte em simultâneo (**24–27 frames por inspeção**).

#### D) Tabela de Regras de Decisão (M2)

| Prioridade | Condição Física | Classificação | Estado (`CONFIRMED` / `HYPOTHESIS`) | Código de Razão |
|---|---|---|---|---|
| **1** | `flat_face_frames >= 4`, `arc_deg >= 55°`, $R_{\text{rob}} \le 0{,}30\text{ m}$ | **`quadrado`** | `CONFIRMED` se `flat >= 8` ou $\text{RMS}_c \ge 5{,}0\text{ mm}$ | `WIDE_FLAT_FACE_IR3` |
| **Guarda** | `arc_deg < 78°` ou $R_{\text{rob}} > 0{,}27\text{ m}$ ou $N < 5$ | `desconhecido` | `UNOBSERVABLE` | `INSUFFICIENT_ARC` |
| **2** | `arc_deg >= 90°`, $\text{RMS}_c \ge 5{,}2\text{ mm}$, $A_4 \ge 5{,}0\text{ mm}$, $R_4^2 \ge 0{,}50$ | **`quadrado`** | `CONFIRMED` se $A_4 \ge 5{,}5\text{ mm}$, $R_4^2 \ge 0{,}55$, `arc >= 120°` | `FOUR_CORNER_HARMONIC` |
| **3** | `flat_face_frames <= 1`, $\text{RMS}_c \le 4{,}9\text{ mm}$ | **`circulo`** | `CONFIRMED` se `arc >= 84°` e $\text{RMS}_c \le 4{,}2\text{ mm}$ | `SMOOTH_CURVED_ORBIT` |
| **Fallback** | Restantes perfis mistos/ruidosos | `desconhecido` | `AMBIGUOUS` | `AMBIGUOUS_RADIAL_PROFILE` |

---

### 5.3 Perceção de Cor M3 e FOV Frontal Simulado (`m3_color_detector.py`)

1. **Pré-processamento e Máscara do Robot:** cada frame sofre um desfoque gaussiano $5\times 5$ e conversão `BGR → HSV`. Para impedir que os LEDs coloridos do Thymio gerem falsos positivos, mascara-se um círculo centrado no ArUco `ID 0` com raio $r_{\text{mask}} = \max(18,\; 1{,}15 \cdot L_{\text{marker}})\text{ px}$.
2. **Intervalos HSV Calibrados:**
   - `orange` (`O`): $H \in [0, 13],\; S \in [88, 255],\; V \in [95, 255]$ — calibrado diretamente nos píxeis reais do copo para se separar do pavimento de madeira ($H \in [15, 18],\; S \in [48, 76]$), usando kernel morfológico compacto $3\times 3$ e área mínima de $60\text{ px}$;
   - `yellow` (`Y`): $H \in [21, 42],\; S \in [95, 255],\; V \in [80, 255]$, kernel $5\times 5$, área mínima $120\text{ px}$;
   - `green` (`G`) e `blue` (`B`): suportados com a mesma pipeline para extensibilidade.
3. **Campo de Visão Frontal Projetado:** define-se um trapézio no referencial da arena à frente do robot ($[+0{,}02,\; +0{,}28]\text{ m}$ longitudinalmente e $[\pm 0{,}12,\; \pm 0{,}14]\text{ m}$ lateralmente), projetado para píxeis via $H^{-1}$. Um contorno é aceite no FOV se `pointPolygonTest >= -10 px` (margem de 10 px que compensa a paralaxe 3D de objetos altos sob câmara oblíqua). Havendo mais de uma deteção no FOV, escolhe-se a **mais próxima do centro do FOV**.
4. **Votação limpa:** os votos de cor só são acumulados durante `CENTER` e `SAMPLE` e decididos por voto maioritário no final da inspeção.

---

### 5.4 Fusão Sensorial, Memória Espacial Autónoma e Máquina de Estados (`run_m2_m3.py`)

```mermaid
stateDiagram-v2
    [*] --> EXPLORE
    EXPLORE --> BORDER_TURN : "Fora da geofence (2 frames seguidos)"
    BORDER_TURN --> EXPLORE : "Alinhado com quadrante menos visitado e 6 cm dentro"
    EXPLORE --> SKIP : "Obstaculo ja resolvido na memoria (SKIP_KNOWN)"
    EXPLORE --> INSPECT_SCAN : "max(IR) >= 1550 e objeto novo ou incerto"

    state INSPECT_SCAN {
        [*] --> CENTER
        CENTER --> SAMPLE : "ir[2] estavel (~2350) e centrado"
        SAMPLE --> STEP_OUT : "Vistas < 7"
        STEP_OUT --> STEP_ARC : "1.20 s (~75 deg a direita)"
        STEP_ARC --> STEP_LOCK : "1.55 s ou max(ir[:4]) > 2200"
        STEP_LOCK --> CENTER : "ir[2] >= 1000"
        SAMPLE --> [*] : "7 vistas concluidas"
    }

    INSPECT_SCAN --> SKIP : "Aborto 1.a vista (ja conhecido) ou ainda faltam objetos"
    SKIP --> EXPLORE : "Recuo 0.7 s + rotacao 1.3 s"
    INSPECT_SCAN --> CELEBRATE : "2/2 objetos distintos classificados"
    CELEBRATE --> [*] : "LEDs verdes + p0.wav + danca + log JSON"
```

Destaques de engenharia no controlador:
- **Cobertura ativa por quadrantes (`quadrant_visits`):** sempre que o robot atinge a parede virtual (`BORDER_MARGIN_M = 0.11 m`), `BORDER_TURN` aponta automaticamente para o **quadrante menos visitado** com pequeno desvio aleatório ($\pm 7\text{ cm}$).
- **Memória espacial 100% autónoma (`known_objects`):** cada objeto inspecionado é guardado com o centroide estimado na odometria contínua `odom_pose`. Antes de iniciar nova inspeção (e novamente após a 1.ª vista centrada), se o obstáculo coincidir com um objeto já resolvido ($\le 0{,}18\text{ m}$ ou $\le 0{,}35\text{ m}$ com a mesma cor), executa `SKIP_KNOWN` imediatamente.
- **Proteção contra corte a meio do scan:** o ciclo principal nunca termina enquanto `mission.state == "INSPECT_SCAN"` (45 s de margem extra sobre `DURATION_S = 150 s`), e `INSPECT_SCAN` recebe $5\text{ cm}$ de folga adicional na parede virtual (`fence_extra = -0.05`).
- **Segurança `SAFETY_NO_POSE`:** se o ArUco `ID 0` desaparecer por mais de $0{,}8\text{ s}$, os motores páram imediatamente.
- **Critério de conclusão:** o robot só celebra quando os **2 objetos distintos** estão classificados (`shape != "desconhecido"`), acionando LEDs verdes, `call sound.play(0)` (`p0.wav`), dança de celebração e encerramento automático com registo JSON.

---

### 5.5 Mapa Virtual IR em Tempo Real (`virtual_ir_map.py`)

Ao lado do vídeo da câmara, a janela OpenCV apresenta um painel escuro estilo radar (`np.hstack([vis, map_panel])`):
- **Projeção correta no referencial da imagem:** como o eixo $+Y$ da câmara aponta para baixo, os sensores IR projetam-se com $\alpha_{\text{mundo}} = \theta - \alpha_{\text{sensor}}$.
- **Elementos visuais:** grelha de $20\text{ cm}$, retângulo vermelho da *geofence*, rasto do robot, pontos IR acumulados em azul-ciano (células de $6\text{ mm}$), pontos da inspeção ativa em verde-lima (restritos a `CENTER`/`SAMPLE`), raios IR em tempo real e etiquetas `#1` / `#2` sobre cada objeto.
- **Filtro anti-fantasmas:** rejeita saltos impossíveis de pose $> 0{,}14\text{ m}$ em $< 0{,}6\text{ s}$, com limpeza manual na tecla `C`.

---

### 5.6 Reprodução de Áudio a partir do Cartão MicroSD (`p0.wav`)

O firmware do Thymio II exige para `call sound.play(0)`:
- Nome obrigatório na raiz do microSD: **`p0.wav`**;
- Formato estrito: **RIFF WAVE**, **8000 Hz**, **Mono**, **PCM 8-bit sem sinal (`unsigned 8-bit`)**;
- Cabeçalho de **exatamente 44 bytes**, sem chunks extra (`LIST`, `INFO`, `JUNK`).

O ficheiro `jinglebellswav.wav` original (44,1 kHz, 16-bit estéreo) foi convertido via script Python (`wav.py`) para `p0.wav` cumprindo estas especificações e validado no robot.

---

## 6. Evolução Experimental: Complicações Reais e Soluções de Engenharia

Foram conduzidas e gravadas **22 runs experimentais completas** em `m2_m3_runs/`. Resumo das **8 complicações reais** encontradas e das respetivas soluções:

1. **Stream Full HD e loop preso a 2,2 FPS:** `LatestFrameStream` em thread dedicada + redimensionamento automático para `800 px` subiram o sistema para **6,5–8,5 FPS**.
2. **Falha do `WIGGLE` e da nuvem de pontos IR:** atrito estático a `±55`, feixe IR largo ($\pm 20^\circ$), inversão de sinal angular no referencial da câmara e ramo espúrio `triangulo` geravam falsos quadrados/triângulos. **Solução:** abandono do `WIGGLE` e criação da órbita estacionária Iso-IR com odometria calibrada ($v_k = 0{,}00029$, $\omega_k = 0{,}00283$).
3. **Cubo inicial demasiado pequeno ($5 \times 5\text{ cm}$):** diferença canto-face de apenas $1{,}04\text{ cm}$ e largura inferior ao espaçamento de $8{,}2\text{ cm}$ entre `ir[1]` e `ir[3]` a 6 cm (`flat_face_frames = 0/66`, igual ao copo). **Solução:** substituição por caixa amarela de $\approx 12 \times 12\text{ cm}$ + contagem contínua de `flat_face_frames` (`24–27` frames na caixa vs `0/636` no copo) + `R_rob <= 0,27 m` + `STEP_OUT = 1,20 s`.
4. **Copo branco com topo laranja claro invisível à câmara (`COR = None`):** a abertura laranja ($\sim 125\text{ px}$, $H \in [4,13]$, $S \in [82,170]$) era eliminada pelo limiar `S >= 115`, kernel `5×5` e máscara antiga do robot (`45 px`). **Solução:** calibração HSV direta nos píxeis reais (`(0,88,95)..(13,255,255)`), kernel `3×3`, `min_area = 60 px`, máscara reduzida para `max(18, 1.15 * marker)`, margem de `10 px` no FOV e ordenação por proximidade ao centro do FOV.
5. **Caixa na parede virtual e objetos demasiado próximos (~26 cm):** na run `7745` a caixa na borda foi ignorada durante `BORDER_TURN`; na run `8569` a proximidade encurtou `STEP_ARC` (`arc = 87,4° < 90°`) e deslocou a etiqueta `#1`. **Solução:** `BORDER_MARGIN_M = 0,11 m`, 7 vistas, exclusão de `ir[4]` em `STEP_ARC`, limiar `78°` para órbitas circulares limpas e isolamento de `scan_points` a `CENTER`/`SAMPLE`.
6. **Duplicação de objetos na memória e término prematuro:** resolvido com fusão por cor até `0,35 m`, proteção de `INSPECT_SCAN` contra timeout, `SKIP_KNOWN` também para o alvo já resolvido e celebração apenas após 2/2 objetos classificados.
7. **Áudio `jinglebells.wav` emitia apenas um "bip":** resolvido pela conversão estrita para `p0.wav` (8 kHz, mono, 8-bit unsigned, cabeçalho de 44 bytes).
8. **Câmara segurada à mão:** resolvido com homografia suavizada ($0{,}90/0{,}10$), rejeição de glitches de 1–2 frames, histerese de 2 frames na fronteira (`_fence_hits >= 2`) e filtro de saltos `> 14 cm` no mapa IR.

---

## 7. Resultados Experimentais

### 7.1 Evolução Global ao Longo das 22 Runs

```mermaid
xychart-beta
    title "Evolucao da Taxa de Processamento (FPS) ao Longo das Fases do Projeto"
    x-axis ["R1-R3 FullHD", "R4 Transicao", "R5-R9 Resize 800px", "R10-R14 Memoria", "R15-R18 Iso-IR", "R19-R21 Calibracao", "R22 Final"]
    y-axis "FPS Medio" 0 --> 12
    bar [2.2, 3.6, 6.6, 7.9, 7.3, 9.7, 7.2]
```

| Fase de Desenvolvimento | Runs Representativas | FPS Médio | Marco Atingido |
|---|---|---|---|
| **Fase 1 — Baseline Full HD + WIGGLE** | `3388` – `6315` (4 runs) | 2,2 – 3,6 | `aspect_ratio` bloqueava círculos; 100% `AMBIGUOUS`/`UNOBSERVABLE` |
| **Fase 2 — Resize 800 px + Mapa Virtual + Memória** | `6876` – `8822` (5 runs) | 6,2 – 6,9 | Vídeo fluido; mapa radar ativo; `SKIP_KNOWN` funcional |
| **Fase 3 — Depuração RANSAC + Áudio `p0.wav`** | `9618` – `4100` (5 runs) | 6,8 – 11,4 | Som `p0.wav` validado; confirmado limite físico do `WIGGLE` e cubo 5 cm |
| **Fase 4 — Órbita Iso-IR (sem `WIGGLE`)** | `5447` – `7745` (5 runs) | 6,8 – 8,5 | Separação limpa cubo (`quadrado`) vs copo (`circulo`) |
| **Fase 5 — HSV Calibrado + Caixa 12 cm + IR3** | `8569` – `9033` (2 runs) | 7,5 – 13,1 | `COR = orange` e `yellow` limpos; contraste `27/92` vs `0/578` nos 3 sensores |
| **Fase 6 — Validação Final Completa** | **`run_fusion_1797199960`** | **7,16** | **2/2 objetos `CONFIRMED`, 0 revisitas, celebração + `p0.wav` em 104,5 s** |

---

### 7.2 Análise Detalhada da Run Final Bem-Sucedida (`run_fusion_1797199960.json`)

![Resultados quantitativos da run final 9960: trajetória e mapa IR, perfis orbitais Iso-IR e separação física M2](./relatorio_figuras/figura_resultados_run9960.png)

#### Indicadores Globais da Missão
- **Duração total:** $104{,}50\text{ s}$ (748 frames, **7,16 FPS** médios);
- **Taxa de deteção do ArUco `ID 0` (câmara na mão):** `732 / 748` frames (**97,9%**), **0** paragens `SAFETY_NO_POSE`;
- **Distância total percorrida (*ground truth*):** $\approx 6{,}39\text{ m}$;
- **Separação entre `OBJ#1` e `OBJ#2` na odometria autónoma do Thymio:** **$0{,}523\text{ m}$**;
- **Distribuição de frames por estado:** `INSPECT_SCAN` = 543 (72,6%), `EXPLORE` = 133 (17,8%), `BORDER_TURN` = 57 (7,6%), `SKIP` = 14 (1,9%), `CELEBRATE` = 1.

#### Cronologia Exata da Execução
| Tempo | Transição de Estado | Pose Câmara $(x, y, \theta)$ | Evento |
|---|---|---|---|
| `0,0 s` | `START → EXPLORE → BORDER_TURN` | $(0{,}89,\; 0{,}94,\; -93^\circ)$ | Arranque junto ao canto inferior direito; vira para o interior |
| `3,0 s` | `BORDER_TURN → EXPLORE` | $(0{,}81,\; 0{,}83,\; -132^\circ)$ | Avança em direção à caixa amarela (`fov = yellow`) |
| `4,7 s` | `EXPLORE → INSPECT_SCAN` | $(0{,}79,\; 0{,}78,\; -133^\circ)$ | Inicia inspeção Iso-IR de 7 vistas ao `OBJ#1` |
| **`45,4 s`** | **`INSPECT_SCAN → SKIP`** | $(0{,}74,\; 0{,}43,\; +117^\circ)$ | **`OBJ#1 (1/2)`: `quadrado (CONFIRMED)` + `yellow` (`NO_MATCH`)** |
| `47,3 s` | `SKIP → EXPLORE` | $(0{,}76,\; 0{,}38,\; +152^\circ)$ | Afasta-se da caixa e atravessa a arena para a esquerda |
| `61,2 s` | `EXPLORE → BORDER_TURN` | $(0{,}09,\; 0{,}58,\; +159^\circ)$ | Atinge margem esquerda; aponta ao quadrante superior esquerdo |
| `66,1 s` | `BORDER_TURN → EXPLORE` | $(0{,}17,\; 0{,}50,\; -60^\circ)$ | Avança diretamente para o copo laranja (`fov = orange`) |
| `68,7 s` | `EXPLORE → INSPECT_SCAN` | $(0{,}24,\; 0{,}39,\; -60^\circ)$ | Inicia inspeção Iso-IR de 7 vistas ao `OBJ#2` |
| **`104,5 s`** | **`INSPECT_SCAN → CELEBRATE`** | $(0{,}39,\; 0{,}11,\; +115^\circ)$ | **`OBJ#2 (2/2)`: `circulo (CONFIRMED)` + `orange` (`FUSION_AGREEMENT_CONFIRMED`) → LEDs verdes + `p0.wav` + fim** |

#### Comparação Quantitativa `OBJ#1` vs `OBJ#2` (Run `9960`)

| Métrica | `OBJ#1` — Caixa Amarela (~12 cm) | `OBJ#2` — Copo Laranja (Ø 7 cm) | Interpretação Física |
|---|---|---|---|
| **Forma M2 (IR + Odometria)** | **`quadrado` (`CONFIRMED`)** | **`circulo` (`CONFIRMED`)** | Separação total sem ambiguidade |
| **Confiança M2** | `0,960` | `0,744` | Alta confiança em ambos os casos |
| **Regra Ativada** | `WIDE_FLAT_FACE_IR3` | `SMOOTH_CURVED_ORBIT` | Face plana larga vs curva suave |
| **Cor M3 (Votos FOV)** | **`yellow`** (`100` votos) | **`orange`** (`61` votos) | Maioria esmagadora em ambos |
| **Resultado Fusão M2+M3** | `NO_MATCH(quadrado, yellow)` | **`FUSION_AGREEMENT_CONFIRMED`** | Alvo corretamente distinguido |
| **Vistas Iso-IR ($N$) / Arco** | `7` vistas / **`156,2°`** | `7` vistas / **`153,1°`** | Órbita ampla e simétrica (> 150°) |
| **Erro Orbital Circular ($\text{RMS}_c$)** | **`9,35 mm`** | **`3,74 mm`** | Caixa tem **2,5×** maior desvio radial |
| **Harmónico 4 Cantos ($A_4$)** | **`8,98 mm`** | **`3,89 mm`** | Cantos da caixa 2,3× mais pronunciados |
| **Frames Face Plana (`IR3`)** | **`24 / 95` (`25,3%`)** | **`0 / 58` (`0,0%`)** | **Sinal-ruído infinito** entre plano e curva |
| **Centroide Odometria Interna** | $(0{,}305,\; 0{,}133)\text{ m}$ | $(0{,}469,\; 0{,}630)\text{ m}$ | Distância autónoma de $0{,}523\text{ m}$ |

---

### 7.3 Validação Cruzada em Todas as Últimas 7 Runs Reais (12 Inspeções)

| Run | Objeto Real | Vistas | Arco | $\text{RMS}_c$ | `flat_face` (IR3) | Classificação Final | Correto? |
|---|---|---:|---:|---:|---:|---|:---:|
| `5447 #1` | Cubo amarelo (5 cm) | 7 | 195,8° | 5,60 mm | 0 / 66 | **`quadrado` (`CONFIRMED`)** [`FOUR_CORNER_HARMONIC`] | Sim |
| `5987 #1` | Copo laranja (7 cm) | 6 | 113,5° | 3,41 mm | 0 / 49 | **`circulo` (`CONFIRMED`)** [`SMOOTH_CURVED_ORBIT`] | Sim |
| `5987 #2` | Copo (órbita degradada) | 6 | 81,9° | 10,81 mm | 0 / 44 | `desconhecido` (`AMBIGUOUS`) | Sim *(rejeitou ruído)* |
| `6528 #1` | Copo laranja (7 cm) | 6 | 84,8° | 2,76 mm | 0 / 54 | **`circulo` (`CONFIRMED`)** [`SMOOTH_CURVED_ORBIT`] | Sim |
| `6528 #2` | Copo laranja (7 cm) | 6 | 160,5° | 4,74 mm | 0 / 73 | **`circulo` (`HYPOTHESIS`)** [`SMOOTH_CURVED_ORBIT`] | Sim |
| `7745 #1` | Copo laranja (7 cm) | 6 | 98,2° | 3,60 mm | 0 / 53 | **`circulo` (`CONFIRMED`)** [`SMOOTH_CURVED_ORBIT`] | Sim |
| `7745 #2` | Copo laranja (7 cm) | 6 | 102,1° | 4,78 mm | 0 / 44 | **`circulo` (`HYPOTHESIS`)** [`SMOOTH_CURVED_ORBIT`] | Sim |
| `8569 #1` | Copo laranja (7 cm) | 6 | 87,4° | 2,02 mm | 0 / 27 | **`circulo` (`CONFIRMED`)** [`SMOOTH_CURVED_ORBIT`] | Sim |
| `9033 #1` | Copo laranja (7 cm) | 7 | 145,3° | 3,89 mm | 0 / 72 | **`circulo` (`CONFIRMED`)** [`SMOOTH_CURVED_ORBIT`] | Sim |
| `9033 #2` | Caixa amarela (12 cm) | 7 | 115,2° | 7,25 mm | 27 / 92 | **`quadrado` (`CONFIRMED`)** [`WIDE_FLAT_FACE_IR3`] | Sim |
| **`9960 #1`** | **Caixa amarela (12 cm)** | **7** | **156,2°** | **9,35 mm** | **24 / 95** | **`quadrado` (`CONFIRMED`)** [`WIDE_FLAT_FACE_IR3`] | **Sim** |
| **`9960 #2`** | **Copo laranja (7 cm)** | **7** | **153,1°** | **3,74 mm** | **0 / 58** | **`circulo` (`CONFIRMED`)** [`SMOOTH_CURVED_ORBIT`] | **Sim** |

**Resultado agregado:** **12/12 decisões corretas** (3/3 caixas/cubos → `quadrado CONFIRMED`, 8/8 scans limpos do copo → `circulo`, 1/1 órbita corrompida → `AMBIGUOUS`), com **0/636** falsas ativações de face plana nos 9 scans reais ao cilindro contra **51/187** (`27,3%`) nos 2 scans reais à caixa de 12 cm.

---

## 8. Discussão Crítica, Limitações e Trabalho Futuro

### 8.1 Limitações Conhecidas
1. **Espaçamento mínimo na arena:** os objetos devem ficar a $\ge 35\text{ cm}$ entre si e a $\ge 12\text{ cm}$ para dentro da parede virtual para permitir órbitas de raio $R_{\text{rob}} \approx 16\text{–}20\text{ cm}$.
2. **Sensibilidade da odometria ao piso e massa dos objetos:** objetos demasiado leves que deslizem ao toque podem distorcer o perfil orbital.
3. **Dependência da iluminação no espaço HSV:** alterações fortes de luz ambiente podem deslocar a saturação $S$ de cores claras como o topo do copo.
4. **Câmara overhead para segurança e M3:** embora M2 seja 100% independente da câmara, a delimitação virtual e o M3 dependem da visibilidade contínua dos ArUcos.

### 8.2 Melhorias Futuras
- Calibração interativa de cor HSV por clique antes do início da missão;
- Suporte fixo (tripé) para a câmara overhead, eliminando trepidação e paralaxe oblíqua;
- Generalização para $K > 2$ objetos e novas formas (triângulos via harmónico $C_3$, retângulos por razão de eixos);
- Fusão probabilística (EKF / filtro de partículas) na memória interna para reduzir drift em missões prolongadas.

---

## 9. Conclusão

O projeto **Evo-Thymio (M2 + M3)** cumpriu na íntegra todos os requisitos técnicos e experimentais propostos. A transição de nuvens de pontos estáticas para uma **perceção ativa por órbita Iso-IR aliada à medição direta de curvatura nos 3 sensores IR frontais** superou as limitações físicas reais dos sensores infravermelhos de baixo custo do Thymio II.

Além da validação final em vídeo e telemetria (`run_fusion_1797199960.json`: $104{,}5\text{ s}$, 2/2 objetos confirmados, celebração com LEDs verdes e áudio `p0.wav` do microSD), a evolução documentada ao longo das 22 runs demonstra rigor experimental na identificação das causas raiz, na calibração empírica do hardware e na separação estrita entre perceção autónoma (M2) e supervisão externa (M3).
