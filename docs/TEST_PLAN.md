# Plano de verificação e rastreabilidade

Este plano distingue aceitação da fundação CORE-01 de evidência de missão ou
voo real. Os requisitos P01–P06 e R01–R09 vêm do enunciado local
`P2_PSI3442_2026_v2_5.docx`; o modelo preliminar está em
`Projeto1_SysML/Projeto1_VooQuadrado.sysml`. Nenhum requisito de voo foi
demonstrado pelos testes Python desta etapa.

## Etapas e critérios

| Etapa | Verificação | Critério / evidência | Situação |
|---|---|---|---|
| CORE-01 | Instalação, CLI, tipos, configuração, relógio e contrato | Pacote instalado em venv, comandos funcionais, 48 testes aprovados, infraestrutura preservada | Executada; ver `CORE_01_REPORT.md` |
| SIM-01A | Gerador matemático de trajetória | Geometria, continuidade quintica, amostragem, duração/distância nominais e CSV | Implementada; suíte completa atual com 66 testes aprovados |
| SIM-01B | Simulador cinemático offline | Dois perfis, timestamps, limites, métricas ground truth, telemetria separada, perturbações com seed e CSV | Implementada; testes unitários e simulações completas |
| SIM-01C | Visualização e reprodução | Gráficos 3D/XY e diagnósticos; navegação e controles; CSV; PNG Agg; dados imutáveis | Implementada; 87 testes completos passaram; janela manual pendente (backend Agg nesta sessão) |
| MISSION-01 | FSM Q1 e falhas essenciais no backend cinemático | Quatro permanências observadas, retorno/pouso, timeout/aborto e logs separados | Implementada; resultados e testes registrados no PROJECT_STATUS |
| Falhas de integração | Transporte, enlace real e protocolos PX4/DJI | Correlacionar ACK, latência e estados no adaptador | Próxima integração, sem evidência física |
| Gazebo / PX4 | Adaptador, eixos, capacidades e confirmações | Validar conversões, temporização, erro de trajetória e pouso em simulação; distinguir X500 de Mini 4 Pro | Smoke SITL executado; quadrado completo pendente |
| Integração sem voo | Ponte Android e telemetria do conjunto disponível | Compatibilidade documentada, comandos indisponíveis explícitos, desconexão/timeout e intervenção manual verificados | Planejada |
| Equipamento real P1 | Altura, quadrado, pairado, retorno e pouso | Limites aprovados previamente, registros e confirmação de pouso; supervisão local | Planejada |
| Equipamento real P2 | Percepção, aproximação e acompanhamento | Medição independente com incerteza, continuidade e falhas, após comprovação física de P1 | Planejada |

SIM-01B não implementa monitor de missão nem comprova continuidade dos pairados.
Antes do voo real, congelar perfil e registrar aprovação docente dos
limites, ponto geométrico e método de medição. Simulação não substitui demonstração
física. Os 60 s reais e os 60 s de relógio manual devem permanecer identificados.

## Testes automatizados CORE-01, SIM-01 e MISSION-01

```bash
.venv/bin/python -m unittest discover -s tests/unit -v
```

| Arquivo | Cobertura |
|---|---|
| `test_types.py` | Tipos finitos e imutáveis, timestamp, estados, capacidades, qualidade ausente/inválida/parcial, pedidos e confirmação |
| `test_config.py` | Perfil nominal/inverso, parâmetros ausentes/extras, unidades, geometria, limites, não finitos, YAML seguro, duplicação e arquivos inválidos |
| `test_clock_backend.py` | 60 s sem espera, monotonicidade, mudança de época, avanço inválido, contrato, conexão, prontidão e operações não suportadas |
| `test_cli.py` | Entrypoint instalado, ajuda, diagnóstico, configuração, códigos de erro, comandos futuros rejeitados e independência |
| `test_trajectory.py` | Geometria, ordem e rota inversa, permanências nominais, distância, duração, derivadas nas extremidades, continuidade, amostragem e entradas inválidas |
| `test_simulation.py` | Perfis, configuração, condições iniciais, integração, saturações, solo, limites, reprodutibilidade, perturbações, isolamento truth/observed, métricas e timestamps |
| `test_visualization.py` | Leitura CSV SIM-01A/B, dados indisponíveis, timestamps, seek, limites, pausa, reinício, velocidades, preservação e PNG sem janela |
| `test_mission.py` | Missões dev/oficial, sequência, quatro intervalos, resets por posição/velocidade/tempo, falhas de telemetria/backend, timeout, aborto, contato e separação observada/truth |

SIM-01A acrescenta também casos de duração e frequência ao `test_config.py`,
e casos de `plan`, override da frequência e exportação CSV ao `test_cli.py`.
O gerador calcula propriedades da trajetória nominal apenas; seus testes não
comprovam movimento, dinâmica, controle, execução da permanência ou segurança
de uma aeronave.

SIM-01B acrescenta `test_simulation.py` e testes de CLI para ambos os perfis e
CSV. Critérios numéricos: equações discretas conferidas com tolerância absoluta
de `1e-12`; módulo de velocidade horizontal, módulo vertical e aceleração 3D não
ultrapassam o limite configurado por mais de `1e-12`; altura permanece `z >= 0`;
timestamps são estritamente crescentes, começam em 0 e incluem o tempo final;
para os perfis de 10 Hz há 1101/3301 amostras. Mesma seed/configuração produz
amostras idênticas. RMSE é igual à raiz da média dos quadrados dos erros 3D
verdadeiros registrados. Não há limiar de RMSE inventado para aprovar a missão;
os erros reportados são observações quantitativas da simulação, não critério de
voo. Máximos de rapidez/aceleração percorrem os passos internos, enquanto erros
e RMSE usam os timestamps registrados.

SIM-01C testa relógio de apresentação determinístico via `advance(elapsed_wall)`:
tempo novo = min(fim, tempo atual + elapsed × velocidade); velocidades permitidas
são exatamente 0.5, 1, 2, 5, 10 e 20. Seek fora de `[0, duração]` é rejeitado;
pausa conserva o instante, reinício zera e chegada ao fim pausa. Interpolação é
somente para o marcador visual entre amostras, sem editar o registro. Teste PNG
usa Agg e não exige janela. Teste de CLI valida perfil oficial e desenvolvimento.
Inspeção manual de controles na janela gráfica é separada da suíte automatizada.

O teste de independência importa todos os módulos, bloqueia imports das
integrações (`rclpy`, `ros2`, `gazebo`, `gz`, `docker`, `dji`, `px4_msgs`) e
bloqueia criação de sockets. A CLI também é executada de diretório temporário,
com PATH restrito ao venv e sem variáveis ROS. Isso verifica que as operações
atuais não necessitam da infraestrutura; não é teste de integração com ela.
Não há espera de 60 s, acesso à rede ou hardware nos testes.

## Rastreabilidade preliminar

| Requisito | Função / elemento SysML | Código CORE-01 | Teste / evidência atual | Pendência |
|---|---|---|---|---|
| P01 | PerfilDeMissao / decolarA | `SquareConfig`, `MissionController` TAKEOFF, `request_takeoff` | Chegada observada e timeout no teste cinemático | Integração PX4 e medição real |
| P02 | PerfilDeMissao / ControleTrajetoria | `SquareConfig.vertices`, `TrajectorySegment`, FSM TRANSIT/RETURN | Malha fechada cinemática e destino inalcançável | Integração e voo real |
| P03 | MonitorPermanencia / CicloDaPermanencia | `ContinuousHover`, `TelemetryGuard`, `MissionController` | Quatro intervalos de 60 s lógicos; resets e sem nova espera em A | Verificação física com tempo real |
| P04 | CicloQuadrado / pousar | FSM LANDING, `BackendStatus`, `ModelStep.precontact_vertical_velocity_mps` | Contato virtual e pré-contato; ausência de evidência não completa | Sensor/confirmacão PX4 e pouso real |
| P05 | DentroDoPairado / Supervisor | `VerificationConfig`, `TelemetryGuard`, `ContinuousHover` | Limites preservados; velocidade 3D, qualidade, resets e logs | Aprovação docente e validação física |
| P06 | Registrador / modelo e evidências | `mission.runner.write_mission_csv`, eventos e resumo JSON | Logs cinemáticos observados/eventos/truth separados | Atualizar SysML e produzir evidência real |
| R01, R07, R09 | Configuração, falhas e reprodutibilidade P2 | Base de tipos, relógios, instalação e erros | Testes fundamentais reutilizáveis | Esquema P2 e tratamento operacional |
| R02–R06, R08 | Percepção, distância, restrições e interface P2 | Nenhum algoritmo implementado | Sem evidência nesta etapa | Implementação e validação futuras |

MISSION-01 já verifica reinício por posição, altura, rapidez, invalidade,
repetição e lacunas; completa uma vez por visita em testes cinemáticos. Na
Questão 2 ainda será necessário testar alvo único, múltiplos alvos, cores
incorretas, ausência de alvos, oclusão, iluminação, obstáculos, perda de
detecção/enlace e tempo excedido. A faixa de distância do enunciado deverá usar
superfície do balão e envelope externo do drone, com incerteza e referência
independente; o algoritmo não deve receber verdade de referência reservada à
avaliação. Esses testes estão somente planejados.


## Critérios MISSION-01 e rastreabilidade Q1

Enunciado DOCX local consultado nesta etapa: P01/P02 fixam origem e geometria;
P03 exige quatro intervalos contínuos e dispensa segunda espera em A; P04 requer
pouso confirmado; P05 proíbe ampliar tolerâncias retrospectivamente; P06 distingue
tempo simulado e físico e exige evidência real. Nenhum documento acadêmico foi
modificado. Este marco verifica apenas execução cinemática.

Critérios definidos antes dos ensaios: XY <=0,10 m (norma euclidiana), |erro Z|
<=0,08 m, rapidez 3D <=0,10 m/s; touchdown |vz pré-contato| <=0,15 m/s.
Amostras devem ser novas, válidas, atuais (idade <=0,25 s), de domínio normalizado
conhecido; lacunas >0,25 s reiniciam a contagem. Valores geométricos e limites
não recebem relaxamento. A comparação temporal da lacuna usa `1e-9` s apenas
para arredondamento binário; permanências só completam com duração calculada
>=5/60 s, sem crédito da amostra anterior à primeira válida.

| Evidência/teste | Critério |
|---|---|
| Missões dev/oficial completas | COMPLETED, quatro visitas na ordem, cada duração >=5/60 s, retorno e pouso confirmados |
| Sequência de estados | PREFLIGHT, TAKEOFF, quatro HOVER, três TRANSIT, RETURN, LANDING, COMPLETED; sem HOVER no retorno |
| Destino inalcançável | Tempo nominal não aprova chegada; mantém destino e termina por timeout |
| Posição/altura/rapidez fora do limite | Reinicia intervalo imediatamente; começa novo intervalo na próxima amostra válida |
| Lacuna, invalidade ou repetição | Não acumula intervalo não observado; interrupção temporária pode recuperar; persistente termina |
| Timestamp regressivo ou futuro | Aborta, sem avanço nominal |
| Cancelamento | Solicita interrupção, aguarda confirmação; ABORTED somente com ACK de execução; pouso não presumido |
| Pouso sem evidência pré-contato | FAILED/inconclusivo por timeout, nunca COMPLETED |
| Contato acima de 0,15 m/s | FAILED; usar a velocidade anterior ao clamp, ainda que vz posterior seja zero |
| Falha de leitura/planta ou comando rejeitado | Falha explícita e aborto com limite de confirmação |
| Timeouts | Preflight, decolagem, trânsito/retorno, permanência, pouso, aborto e global configuráveis |
| Ground truth deslocado da observação | Decisão segue observação: truth no alvo não comprova chegada |
| Reprodutibilidade | Mesma configuração/seed produz amostras/eventos/verdade iguais; tempo de processamento excluído |
| CSV e CLI | Códigos 0/1/2/130 coerentes; logs observados/eventos/truth separados e JSON com parâmetros |

Os testes verificam continuidade discreta; não observam movimentos entre amostras.
Falhas reais de enlace e segurança física aguardam validação específica;
confirmações PX4 estão cobertas pelo diagnóstico e smoke PX4-01 abaixo.
A janela da SIM-01C permanece sem validação manual e não foi alterada.

## PX4-01 — três níveis de evidência

1. **Unitários no host:** 116 testes anteriores preservados; 36 novos direcionados
   a eixos/origem, validade/tempo, resets, tópicos versionados, hash de formatos,
   ACK/destino/rejeição/timeout, prestream contínuo, confirmação Offboard/armamento,
   NaN, watchdogs, AUTO_LAND, contato/pré-contato, aborto, fechamento e isolamento
   ROS. Um teste executa a FSM Q1 através do adaptador com mensagens injetadas;
   é integração lógica e não simulação física de voo.
2. **Comunicação real no container:** diagnóstico passivo consulta oito hashes
   firmware/px4_msgs, endpoints/QoS e observa mensagens; não arma. Os 36 testes
   direcionados também executam com Python/ROS Jazzy do container.
3. **Voo SITL efetivo:** primeiro smoke registrado em `logs/px4_smoke.csv*`, alvo
   1 m, subida suave, 3 s contínuos nas tolerâncias existentes, pouso e desarme.
   ACKs 176/400/21 aceitos; telemetria inclui nav_state 14 e 18. Os ajustes finais
   de timestamps/watchdog/logs foram testados sem repetir voo, por opção do usuário.
   Percurso quadrado completo, falhas em voo e voo físico não foram executados.

```bash
.venv/bin/python -m unittest discover -s tests/unit -v
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh bash -c 'export PYTHONPATH=/workspace/src:$PYTHONPATH; python3 -m unittest discover -s /workspace/tests/unit -p test_px4.py -v'
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py diagnose --backend px4 --output /workspace/logs/px4_diagnose_final.json
```

Critério de voo: registrar chegada com erro XY <=0,10 m, Z <=0,08 m e rapidez
3D <=0,10 m/s; 3 s de amostras novas válidas sem lacuna >0,25 s; pouso real pelo
detector e estado desarmado. A vz anterior à borda do detector é registrada com
sua limitação de latência, sem certificar impacto físico. O teste curto não
satisfaz nem modifica os requisitos oficiais Q1. PASS do marco exige o voo
observado; testes unitários isolados não o substituem.

## Q2-01 — infraestrutura visual, sem voo

Baseline 156 testes preservado. Foram acrescentados 12 testes unitários para
RGB/BGR/alpha/padding, dimensões e payload inválidos, proteção de snapshots,
fluxo inicialmente ausente, timestamps congelados/não finitos,
domínios temporais distintos, configuração/colisão/FOV/intrínsecos/montagem,
isolamento de imports e rotação/ausência de poses da referência.
Regressão final: **168/168**, no host, sem ROS/OpenCV obrigatórios.

Aceitação funcional: mundo efetivamente carregado, X500 e três cores presentes,
PNG real com balões visíveis, pelo menos 20 s de recepção válida, CameraInfo
coerente, timestamps crescentes e ausência de interrupção pelo watchdog de 1 s
configurado no consumidor. A taxa recebida deve ser medida separadamente da
configurada; não se exige nem se afirma entrega sem perdas ou hard real time.
Não há aceitação de detecção, distância, aproximação, hover R04 ou voo nesta etapa.

Evidência `logs/q2_01_run01/analysis.json`: 321 frames em janela de 25,0066 s,
intervalo entre primeiro/último de 24,8364 s; média 12,8843 Hz no host e
12,8949 Hz pelos timestamps de simulação. Máxima lacuna 0,2743 s; zero frames
malformados/repetidos, zero interrupções na janela nominal. Calibração e poses
conferidas, três cores vistas em `camera_attempt02/frame_000001.png`.
Há lacunas de amostragem; não atribuir exclusivamente ao DDS sem medição adicional.

Testes reais sem voo: ausência inicial de publisher por 25 s gerou timeout;
interrupção deliberada apenas do bridge durante captura de 8 s produziu 73
frames, uma interrupção e estado final ausente, exit2; restauração gerou 37
frames em 3 s, sem interrupção, exit0. No unitário, repetição de timestamp não
impede timeout. PX4 ficou pousado/desarmado, sem armamento, Offboard ou movimentos.

A análise independente verifica continuidade amostrada, fonte/recepção,
calibração, extrínsecos, referência geométrica e preservação das 111 evidências
anteriores. O mundo Q1 foi comparado byte a byte, e Compose, GUI NVIDIA,
adaptador/FSM/configurações Q1 permanecem intactos. Nenhum ensaio de voo Q1 foi
repetido. A referência de geometria ainda não certifica o envelope completo ou
a faixa R04 de 5 cm; isso não é critério de aprovação da aquisição Q2-01.

## Q2-02 — percepção, geometria e avaliação independente

Resultado em 10/12/2026: **PASS para percepção**; aproximação autônoma/5 cm/
hardware físico não aprovados. Evidência `logs/q2_02_run01/`.

### Testes unitários e sintéticos

`tests/unit/test_balloon_perception.py`: 25 testes novos, 25/25 aprovados.
Fixtures usam RGB/HSV e interseção analítica raio–esfera independente do ajuste
por cone; casos contínuos de raios tangentes verificam a matemática sem raster.
Cobrem:

- Três cores, vermelho nos dois lados de Hue, múltiplos alvos da mesma cor,
  IDs diferentes no frame e entre frames, sem tratá-los como tracking.
- Esfera axial, fora do eixo, próxima a 0,45 m, diversos tamanhos e posição 3D;
  distância euclidiana, superfície da esfera e intervalo condicionado ao modelo.
- Ruído, alvo ausente, escuro abaixo do limiar, pequeno, oclusão pela metade,
  forma não esférica/fragmentação e recorte nas bordas; geometria inválida ausente.
- Formato de imagem/timestamp/calibração inválidos; repetição, regressão,
  idade/futuro e clock inválido. JSON não admite NaN; ausência é `None`.
- Transformação óptico→FLU com translação, handedness, inversa, rejeição de
  reflexão, montagem/câmera orientadas por yaw e cone fora do eixo.
- Distância independente a caixa orientada e cilindro varrido do rotor,
  clearance direcional em vez de raio constante, sempre não certificado.
- Rejeição de coordenadas de cenário na configuração; contrato sem ROS;
  validação de referência estática rejeita movimento entre amostras.

Regressão de visão: **193/193**, 19,363 s. Preserva todos os 168 existentes,
inclusive importação de todos os módulos sem hardware/rede e a Q1 sem OpenCV.
Ambiente mínimo `.venv`: os 168 anteriores aprovados, testes opcionais de visão
pulados; não houve instalação ou alteração no ambiente Q1. A falha intermediária
de import antecipado está preservada em `regression_core.log` e foi corrigida
com imports sob demanda, sem alterar o teste existente.

Comandos de reprodução em MANUAL.md; principais:

```bash
.venv-vision/bin/python -m unittest discover -s tests/unit -p test_balloon_perception.py -v
MPLCONFIGDIR=/tmp/p2-q2-02-tests .venv-vision/bin/python -m unittest discover -s tests/unit -v
.venv/bin/python -m unittest discover -s tests/unit -v
```

### Imagens efetivas e perda de observação

Cinco PNGs antigos Q2-01: 15 detecções válidas; usados só para desenvolvimento.
Configuração/hash congelado antes dos casos de laboratório, sem alterações
retrospectivas: `1bd8792ee3995bddfaaa64a298b4f6274e533d3f5ab68da32a5e4e8b703adb86`.

Captura `live01`: 25,017675 s de parede, 313 frames, 939 detecções válidas (313
por cor), zero inválidos, perdas, repetidos ou candidatos inesperados observáveis
nesse cenário. Associação independente por cor+identidade conhecida funciona
porque há um alvo de cada cor; não se afirma identidade persistente no detector.
Processamento 12,697426 Hz, latência local média 5,726847 ms, p95 8,497992 ms.
Intervalo fonte simulação 3192,688–3217,240 s; recepção/watchdog monotônicos.
PNGs são snapshots de 5 s, JSONL registra todos os callbacks processados;
frequência DDS de publicação e latência sensor→callback não foram isoladamente
medidas. Zero falso positivo observável não estima precisão universal.

Interrupção deliberada somente do bridge durante captura de 8 s: 75 frames,
225 detecções, um timeout, exit2. Recuperação: 42 frames/126 detecções em 4,006678 s,
zero perdas, exit0. Repetição/staleness/clock congelado são verificados nos testes
sintéticos, sem mensagens injetadas como substituto de validação visual real.
Um caso holdout curto teve timeout inicial de descoberta e recuperação
(`near_clipped`); não omitir essa ocorrência. Não houve crédito de hover (nenhuma
máquina de estados Q2 nesta etapa).

### Holdout estático Gazebo e referência

Manipulação exclusivamente de laboratório: somente posições dos balões via
serviço Gazebo, X500 imóvel no chão. As posições reais nunca entram no detector,
que roda em processo separado recebendo imagem/calibração/configuração perceptual.
Planos são salvos antes da aquisição; divisão desenvolvimento/holdout explícita.
Uma pose que atravessaria o piso foi bloqueada; `finally` restaurou a cena. O
segundo bloco retomou só os casos restantes, corrigindo a pose, sem mudar filtros.

| Caso | Centro óptico planejado (m) | Frames | Válidos / inválidos | Erro de distância absoluto (m) |
|---|---|---:|---:|---:|
| near_axis | (0, 0, 0,70) | 35 | 35 / 0 | 0,001435 |
| mid_axis | (0, 0, 1,40) | 32 | 32 / 0 | 0,005892 |
| far_axis | (0, 0, 4,50) | 31 | 31 / 0 | 0,049426 |
| right_off_axis | (0,70, −0,15, 2,00) | 37 | 37 / 0 | 0,014642 |
| left_off_axis | (−0,80, 0,15, 2,70) | 29 | 29 / 0 | 0,014801 |
| near_off_axis | (0,35, 0,05, 0,90) | 36 | 36 / 0 | 0,002106 |
| near_complete | (0, 0, 0,45) | 33 | 33 / 0 | 0,000993 |
| near_clipped | (0, 0, 0,35) | 13 | 0 / 13 | ausente; recorte |
| edge_clipped | (1,40, 0, 1,00) | 38 | 0 / 38 | ausente; recorte |
| no_target | fora da imagem | 36 | 0 / 0 | ausente; sem detecção |

Total: 320 frames; 233 observações válidas em sete poses e 51 inválidas.
Imagens entre referências independentes antes/depois; estabilidade de posição
até 1 µm e orientação até 1e−6. Zero associações fora do intervalo, cores
ambíguas ou candidatos inesperados. Os dois blocos tiveram retorno de cena
conferido. Amostras de uma mesma pose são fortemente correlacionadas; não usar
N=233 como quantidade de condições independentes.

| Erro assinado estimativa−referência | MAE (m) | RMSE (m) | Máximo absoluto (m) | Viés (m) |
|---|---:|---:|---:|---:|
| Profundidade óptica | 0,012083 | 0,019652 | 0,049411 | +0,012083 |
| Distância euclidiana | 0,012234 | 0,019805 | 0,049426 | +0,012234 |
| Lateral óptica X | 0,003122 | 0,004468 | 0,008920 | −0,002649 |
| Vertical óptica Y, para baixo | 0,003324 | 0,004226 | 0,008499 | −0,003324 |

Os intervalos condicionados de alcance contiveram a referência em todos os 233
frames válidos; isso não calibra uma probabilidade ou garante novas condições.
Posição 3D/FLU tem erro máximo 0,050771 m. Referência usa pose real e geometria
carregada, não a saída do detector. O cálculo independente do proxy foi testado
com caixas rotacionadas e cilindros de hélices. Diferença entre proxy AABB
perceptual e proxy colisão+rotor: MAE 0,073775 m, máximo 0,123987 m, viés negativo;
não corresponde ao erro do envelope completo. Métricas de clearance completo
são `null` no JSON e não são fabricadas.

Análise: `evaluation_verified/analysis.json`, pares em JSONL e gráfico de erro por
distância. Para reprodução usar diretório de saída novo:

```bash
MPLCONFIGDIR=/tmp/p2-q2-02-mpl .venv-vision/bin/python scripts/q2_analyze.py --evidence logs/q2_02_run01 --output logs/q2_02_run01/evaluation_verified
```

### Limites de aprovação

PASS comprova percepção/transformações/medidas relativas no cenário testado.
Não comprova busca autônoma, identidade temporal, envelope completo, distância
R04 de 0–5 cm ou aeronave física. Não há referência suficiente para métricas de
clearance absoluto do envelope externo. O mínimo necessário antes de certificar
R04 é validar esse envelope (hélices/câmera/motores), suas incertezas e ensaiar
curta distância com variação de pose, iluminação e oclusão. Q2-03 não iniciada.
Nenhum comando SITL de armamento/voo, nenhuma alteração de failsafe, nenhum
comando físico, commit ou push. Manifesto anterior conferido sem divergências.

## Q2-03 — verificação da lógica autônoma, sem voo

**PASS_FSM**, evidências `logs/q2_03_run01/accepted_runs/` e
`analysis_final/analysis.json`. Isso não é PASS da Questão 2 oficial, voo Gazebo
ou hardware. O enunciado v2.5 continua sendo a referência; Q1 física é pré-requisito
para Q2 física, não para estes testes sem voo. SysML local Q1 foi inspecionado;
modelo SysML Q2 permanece pendência acadêmica, sem alteração implícita do Q1.

### Unitários e regressão

`test_balloon_mission.py`: **62 testes novos**; baseline de 193 preservado,
total **255 testes** no ambiente completo. Logs autoritativos:
`regression_gate.log` e `regression_minimal_gate.log`. O ambiente
mínimo pula apenas os 25 testes opcionais OpenCV anteriores; tracking/FSM/controle
novos não precisam de OpenCV ou ROS. Os 40 testes PX4 anteriores passam.

Cobertura: associação de um/vários alvos e mesma cor, incertezas sobrepostas,
ambiguidade nos dois sentidos, compensação da pose/heading, confirmação,
perda/recuperação, salto que não pode criar identidade nova, memória de visitados,
seleção determinística, sinais FLU/NEU/NED, inversão com atitude, interpolação e
recusa de extrapolação, montagem da câmera injetada, falta explícita de atitude,
velocidade/aceleração/step/yaw saturados, banda inteira e certificação oficial,
clock/pose inválidos, frames antigos/repetidos, ausência de frame novo sem crédito,
colisão, energia, comunicação, timeout global/preflight e volume excedido.

O worker lento é bloqueado por um evento de teste enquanto o heartbeat de memória
continua produzindo 20 referências/heartbeats; fila mantém só o último job. Não
há chamada OpenCV sob lock do executor PX4. O gate oficial envia **zero chamadas**
ao backend quando a validação não existe. Tolerância numérica de 1 ns resolve
representação de timestamps, sem permitir ganho de tempo de hold. A comparação
de duração é estrita `>=` ao mínimo do perfil.

### Malha fechada e análise independente

Planta Q1 inalterada com sensor de contato virtual; heading possui atuador ideal
limitado. Sensor sintético: FOV, posição relativa com ruído Gaussian de 1 mm,
incerteza de engenharia Q2-02, perda/ambiguidade configuradas. Não é renderização
Gazebo nem simulação física de iluminação/oclusão/energia. Cena é exclusiva do
simulador; controlador e FSM só recebem observações. Seed 42. Câmera 10 Hz,
controle/telemetria 20 Hz e tempo lógico `mission-kinematic` da planta.

| Caso | Resultado esperado e observado |
|---|---|
| single | COMPLETED, 1 ID/visita |
| three | COMPLETED, 3 IDs/visitas |
| same_color | COMPLETED, 2 IDs distintos de mesma cor |
| no_targets | FAILED por busca limitada; pouso confirmado |
| approach_loss | COMPLETED após pausa e nova confirmação |
| hold_loss | COMPLETED com intervalo novo integral, sem somar trecho anterior |
| telemetry_loss | FAILED; referência de frenagem fixa, sem crédito de permanência |
| duplicate_visit | Só 1 visita de alvo físico; FAILED ao não encontrar segundo alvo |
| cancel | ABORTED; nunca COMPLETED |
| controller_failure | FAILED e ação segura supervisionada |
| energy_low | FAILED; sem sucesso indevido |
| ambiguous_identity | FAILED após recuperação limitada |
| retreat_unverified | FAILED sem autorizar recuo |
| non_target_color | Apenas vermelho visitado; azul continua obstáculo conhecido |
| blocked_path | FAILED antes de avançar pela margem do balão não selecionado |
| moving_target | COMPLETED sob movimento lento controlado |
| development_60 | COMPLETED; 3 intervalos >=60 s no perfil conservador |
| official_logic | COMPLETED apenas como fixture artificial da lógica oficial |
| official_blocked | FAILED em t=0, zero comandos |

O caso `development_60` terminou em **277,05 s lógicos**, com permanências de
60,1 s, 60,0 s e 60,0 s (total 180,1 s). A análise independente confirma intervalos
por imagens novas, lacunas <=0,20 s, telemetria e identidade válidas em todo o
intervalo, rapidez de hover <=0,08 m/s e banda completa autorizada. Reassocia os
alvos físicos com truth reservado à análise, impedindo contar o mesmo alvo duas
vezes sob IDs diferentes. As referências respeitam saturações e deslocamento.
O proxy geométrico verdadeiro durante os holds de desenvolvimento ficou
aproximadamente entre 0,898 e 1,014 m, sem certificação do envelope completo.

A fixture oficial é deliberadamente artificial: clearance informado/certificado
é sintético, enquanto a geometria real do laboratório fica ~0,90 m. Seu intervalo
>=60 s verifica apenas FSM, reset e contrato lógico. Não comprova a escala de
clearance, a faixa R04 ou desempenho do controlador real. Referências limitadas
a 0,18 m/s produziram pico observado ~0,203 m/s fora do HOLD; a resposta dinâmica
não é certificada pela saturação. Frenagem de emergência substitui referências
por hold fixo, sem afirmar mudança instantânea da velocidade física.

A regressão intermediária identificou somente uma igualdade exata inadequada no
teste de montagem (resíduo ~4e−17); a comparação passou a usar precisão numérica,
sem ampliar bandas/tolerâncias da missão. Blocos anteriores permanecem preservados.
O teste de cancelamento pela CLI (`--cancel-after 15`) terminou ABORTED com pouso/
desarme virtuais e zero visitas. SIGINT/SIGTERM acionam a mesma solicitação.

### Integração, rastreabilidade e limites

Diagnóstico ROS real exclusivamente passivo: interfaces/timestamps/telemetria
~49,88 Hz, pousado/desarmado e nenhum evento de comando. Preflight/GCS não foram
contornados. Extensão de yaw validada em transporte de memória (20 heartbeats e
20 referências), com sinais NED e heading. Pixels arquivados Q2-02 confirmaram
três tracks e chegaram à referência em memória; pose/clock desse probe são
fixtures explícitas, não sincronização real. Q2-04 ainda deverá validar clocks,
atitude completa, ligação dos callbacks, dinâmica e ambiente operacional.

| Requisito acadêmico | Componentes | Teste/evidência | Limitação |
|---|---|---|---|
| R01 configuração | `balloon.config` | YAML estrito, rejeição de coordenadas, parâmetros nos summaries | Cenário separado; hipóteses devem acompanhar entrega |
| R02 percepção | detector Q2-02 + worker/inbox | baseline 193, pixels arquivados no probe | Câmera virtual; físico e visibilidade a 5 cm pendentes |
| R03 autonomia | tracking/FSM/controle | 19 cenários, transições, referências e IDs | Somente cinemático |
| R04 distância/60 s | `hold_authorized`, `ContinuousHover` | três holds de desenvolvimento >=60 s; fixture oficial bloqueada/sintética | Envelope/clearance oficial não validados |
| R05 estimação isolada | observações e poses observadas | AST sem import/acesso a truth; análise separada | Sensor sintético não prova precisão real |
| R06 restrições | volume/corredores + guarda de tracks | blocked_path, volume, recuo não verificado | Sem detector geral de obstáculos; não declarar atendimento integral |
| R07 falhas | guardas/recovery/abort/backend | perda, comunicação, energia, cancelamento, timeouts | Bateria/collision são sensores sintéticos; disponibilidade real pendente |
| R08 observabilidade | JSONL/transições/summaries | tracking, alvos, hold, referências, gráficos | Sem painel de voo real |
| R09 reprodução | CLI/config/seed/receita | comandos MANUAL, `run_suite.py`, testes e SHA256 | Necessita artefatos arquivados para probe de pixels |
| P01–P06 reutilização | backend/monitores/planta Q1 | 193 anteriores preservados, 40 PX4 PASS | Q1 física ainda não demonstrada |

Não há comando de voo/armamento SITL ou hardware. Sem alterações Android/DJI,
firmware ou failsafes, sem sudo/limpeza/commit/push. Defaults não assumem espaço
livre, e nenhuma política RTH por GNSS foi adicionada. Oficial/hardware não prontos.
Q2-04 não iniciada.

Caso assíncrono adicional: uma lacuna de telemetria de 0,16 s (limite 0,15 s),
com imagem ainda fresca e sem novo frame nesse tick (limite 0,20 s), reinicia
imediatamente o hold. Não se espera a próxima imagem para invalidar continuidade.


## Q2-04 — aceitação operacional e recuperação temporal

As evidências aceitas são quantitativas e amostradas. Gate A/B histórico fica
em `logs/q2_04_run01/`; a recuperação preservou986 arquivos sem divergências.
As novas tentativas ficam em `logs/q2_04_resume01/`, sem sobrescrever as antigas.

Gate R exige25s e60s passivos, interrupção/recuperação de aquisição, preflight,
relógio operacional contínuo, imagem/pose associadas, zero comandos de voo e
regressão completa. Warmup é separado da janela operacional. A fonte Gazebo
não precisa avançar à taxa1 do host, mas pausas/freshness continuam verificadas.
Os critérios e a decisão de modo temporal antecedem os ensaios de aceitação em
`time_mode_decision.md`. Auditor: `scripts/q2_live_analyze.py --runtime-recovery`.

Regressões da retomada incluem compensação comprovada de1µs no header/offset
de sync, regressão real, protocolo incorreto, offset zerado do filtro, fonte
antiga, perda de sync, pausa, reset, relógio direto, rate0,5, timestamps wire,
guarda host no prestream, limites por tópico, prontidão sem status/pouso e
odometria futura aguardando `/clock`. As guardas de câmera, telemetria,
continuidade e pose sem bracket continuam cobertas pelos testes anteriores.

Também cobrir a fila de fontes antes do clock: timestamp original e instante
RX preservados, ordem por fluxo mantida, expiração150ms e regressão real na
ordem de recepção detectada antes de diferir. A fila não pode transformar
reinício de época em dado válido. Telemetria sem pose/clock retorna INVALID,
sem fonte ou valores inventados, e o shutdown aguarda flags novas após perda
transitória do link sem declarar pouso por timeout ou dado antigo. O guard
de reinício protege a CLI Q2 ativa e rejeita observação de solo antiga.

Gate C-DEV exige3 alvos físicos distintos,5s contínuos por alvo, recuo, pouso e
desarme, com análise independente. Só então C-60S exige60s por alvo e total180s
no relógio Gazebo. Manter bandas/velocidades originais, registrar reinícios e
não somar intervalos separados por perda ou dados repetidos. O coletor de
referência é externo à autonomia; verifica também separação dos não selecionados.

Gate D ocorre após C e investiga envelope completo, hélices, geometria visual
e de colisão, observabilidade curta e orçamento de incerteza. Não autoriza voo
oficial. MAE/RMSE ou máximos amostrais não são garantias de erro absoluto.

Q2-60S-FINAL: `test_q2_origin.py` verifica captura com datum absoluto não nulo,
mediana/conversão Z up, janela insuficiente/antiga, dados inválidos, movimento,
armamento, reset e drift; verifica margem Z só no corredor inicial de decolagem, latch após15cm e limites preservados.
Regressões Q1/PX4, percepção/FSM 3x60 s e watchdogs permanecem na suíte unittest.
Logs dirigidos, suíte host/container e ensaio SITL: `logs/q2_60s_final01/`.
