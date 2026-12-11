# Manual — fundação Python CORE-01

Requer Python 3.10 ou superior com `venv` e `pip`; validado nesta entrega com
Python 3.12.3. Dependência de execução: `PyYAML>=6.0,<7`. Os testes usam
`unittest`, da biblioteca padrão. Não é necessário iniciar Docker, ROS 2,
Gazebo, Android ou conectar uma aeronave.

## Instalação usual

Na raiz do repositório:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
p2-drone --help
p2-drone diagnose
p2-drone validate-config --config configs/square.yaml
p2-drone plan --config configs/square.yaml
p2-drone plan --config configs/square.yaml --frequency 5 --output trajectory.csv
python -m unittest discover -s tests/unit -v
```

A instalação usual requer acesso ao índice de pacotes ou dependências em cache.
Nenhum pacote deve ser instalado globalmente. Os comandos também podem ser
executados sem ativação, usando `.venv/bin/python` e `.venv/bin/p2-drone`.
O YAML é um arquivo de configuração do checkout; não é embutido no pacote.
Ao executar de outra pasta, informe seu caminho absoluto.

## Instalação offline usada nesta entrega

O host já continha PyYAML 6.0.1, setuptools e wheel. Como o índice de pacotes
estava inacessível por DNS, foi utilizado:

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --no-index --no-build-isolation -e .
```

Esse modo compartilha a leitura dos pacotes Python existentes no host e instala
`p2-drone` no ambiente virtual. Não instala nem altera pacotes globais. Requer
que PyYAML e ferramentas de build compatíveis já existam; não é um ambiente
totalmente isolado das bibliotecas do sistema. Em outro computador offline,
prepare previamente um diretório de wheels compatíveis para instalação em um
venv isolado com `pip --no-index --find-links CAMINHO`. Os testes não usam rede.

## Comandos disponíveis

| Comando | Resultado |
|---|---|
| `p2-drone --help` | Uso e comandos futuros identificados |
| `p2-drone diagnose` | Versão Python, executável, ambiente, dependências e backend inerte |
| `p2-drone validate-config --config ARQUIVO` | Validação de esquema, geometria, unidades e parâmetros |
| `p2-drone plan --config ARQUIVO [--frequency HZ] [--output CSV]` | Gerar e resumir segmentos e exportar referências amostradas |
| `p2-drone simulate --config PERFIL --sim-config SIM [--output CSV]` | Acompanhar referência no simulador cinemático offline |
| `p2-drone visualize --config PERFIL --sim-config SIM [--speed N] [--save-figure PNG]` | Simular e visualizar, ou exportar imagem estática |
| `p2-drone visualize --input CSV [--speed N] [--save-figure PNG]` | Reproduzir registro existente |
| `p2-drone mission --backend mock --config PERFIL --sim-config SIM [--mission-config YAML] [--output CSV]` | Executar Q1 em malha fechada cinemática |

Código de saída 0 indica diagnóstico executado, configuração válida ou plano
calculado/exportado; código 2 indica argumento, arquivo, configuração, plano
ou dependência inválidos. O diagnóstico
é informativo e também funciona sem PyYAML, indicando a distribuição ausente.
Esses comandos locais não armam aeronaves; os comandos PX4 SITL com opt-in
explícito estão na seção PX4-01 abaixo.

`plan` gera referências nominais analíticas em memória/CSV; não executa voo.
`simulate` executa um modelo cinemático simplificado e acelerado; `visualize`
mostra e reproduz sem mudar os resultados. `mission` executa a FSM Q1 e verifica
permanências observadas no backend cinemático incremental. `monitor`, `replay`
e `run` continuam comandos futuros; hardware físico continua pendente.
`mission --backend px4` e `px4-smoke` estão disponíveis exclusivamente no SITL.

## Configuração da Questão 1

O perfil inicial estabelece A=(0;0;1,80), B=(1,50;0;1,80),
C=(1,50;1,50;1,80), D=(0;1,50;1,80), em metros. São quatro permanências de
60 s e retorno a A para estabilização e pouso, sem repetir os 60 s.

| Parâmetro proposto | Valor inicial |
|---|---|
| Tolerância horizontal | 0,10 m |
| Tolerância de altitude | 0,08 m |
| Rapidez 3D máxima no pairado | 0,10 m/s |
| Módulo da velocidade vertical máxima no toque | 0,15 m/s |
| Frequência mínima de registro | 10 Hz |
| Lacuna máxima entre amostras | 0,25 s |

São propostas de engenharia, ainda sem aprovação docente comprovada. O parser
valida os parâmetros; não verifica um voo nem mede se a taxa real foi cumprida.
A tolerância horizontal deve ser menor que meia aresta, a de altura menor que
a altitude, a lacuna menor que a permanência e não menor que o período nominal
de registro. Valores positivos são exigidos para todos os limites.

O bloco `planning` da configuração fornece frequência padrão de 10 Hz, duração
de decolagem de 12 s, duração de deslocamento horizontal de 12 s por aresta e
30 s para o pouso. São valores ilustrativos de planejamento matemático, não
parâmetros aprovados para voo real. `--frequency` substitui a frequência para
uma geração. A saída CSV contém tempo relativo, relógio, segmento, posição,
velocidade, aceleração e marcador de permanência nominal. O perfil inicial gera
330 s e quatro permanências nominais totalizando 240 s.

Velocidade/aceleração em deslocamento não têm limites configurados nesta etapa.
O máximo de 0,10 m/s do perfil continua sendo critério proposto para pairado,
não limite de deslocamento. Permanência nominal no plano não significa
permanência contínua verificada por uma máquina de estados ou telemetria.

## Simulação cinemática SIM-01B

Os comandos não iniciam Docker, ROS 2, Gazebo nem equipamento físico. O perfil
curto serve ao desenvolvimento; o oficial conserva os quatro pairados nominais
de 60 s. Ambos usam a mesma geometria, decolagem, deslocamentos e pouso:

```bash
.venv/bin/p2-drone simulate --config configs/square_dev.yaml --sim-config configs/simulation.yaml
.venv/bin/p2-drone simulate --config configs/square.yaml --sim-config configs/simulation.yaml
.venv/bin/p2-drone simulate --config configs/square_dev.yaml --sim-config configs/simulation.yaml --output /tmp/simulation_dev.csv
```

O resultado informa perfil, tempo lógico simulado, tempo computacional, número
de amostras, métricas e seed. O CSV contém referência nominal, estado verdadeiro,
posição observada, erro, aceleração aplicada e marcador de contato com o solo.
Erros/RMSE são calculados no estado verdadeiro nos instantes registrados;
RMSE = raiz da média dos quadrados dos erros euclidianos 3D. Máximos de rapidez e
aceleração são calculados em cada passo interno, não apenas nas linhas CSV.
Tempo computacional varia entre execuções; timestamps lógicos e trajetórias são
reprodutíveis para os mesmos parâmetros/seed. O simulador não usa `sleep`.

Edite `configs/simulation.yaml` para alterar passo (`time_step_s`), frequência
de registro, ganho, limites, posição/velocidade iniciais ou perturbações. A
perturbação externa é uma aceleração constante controlada; ruídos são desvios
padrão Gaussianos independentes aplicados à telemetria simulada. Ative
`perturbations.enabled` e ajuste `seed` para reproduzir uma sequência. Limites e
valores deste YAML são exclusivos do simulador e não aprovados para voo.

Os testes quantitativos verificam a integração por Euler/trapézio com tolerância
absoluta de `1e-12` nas fórmulas unitárias, rapidez horizontal/vertical e
aceleração até os limites configurados mais `1e-12`, solo `z >= 0`, timestamps
estritamente crescentes e igualdade exata entre execuções com a mesma seed. O
RMSE é verificado contra a fórmula aplicada às amostras. Nenhuma meta de erro de
rastreamento é declarada como critério de aceitação de voo.

Este modelo não representa aerodinâmica, atitude, motores ou dinâmica própria do
DJI Mini 4 Pro. Contato com o plano `z=0` é apenas restrição matemática, sem
evidência de pouso seguro. Simulação cinemática, plano matemático, Gazebo/PX4
(X500) e voo real são níveis diferentes de evidência. A suíte completa é
executada por `.venv/bin/python -m unittest discover -s tests/unit -v`.

## Visualização e reprodução SIM-01C

Matplotlib é opcional e não é importado pelos comandos `diagnose`, `plan`,
`simulate` ou `validate-config`. Instale a extra no ambiente virtual:

```bash
.venv/bin/python -m pip install -e '.[visualization]'
```

Para simular e abrir a interface ou selecionar um perfil:

```bash
.venv/bin/p2-drone visualize --config configs/square_dev.yaml --sim-config configs/simulation.yaml
.venv/bin/p2-drone visualize --config configs/square.yaml --sim-config configs/simulation.yaml --speed 10
```

Os controles iniciam/pausam, reiniciam, permitem navegar pelo slider temporal e
selecionar 0.5x, 1x, 2x, 5x, 10x ou 20x (padrão 5x). A velocidade afeta somente
o relógio de apresentação. Os timestamps, amostras e métricas da simulação não
são recalculados ou modificados. Posição, velocidade e erros recebem um cursor
de tempo sincronizado. A janela separa em cores/estilos referência nominal,
estado verdadeiro do simulador e posição observada; o ground truth não representa
telemetria real do DJI.

Para reproduzir um CSV já exportado ou gerar imagem sem display:

```bash
.venv/bin/p2-drone visualize --input /tmp/simulation_dev.csv
.venv/bin/p2-drone visualize --input /tmp/simulation_dev.csv --speed 2
.venv/bin/p2-drone visualize --input /tmp/simulation_dev.csv --save-figure /tmp/simulation.png
```

CSV do SIM-01B preserva seu perfil e timestamp. CSV nominal do SIM-01A também é
aceito: referência disponível é desenhada e estado/erros ausentes aparecem como
indisponíveis, sem substituição por zero. Métricas agregadas são mostradas quando
o dado vem diretamente da execução SIM-01B; o CSV não contém agregados, então a
interface identifica essa ausência. O PNG usa o backend não interativo Agg e
não abre janela.

A inspeção manual da janela requer backend interativo e display gráfico. Em
sessão sem display, use `--save-figure`; controles e relógio ainda são testados
sem janela pela suíte `unittest`. Essa visualização é ferramenta de depuração,
não evidência de segurança, telemetria física ou cumprimento da missão.

## Missão autônoma Q1 — MISSION-01

Não exige instalação adicional nem Matplotlib. A CLI usa `mock` como nome do
backend cinemático incremental; `diagnose` mantém seu backend inerte original.

```bash
.venv/bin/p2-drone mission --backend mock --config configs/square_dev.yaml --sim-config configs/simulation.yaml --output logs/mission_dev.csv
.venv/bin/p2-drone mission --backend mock --config configs/square.yaml --sim-config configs/simulation.yaml --output logs/mission_official.csv
.venv/bin/p2-drone mission --backend mock --config configs/square_dev.yaml --sim-config configs/simulation.yaml --mission-config configs/mission.yaml --cancel-after 14
```

A missão segue TAKEOFF, HOVER A, TRANSIT B, HOVER B, TRANSIT C, HOVER C,
TRANSIT D, HOVER D, RETURN A e LANDING. O tempo de movimento é relativo à entrada
na fase; atingir o tempo nominal não confirma chegada. Após esse tempo a missão
mantém a referência no destino até posição e velocidade observadas satisfazerem
os limites, ou até timeout. O retorno confirma chegada em A antes do pouso, sem
nova permanência completa. O perfil inverso já permitido também é respeitado.

Tolerâncias preservadas do perfil: erro horizontal euclidiano <=0,10 m, erro
vertical absoluto <=0,08 m, rapidez 3D <=0,10 m/s. O intervalo contínuo começa
somente na primeira amostra válida e reinicia em violação, repetição,
invalidade ou lacuna >0,25 s. Dados atuais são exigidos (idade <=0,25 s no
padrão); timestamp da fonte é normalizado ao domínio do consumidor. Verificação
por amostragem a 10 Hz é evidência discreta; não mede o comportamento entre
amostras. Os limites são propostas de engenharia sem aprovação docente.

`configs/mission.yaml` contém cadência 10 Hz, idade máxima 0,25 s, timeout de
telemetria 2 s, preflight 5 s, decolagem 30 s, trânsito/retorno 30 s, permanência
180 s, pouso 60 s, aborto 60 s e limite nominal global 900 s. A confirmação de
aborto tem prazo próprio adicional ao limite global. Ausência temporária de
telemetria interrompe a contagem e mantém a última referência até recuperação
ou timeout. Configurações inválidas são rejeitadas; tolerâncias não são
ampliadas automaticamente. `--mission-config` é opcional; sem ele, esses mesmos
valores são os padrões da aplicação.

O pouso exige posição/velocidade observadas, estado GROUNDED e status fresco de
pouso/contato após o início da fase, com módulo de vz pré-contato <=0,15 m/s.
A velocidade zerada pela restrição do plano z=0 não serve como evidência. O
backend cinemático reporta um sensor virtual ideal de contato e a velocidade
antes do clamp; este sensor não representa dispositivo do DJI. Sem evidência
indispensável, a missão falha por pouso inconclusivo. Pedido aceito não confirma
execução. No aborto, aguarda confirmação da ação segura; se faltar confirmação,
termina FAILED. `ABORTED` não implica que a missão ou o pouso foram concluídos.

`--output` cria o diretório e quatro arquivos:

| Arquivo | Conteúdo |
|---|---|
| CSV indicado | Estado, vértice, tempo lógico/fonte, referência, posição/velocidade observadas, qualidade/idade, erros, tolerâncias, permanência, contato e eventos |
| `CSV.events.csv` | Todas as transições, comandos/ACKs, resets e falhas com motivo e timestamp |
| `CSV.truth.csv` | Ground truth separado e identificado, exclusivo para avaliação |
| `CSV.summary.json` | Resultado, quatro intervalos concluídos, erros máximos de HOVER (incluindo violações), resets, retorno/pouso, vz pré-contato, seed e configurações efetivamente usadas |

Campos desconhecidos ficam vazios nos CSVs ou `null` no JSON. A FSM não recebe
o arquivo nem os objetos de ground truth. Códigos CLI: 0 COMPLETED, 1 FAILED
(inclui resultado inconclusivo), 130 ABORTED confirmado, 2 entrada/arquivo inválido.
Ctrl+C solicita aborto; a simulação continua acelerada para aguardar confirmação.
Tempos lógicos, computação e voo físico são conceitos distintos.

Os comandos `plan`, `simulate` e `visualize` mantêm os contratos SIM-01A/B/C.
Não há visualização nova de missão nesta etapa; examine CSV/eventos/resumo. O
contrato do adaptador PX4 está em `ARCHITECTURE.md`; comandos SITL estão na
seção PX4-01 abaixo.

## Testes seletivos e inspeção

```bash
.venv/bin/python -m unittest discover -s tests/unit -p test_types.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_config.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_clock_backend.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_cli.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_trajectory.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_visualization.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_mission.py -v
git diff --cached --check
git diff --check
git diff --stat
git status --short
```

Os testes da CLI exercitam o entrypoint instalado; instale o pacote antes de
executá-los. Os 60 s no relógio manual são tempo de teste avançado explicitamente,
não evidência de permanência física. A infraestrutura Docker continua descrita
no README e é necessária somente para os procedimentos PX4-01 abaixo.

## PX4-01 — diagnóstico e voo exclusivo SITL

Execute na raiz do repositório, no host. O interpretador e ROS 2 vêm do container;
`scripts/px4_cli.py` acrescenta `src` ao caminho sem instalar pacotes. Não use a
`.venv` do host dentro do container. O diagnóstico é passivo: consulta formatos
DDS e lê telemetria, sem publicar heartbeat, referências ou comandos de voo.

```bash
docker compose up -d simulator
docker compose ps
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh bash -c 'ros2 topic list -t'
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py diagnose --backend px4 --output /workspace/logs/px4_diagnose.json
```

Aguarde a inicialização e `timesync converged: true`; uma tentativa precoce pode
recusar o diagnóstico. Abra o QGroundControl instalado no host e confirme conexão
ao X500 Docker. Nesta configuração, ausência de GCS bloqueia preflight. O diagnóstico
pode retornar 0 por comunicação válida e ainda informar motivos que impedem voo;
consulte `current_readiness_reasons`. Nenhum parâmetro é alterado pelo adaptador.

Em outro terminal, a GUI existente acompanha o mesmo veículo:

```bash
./scripts/gazebo-gui.sh
```

Depois de verificar pousado, desarmado, posição/velocidade válidas e preflight
aprovado, execute o teste independente do percurso acadêmico:

```bash
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py px4-smoke --allow-sitl-flight --altitude 1.0 --output /workspace/logs/px4_smoke.csv
```

O adaptador confirma Docker/PX4_SITL, X500 (`SYS_AUTOSTART=4001`, `SIM_GZ_EN=1`),
executável local, agente XRCE em loopback sincronizado e um único participante
DDS. Recusa dispositivos seriais expostos, tópicos/formatos incompatíveis e
outro publicador de controle. `--allow-sitl-flight` é obrigatório; hardware real
não é suportado. Não execute outra instância PX4 ou outro cliente Offboard.

O teste usa quintico de subida de 12 s até 1 m, confirmação observada de chegada,
3 s contínuos pelo monitor existente, descida de 30 s e transferência a AUTO_LAND
abaixo de 0,15 m observado e referência <=0,10 m. Aguarda pouso detectado e
desarmamento automático. Altura configurável entre 0,3 e 2 m; tolerâncias de
posição/rapidez permanecem as do perfil de desenvolvimento. Este teste não
substitui a missão Q1 de 1,80 m nem suas quatro permanências de 60 s.

Para interromper, use Ctrl+C no terminal da aplicação. SIGINT/SIGTERM solicitam
pouso supervisionado, com espera limitada a 60 s. Perda de comunicação encerra
streaming e reporta ação não confirmada, deixando atuar os failsafes PX4. Não
use `docker compose down` como procedimento de pouso. Depois de pousado e
desarmado, pode encerrar o ambiente com `docker compose stop simulator`.

Comando de percurso de desenvolvimento; executado posteriormente em PX4-02A
com o nome de evidência indicado na seção correspondente:

```bash
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py mission --backend px4 --allow-sitl-flight --config /workspace/configs/square_dev.yaml --mission-config /workspace/configs/mission.yaml --output /workspace/logs/px4_mission_dev.csv
```

`--sim-config` é exclusivo do backend cinemático e desnecessário no PX4. O perfil
oficial continua em `configs/square.yaml`, sem redução das permanências; sua
execução foi validada em PX4-02B, conforme a seção correspondente. A missão PX4 reutiliza `MissionController`.
O smoke reutiliza o mesmo adaptador, `TrajectorySegment`, `TelemetryGuard` e
`ContinuousHover`, sem outro controlador Offboard.

Em `logs/` no host: CSV observado; `.events.csv` da FSM (vazio no smoke, cujos
eventos estão no JSON PX4); `.summary.json`; `.px4.json` com firmware, interfaces,
QoS, origem, frequências, ACKs e estado final; `.telemetry.jsonl` com timestamps
DDS originais, estimativa boot, recebimento, validade, navegação e armamento.
`.truth.csv` contém somente cabeçalho: ground truth Gazebo não é adquirido.
Dados ausentes permanecem vazios/null. Os logs do primeiro voo foram preservados;
use outro nome de saída para evitar sobrescrita. Códigos: 0 concluído e desarmado,
1 falha/inconclusivo, 2 entrada/dependência/ambiente indisponível, 130 cancelamento
com ação confirmada. Limitações geométricas/temporais estão em `ARCHITECTURE.md`.

## PX4-02A — execução validada da versão final

Logs desta etapa usam o diretório novo `logs/px4_02a_run01/`, preservando
`logs/px4_smoke.csv*` da PX4-01. Comandos efetivamente executados no host:

```bash
docker compose ps
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py diagnose --backend px4 --output /workspace/logs/px4_02a_run01/diagnose.json
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py px4-smoke --allow-sitl-flight --altitude 1.0 --output /workspace/logs/px4_02a_run01/smoke.csv
```

O primeiro smoke passou, mas a tentativa seguinte (`square.csv`) foi recusada
antes de armar: após desarmamento automático, o PX4 havia restaurado a seleção
Offboard, cujo heartbeat já estava encerrado. A preparação foi corrigida para
solicitar AUTO_LOITER **somente pousado/desarmado**, com telemetria válida e GCS
conectado. Aguarda ACK, modo confirmado e todas as verificações de preflight
aprovadas antes de capturar a origem, iniciar prestream e pedir armamento.
Nenhum parâmetro/verificação/failsafe é alterado. A correlação dos ACKs também
passou a usar timestamp original crescente, recebimento após o pedido, destino,
comando e atualidade <=0,25 s; isso evita descartar ACK válido por pequeno offset
de sincronização. Esses limites de comunicação não alteram tolerâncias de voo.

A regressão terminou com 155 testes aprovados. Smoke e quadrado foram
executados novamente, preservando todos os arquivos anteriores:

```bash
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py px4-smoke --allow-sitl-flight --altitude 1.0 --output /workspace/logs/px4_02a_run01/smoke_fixed.csv
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py mission --backend px4 --allow-sitl-flight --config /workspace/configs/square_dev.yaml --mission-config /workspace/configs/mission.yaml --output /workspace/logs/px4_02a_run01/square_attempt02.csv
.venv/bin/python -m unittest discover -s tests/unit -v
```

Os nomes acima são os históricos desta execução; ao reproduzir, escolha um novo
diretório para não sobrescrever evidências. O perfil oficial não foi executado.
`smoke_fixed.csv*` identifica a versão corrigida; `square_attempt02.csv*` contém
telemetria, referências, transições e resumo da missão. `analysis.json` confere
independentemente os intervalos creditados de hover, posição, velocidade,
atualidade e lacunas. `previous_evidence.sha256.json` verifica preservação dos
logs PX4-01; `worktree_before.patch` preserva as alterações anteriores à etapa.
Os gráficos reutilizam o leitor CSV e a figura da SIM-01C. Neles, observação
significa posição estimada PX4; nenhum dado de ground truth é fabricado.

A execução do quadrado terminou COMPLETED em 108,702055 s incluindo desarme;
quatro hovers >=5 s, retorno, pouso e desarme confirmados. Máximos em HOVER:
XY 0,060281509 m, Z 0,031152058 m e rapidez 0,052170111 m/s. Nenhum reset ou
amostra inválida; intervalos foram rechecados independentemente no CSV/eventos.
Regressão: 155/155 no host e 39/39 testes direcionados no container ROS.

Análise e gráficos efetivamente gerados no host (Matplotlib já disponível):

```bash
MPLCONFIGDIR=/tmp/p2-px4-02a-mpl .venv/bin/python logs/px4_02a_run01/analyze.py
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh bash -c 'export PYTHONPATH=/workspace/src:$PYTHONPATH; python3 -m unittest discover -s /workspace/tests/unit -p test_px4.py -v'
```

`square_overview.png` reúne XY, trajetória 3D, posição, velocidade observada e
erros relativos à referência publicada. `square_hover_evidence.png` mostra
rapidez, as quatro permanências e seus eventos de conclusão; o evento preserva
o último valor do intervalo no instante em que o CSV já muda de fase. Nenhuma
pausa foi provocada em voo: testes de fonte repetida e lacunas verificam que
essas condições o monitor não credita permanência. O perfil oficial de 60 s
por vértice continua pendente. Próximo gate PX4-02B não iniciado.

## PX4-02B — perfil oficial no Gazebo

Esta execução usa `configs/square.yaml`: altitude nominal 1,80 m, lado 1,50 m,
quatro permanências contínuas >=60 s (total >=240 s), retorno a A sem nova espera,
pouso e desarmamento. Diretório exclusivo: `logs/px4_02b_run01/`. O manifesto
`previous_evidence.sha256.json` verifica todos os arquivos de evidência anteriores.
Comandos efetivamente usados no host:

```bash
docker compose ps
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py diagnose --backend px4 --output /workspace/logs/px4_02b_run01/diagnose.json
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py mission --backend px4 --allow-sitl-flight --config /workspace/configs/square.yaml --mission-config /workspace/configs/mission.yaml --output /workspace/logs/px4_02b_run01/official.csv
```

A primeira preparação terminou antes de armar por `command_ack_timeout`: um ACK
aceito foi descartado porque a sincronização DDS o colocou ~3,2 ms no futuro em
relação ao host. A conversão passou a descontar uma margem fixa conservadora de
20 ms de todos os timestamps de fonte normalizados. Isso aumenta a idade dos
dados, mantendo o limite de 0,25 s; não altera diferenças entre timestamps,
durações contínuas ou tolerâncias de posição/velocidade. Regressão e diagnóstico
passivo validaram a correção antes da nova tentativa. Timestamp DDS original,
recebimento e margem ficam registrados, preservando a rastreabilidade temporal.

```bash
.venv/bin/python -m unittest discover -s tests/unit -v
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py diagnose --backend px4 --output /workspace/logs/px4_02b_run01/diagnose_clock_guard.json
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py mission --backend px4 --allow-sitl-flight --config /workspace/configs/square.yaml --mission-config /workspace/configs/mission.yaml --output /workspace/logs/px4_02b_run01/official_attempt02.csv
```

Esses são nomes históricos; use outro diretório em futuras execuções para
preservá-los. A preparação confirma novamente modo, preflight, armamento e
telemetria. Nenhum parâmetro/failsafe ou requisito oficial foi alterado.

A altura representa o ponto virtual dos pés, relativo à pose observada do
corpo/IMU pousado na captura da origem; não certifica a altura absoluta do corpo
em relação ao piso. A missão usa `host-monotonic` e timestamps de fonte DDS
normalizados, com margem conservadora de 20 ms. São durações no domínio do host;
`/clock` ROS não está disponível. Amostras passivas de `/world/default/clock`
do Gazebo são avaliação temporal independente em uma janela do voo; não são
usadas para contagem e não cobrem a duração integral da missão. A estimativa
boot PX4 recuperada do timesync permanece identificada como estimativa, sem
ser confundida com essas amostras independentes do Gazebo. Não houve
mudança deliberada de velocidade/pausa do simulador. Fonte repetida, desatualizada
ou inválida não pode gerar crédito de hover.

A frequência DDS corresponde às mensagens de posição recebidas (~50 Hz); a
frequência de evidência corresponde às amostras da FSM gravadas no CSV (~10 Hz).
As duas são calculadas separadamente na análise. Velocidade vertical pré-contato
é a última amostra válida anterior à borda do detector de contato; a latência do
detector limita sua interpretação e não certifica a velocidade no impacto exato.

Análise independente e gráficos reutilizam leitor/figura SIM-01C:

```bash
MPLCONFIGDIR=/tmp/p2-px4-02b-mpl .venv/bin/python logs/px4_02b_run01/analyze.py
```

O script reconstrói os intervalos a partir de amostras, eventos, posição,
velocidade, idade e timestamps; confere cada intervalo >=60 s e total >=240 s.
`analysis.json` registra métricas, limites temporais/geométricos e transições.
`official_overview.png` reúne XY, 3D, posição, altitude, erros e velocidades;
`official_hover_evidence.png` mostra continuidade e rapidez; `official_states.png`
mostra estados/transições. CSV/JSONL preservam referências e telemetria completa;
nenhum ground truth é adquirido ou usado para decisão. O manifesto
`implementation_final.sha256.json` identifica código/configurações do voo após
a correção; o manifesto inicial permanece preservado.

Resultado desta execução: COMPLETED, 329.002210 s incluindo desarme,
240.305909 s válidos acumulados. A/B/C/D: A=60.103419 s, B=60.103458 s, C=60.095492 s, D=60.003540 s.
Máximos em HOVER: XY 0.065180331 m,
Z 0.036303449 m, rapidez 0.054383415 m/s;
zero resets, falhas ou amostras inválidas. DDS 50.000152 Hz e registro
FSM 10.000000 Hz são métricas distintas. Retorno, pouso e
desarmamento confirmados. Regressão: 156/156 host e 40/40 no container ROS.
Perfil oficial/tolerâncias preservados. Próximo gate DJI-01 não iniciado.

## Q2-01 — cenário de balões e câmera embarcada, sem voo

Branch `feature/balloon-mission`, base `7bc68fd`. Nenhum comando de armamento,
Offboard ou movimento é necessário nesta etapa. Usar o seletor abaixo para
não manter dois SITLs/Agents nas mesmas portas. Ele verifica ausência de missão
e telemetria atualizada de pouso/desarmamento antes de parar um container;
recusa a troca se não puder confirmar o estado. O Q1 não é recriado/apagado.

### Gerar e selecionar o cenário

Na raiz, com o Docker existente:

```bash
.venv/bin/python scripts/q2_scene.py
.venv/bin/python scripts/q2_sim.py start
```

O serviço adicional vem de `compose.q2.yaml`, perfil `q2`, nome
`p2-q2-simulator`. Reutiliza a imagem local, com GPU já disponível e
OGRE2/EGL headless. O mundo contém x500_0; PX4_GZ_MODEL_NAME conecta o PX4 a
esse modelo, sem criar outro. O mundo padrão Q1 e a imagem não são modificados.
Após editar `configs/balloons.yaml`, regenerar e fazer stop/start para recarregar.
Mundo: `simulation/q2/generated/worlds/q2_balloons.sdf`.

Uma vez por container Q2 novo, instalar só o bridge ausente:

```bash
docker exec p2-q2-simulator bash /workspace/scripts/q2_install_bridge.sh
```

O script usa apt dentro do container, sem sudo, instalação no host ou rebuild.
Nesta sessão os comandos efetivos foram `apt-get update` e
`apt-get install -y --no-install-recommends ros-jazzy-ros-gz-bridge`, registrados
em `q2_apt_update_attempt02.log` e `bridge_install_attempt02.log` dentro de
`logs/q2_01_run01/`. Foram 13 pacotes novos, zero upgrades, 5.935 kB de download,
53,1 MB instalados. O container preserva os pacotes ao parar/iniciar; remover ou
recriar o container exige reinstalar. A imagem `latest` original não foi reconstruída;
seu ID exato e as versões instaladas estão nas evidências.

### Bridge e aquisição

Comandos efetivamente utilizados na captura aprovada:

```bash
docker exec -d p2-q2-simulator bash -c 'exec /workspace/scripts/q2_bridge.sh > /workspace/logs/q2_01_run01/bridge_attempt02.log 2>&1'
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh ros2 topic info -v /q2/camera/image_raw
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/q2_camera.py --duration 25 --output /workspace/logs/q2_01_run01/camera_attempt02
```

São nomes históricos: usar outro diretório/log em novas execuções. O consumidor
recusa saída já existente, valida dados e salva PNGs exclusivos. Não iniciar
um segundo bridge se já houver publisher. Verificar com `ros2 topic info -v`.
O processo deve publicar `sensor_msgs/msg/Image` em `/q2/camera/image_raw`
e `sensor_msgs/msg/CameraInfo` em `/q2/camera/camera_info`, BEST_EFFORT/VOLATILE.
Configuração unidirecional em `configs/q2_bridge.yaml`, sem comandos PX4.
O frame é `q2_camera_optical_frame`; timestamps são Gazebo/simulação e o watchdog
usa tempo monotônico do host. `/clock` também é bridged do mundo Q2.

A configuração inicial é RGB 640×480, 15 Hz e FOV horizontal 1,74 rad.
A taxa real aprovada foi 12,884 Hz de parede, 321 frames numa janela de 25 s,
com lacuna máxima 0,274 s; não afirmar que foram recebidos 15 Hz. Nenhum frame
inválido/repetido ou timeout nessa janela. Intrínsecos/extrínsecos e limitações
estão em ARCHITECTURE.md e nos JSONs de câmera/referência. Não há detecção,
estimação de distância, aproximação nem contagem de hover Q2 nesta etapa.

Para visualizar as imagens sem OpenCV ou ROS no host:

```bash
python3 -m http.server 8080 --bind 127.0.0.1 --directory logs/q2_01_run01/camera_attempt02
# Em outro terminal:
xdg-open http://127.0.0.1:8080/
```

`index.html` mostra o último snapshot e se atualiza a cada 2 s; a cadência dos
snapshots é `--save-interval` (5 s por padrão), distinta da recepção da câmera.
Para visualizar aquisição contínua, executar o consumidor com `--duration 3600
--save-interval 1` em diretório **novo** e servir esse diretório. PNGs preservam
RGB real recebido; o navegador não reexecuta o simulador. Abrir diretamente
`logs/q2_01_run01/camera_attempt02/frame_000001.png` também permite ver as três cores.

### Gazebo e QGroundControl

Para abrir a GUI no mundo já ativo, preservar e usar o script NVIDIA existente:

```bash
./scripts/gazebo-gui.sh
```

Ele requer sessão X11/DISPLAY/xauth conforme o procedimento anterior. O servidor
Q2 tem o mesmo hostname/partição padrão que a GUI existente. A GUI não é a
fonte de percepção: o consumidor lê somente a câmera fixa no X500.
Para supervisão opcional do SITL com o QGroundControl já instalado:

```bash
"$HOME/Downloads/QGroundControl-x86_64.AppImage"
```

Conectar à instância local via UDP 14550 (autoconexão UDP ou Comm Links → UDP),
confirmando X500/sistema 1. Não armar nem acionar voo. Nesta validação o GCS
estava ausente; isso não impediu as imagens e nenhuma verificação foi desativada.
O aplicativo não foi aberto automaticamente.

### Referência independente, falhas e reprodução da análise

Comando efetivamente usado, somente leitura do Gazebo:

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/q2_reference.py --output /workspace/logs/q2_01_run01/reference_final.json
```

Não sobrescrever a saída; escolher nome novo. Esse coletor separado registra
pose ENU do modelo, origem/orientação de base_link, extrínsecos reais, balões e
geometrias/proxies de colisão incluindo hélices. Nunca fornecer o JSON, poses
Gazebo ou configuração de posições dos balões à percepção/seleção/controle.
A distância exigida é superfície↔envelope completo, diferente de centros ou
câmera↔centro. O proxy X500 não certifica superfície completa/5 cm nem Mini 4 Pro.

Ensaio de interrupção efetivamente realizado, sem parar o simulador:

```bash
# Iniciar em um terminal:
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/q2_camera.py --duration 8 --timeout 1 --output /workspace/logs/q2_01_run01/interruption
# Durante a captura, em outro terminal, parar só o bridge:
docker exec p2-q2-simulator bash -c 'sleep 3; pkill -TERM -f "^/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge "'
# Restaurar após encerrar o ensaio:
docker exec -d p2-q2-simulator bash -c 'exec /workspace/scripts/q2_bridge.sh > /workspace/logs/q2_01_run01/bridge_recovery.log 2>&1'
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/q2_camera.py --duration 3 --output /workspace/logs/q2_01_run01/recovery
```

Interrupção: exit2, uma perda detectada; recuperação: exit0 e 37 frames.
A ausência inicial de publisher também gerou timeout, com evidência preservada
em `camera/`. Falhas iniciais de model.config e ambiente ROS foram corrigidas,
sem mudança de parâmetros PX4 ou limites de missão. Não repetir os nomes desses
arquivos/diretórios; os comandos identificam exatamente o ensaio histórico.

```bash
.venv/bin/python -m unittest discover -s tests/unit -v
MPLCONFIGDIR=/tmp/p2-q2-mpl .venv/bin/python logs/q2_01_run01/analyze.py
```

Resultado: 168 testes (156 anteriores +12 novos). A análise offline verifica
frames/tempos/calibração, interrupção/recuperação, referência e as 111 evidências
anteriores; gera analysis.json e stream_timing.png. O código não importa
análise nem ground truth no caminho da imagem. A análise pode ser refeita nos
próprios registros; não se deve sobrescrever os registros adquiridos.

### Voltar ao Q1 ou parar

```bash
# Parar Q2 preservando seu container/pacotes:
.venv/bin/python scripts/q2_sim.py stop
# Parar Q2 e reabrir o Q1 existente, após as verificações passivas:
.venv/bin/python scripts/q2_sim.py q1
```

A troca não inicia uma missão. O SDF Q1 foi comparado byte a byte e os arquivos
Compose/GUI/PX4/FSM/configs Q1 permanecem inalterados. Nenhum voo foi repetido.
O estado final desta etapa deixa Q2 ativo, desarmado, com bridge restaurado,
e Q1 parado/preservado. Próximo gate Q2-02 não iniciado.

## Q2-02 — percepção RGB, inspeção e avaliação sem voo

Requer o Q2 já ativo com câmera e bridge da seção Q2-01. QGroundControl não é
necessário para estas assinaturas; não armar. Os comandos abaixo não controlam
a aeronave. Evidências desta execução estão em `logs/q2_02_run01`; para nova
execução escolher diretório **novo** (as ferramentas recusam sobrescrita).

Ambiente de visão separado, sem alterar `.venv`/núcleo Q1:

```bash
python3 -m venv .venv-vision
.venv-vision/bin/python -m pip install -e '.[vision,visualization]'
.venv-vision/bin/python -m pip check
```

Nesta sessão os primeiros downloads pip de OpenCV vieram truncados e foram
recusados por SHA256. Baixaram-se os wheels oficiais com curl e verificaram-se os
hashes do JSON PyPI, mantendo as verificações. A instalação efetivamente utilizada:

```bash
.venv-vision/bin/pip install --no-index --find-links /tmp/q2-vision-wheels opencv-python-headless==4.11.0.86 numpy==1.26.4 PyYAML==6.0.3
.venv-vision/bin/pip install --no-cache-dir numpy==1.26.4 matplotlib==3.10.8
.venv-vision/bin/pip install --no-deps -e .
.venv-vision/bin/pip freeze > logs/q2_02_run01/vision_requirements.txt
```

Wheels `/tmp` são auxiliares da sessão; hashes oficiais/instalação e versões
estão nas evidências. A resolução inicial de Matplotlib sem fixar NumPy foi
interrompida antes da instalação; NumPy final permaneceu 1.26.4. Para reprodução
futura, o extra `vision` fixa NumPy e o comando explícito acima fixa Matplotlib.
Não desabilitar hashes nem instalar com sudo.

Aquisição/percepção real utilizada (a venv compartilhada é compatível com o
Python 3.12/Ubuntu 24.04 do container):

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_perception.py --duration 25 --output /workspace/logs/q2_02_run01/live01
```

Só assina Image, CameraInfo e `/clock`, com QoS sensor BEST_EFFORT. Usa
`configs/perception.yaml`, não `configs/balloons.yaml`. Saídas: `observations.jsonl`
(todos os frames processados), calibração efetiva, configuração/hash, resumo,
originais/anotadas/máscaras por cor a cada 5 s, e `index.html` simples.

```bash
python3 -m http.server 8080 --bind 127.0.0.1 --directory logs/q2_02_run01/live01
# Outro terminal, opcional:
xdg-open http://127.0.0.1:8080/
```

A página mostra original/anotada e atualiza a cada 2 s; snapshots não representam
todos os callbacks. Para inspeção mais frequente usar `--save-interval 1` em outra
captura. Não há janela OpenCV ou servidor da aplicação. Anotações exibem cor,
centro, bbox, distância euclidiana e INVALID; frequência é de processamento local.

Reprodução offline dos cinco PNGs efetivos Q2-01 (conjunto de desenvolvimento):

```bash
.venv-vision/bin/python scripts/q2_perception.py --images logs/q2_01_run01/camera_attempt02 --calibration logs/q2_01_run01/camera_attempt02/summary.json --save-interval 0.001 --output logs/q2_02_run01/archived_development
```

Não interpreta timestamps indexados offline como freshness da câmera ao vivo.

### Laboratório estático e referência independente

O laboratório **move apenas os balões estáticos**, não o X500; isso é manipulação
de teste, não comportamento autônomo. Verifica pose de repouso, limita os IDs,
impede esfera abaixo do piso e restaura posições em `finally`. Não interromper
abruptamente o processo; em caso de falha consultar `restoration.json` e comparar
`original_reference.json`/`restored_reference.json`. Nunca usar estes JSONs como
entrada da percepção ou controle.

Comandos efetivamente utilizados:

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/q2_reference.py --output /workspace/logs/q2_02_run01/reference_initial.json
# Captura live01 acima, seguida de referência final:
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/q2_reference.py --output /workspace/logs/q2_02_run01/reference_live_end.json
sha256sum configs/perception.yaml > logs/q2_02_run01/holdout_config.sha256
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_lab.py --output /workspace/logs/q2_02_run01/lab_holdout --duration 3
# O primeiro bloco bloqueou uma pose abaixo do piso e restaurou a cena.
# Após corrigir somente a pose planejada, retomar os seis casos não adquiridos:
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_lab.py --output /workspace/logs/q2_02_run01/lab_holdout02 --duration 3 --start-index 4
```

Na versão final, uma reprodução nova usa `--start-index 0` (padrão) para os dez
casos já corrigidos, em diretório novo `lab_holdout...`. O analisador aceita
blocos `lab_holdout*`, ignora casos sem aquisição concluída e verifica todos os
retornos de cena. O plano/hash é salvo **antes** das imagens; limiares não foram
ajustados ao holdout. Verde/azul são afastados do campo para isolar `red_01`.
As poses reais independentes antes/depois devem conter todos os timestamps de
imagem e permanecer estáveis (tolerância 1 µm). Essa associação é válida para o
laboratório estático; não constitui sincronização/tracking para voo dinâmico.

### Falha de stream e recuperação

```bash
# Terminal 1:
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_perception.py --duration 8 --save-interval 2 --output /workspace/logs/q2_02_run01/interruption
# Durante a captura, terminal 2 (somente o bridge):
docker exec p2-q2-simulator bash -c 'sleep 3; pkill -TERM -f "^/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge "'
# Depois do ensaio:
docker exec -d p2-q2-simulator bash -c 'exec /workspace/scripts/q2_bridge.sh > /workspace/logs/q2_02_run01/bridge_recovery.log 2>&1'
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_perception.py --duration 4 --output /workspace/logs/q2_02_run01/recovery
```

Interrupção esperada: exit2 e evento `stream_timeout`; recuperação: exit0,
42 frames válidos e três cores. Frames repetidos/antigos são rejeitados sem
posição; relógio parado não produz validade ou permanência. O watchdog usa
parede monotônica. Nenhuma lógica de permanência Q2 foi implementada.

### Análise e testes

```bash
MPLCONFIGDIR=/tmp/p2-q2-02-mpl .venv-vision/bin/python scripts/q2_analyze.py --evidence logs/q2_02_run01 --output logs/q2_02_run01/evaluation_verified
.venv-vision/bin/python -m unittest discover -s tests/unit -p test_balloon_perception.py -v
MPLCONFIGDIR=/tmp/p2-q2-02-tests .venv-vision/bin/python -m unittest discover -s tests/unit -v
# Confirmação do ambiente mínimo Q1 (pula os testes opcionais de visão):
.venv/bin/python -m unittest discover -s tests/unit -v
```

Resultado: 193 testes aprovados na venv de visão, incluindo os 168 existentes;
25 testes novos. JSON independente com MAE/RMSE/máximo/viés por eixo, distância,
posição e discrepância entre proxies; JSONL de pares temporalmente associados e
`errors_by_distance.png`. As execuções intermediárias `evaluation01`/`02` foram
preservadas; `evaluation_verified` é o resultado completo, incluindo interrupção,
recuperação e restauração dos dois blocos.

Clearance acadêmico continua indisponível/não certificado: caixa assumida da
percepção e colisões/cilindros da referência não representam comprovadamente a
superfície completa. Não fornecer precisão de 5 cm a partir de erro entre proxies.
A detecção é válida para as condições simuladas testadas; raio real desconhecido,
oclusão disfarçada, iluminação/calibração diferentes e alvo recortado limitam o
método. Nenhuma aproximação ou voo físico foi autorizado. Q2-03 não iniciada.

## Q2-03 — missão visual em malha fechada cinemática

**Sem voo PX4/Gazebo ou físico.** A CLI desta etapa não abre ROS nem oferece
backend de voo. Reutiliza a venv existente da Q2-02; nenhuma dependência foi
instalada. Executar da raiz do repositório. Usar sempre saídas novas: as
ferramentas recusam sobrescrita. As evidências autoritativas estão em
`logs/q2_03_run01/accepted_runs/` e `analysis_final/`.

```bash
# Um balão, permanência reduzida de desenvolvimento:
.venv-vision/bin/python scripts/q2_mission.py --scenario single --output logs/q2_03_run01/single_first
# Três balões, >=60 s por alvo, ainda no perfil conservador:
.venv-vision/bin/python scripts/q2_mission.py --scenario three --hold 60 --output logs/q2_03_example_new
# Cancelamento observado/confirmado; Ctrl-C ou SIGTERM também solicitam cancelamento:
.venv-vision/bin/python scripts/q2_mission.py --scenario single --cancel-after 15 --output logs/q2_03_run01/operator_cli_cancel
```

O primeiro e o terceiro comandos foram efetivamente utilizados nesta sessão.
O segundo é reprodução equivalente do caso `development_60`, adquirido na suíte
abaixo. Não repetir os nomes já existentes. O cancelamento terminou ABORTED,
zero visitas e pouso/desarme virtuais confirmados; exit2 indica encerramento sem
conclusão de missão. O estado COMPLETED é reservado à missão concluída.

Configuração `configs/balloon_mission.yaml`: cores desejadas, quantidade de alvos,
altitude relativa, busca por yaw, limites espaciais, ganhos, saturações,
tracking/freshness, recuperação, recuo, timeouts e os dois perfis. Não adicionar
coordenadas dos balões: o loader estrito as rejeita. A montagem da câmera deve
concordar com `configs/perception.yaml`. Configuração de cenário só existe no
módulo de testes `simulation.balloon_mission`; não é acessível pela porta da FSM.

Desenvolvimento usa clearance **proxy** 0,90 m, banda [0,65;1,15] m, sem cumprir
R04. `--hold` só altera a duração desse perfil; `--hold 60` não o torna oficial.
Busca é yaw limitado, sem translação exploratória. Uma visita completa exige
permanência e recuo antes de selecionar outro ID. Cor não é identidade.

```bash
# Contrato oficial bloqueado antes de qualquer comando, saída esperada FAILED:
.venv-vision/bin/python scripts/q2_mission.py --profile official --scenario single --output logs/q2_03_official_blocked_new
# Somente fixture cinemática da lógica de 0<d<=0.05/60 s:
.venv-vision/bin/python scripts/q2_mission.py --profile official --official-logic-test --scenario single --output logs/q2_03_official_logic_new
```

Esses dois casos foram adquiridos pela suíte com os mesmos parâmetros. A fixture
informa clearance artificial certificado para testar a lógica. A distância
geométrica proxy real do laboratório permanece ~0,90 m. Nenhum desses resultados
valida geometria de 5 cm, voo Gazebo ou hardware. A flag é aceita somente junto
a `--profile official` e a porta cinemática; o gate não permite voo oficial.

### Suíte e evidências quantitativas

Comandos efetivamente utilizados, sem espera de tempo real e sem comandos de voo:

```bash
sha256sum configs/balloon_mission.yaml > logs/q2_03_run01/validated_config.sha256
.venv-vision/bin/python logs/q2_03_run01/run_suite.py logs/q2_03_run01/accepted_runs
MPLCONFIGDIR=/tmp/p2-q2-03-plots .venv-vision/bin/python scripts/q2_mission_analyze.py --evidence logs/q2_03_run01 --runs-dir accepted_runs --output logs/q2_03_run01/analysis_final
MPLCONFIGDIR=/tmp/p2-q2-03-final .venv-vision/bin/python -m unittest discover -s tests/unit -v
MPLCONFIGDIR=/tmp/p2-q2-03-minimal .venv/bin/python -m unittest discover -s tests/unit -v
```

`run_suite.py` está preservado como receita exata nas evidências; recebe diretório
novo e executa os 19 casos, incluindo três permanências de 60 s. Para repetir,
escolher outro diretório, informar seu nome em `--runs-dir` e outra saída de análise.
Os blocos anteriores `development/`, `final_runs/`, `verified_runs/` e análises
intermediárias ficam preservados para auditoria. `accepted_runs` incorpora pose
com atitude explícita, montagem injetada e frenagem por última pose válida na
perda de telemetria. Nenhuma tolerância foi ampliada para obter aprovação.

Cada caso salva `summary.json`, `transitions.json`, `mission.jsonl` (observações,
tracking, referências, telemetria, hover, eventos) e `reference_truth.jsonl`,
reservado exclusivamente à análise. A análise reconta intervalos pela fonte,
verifica dados/identidade/banda/rapidez e associa o alvo físico independentemente.
Gera JSON consolidado, trajetória XY/3D, permanências e recuperação por perda.

O relógio dos ensaios é `mission-kinematic`, `ManualClock` da planta em segundos;
controle/telemetria a 20 Hz e câmera sintética a 10 Hz. A execução é acelerada:
277,05 s lógicos não significam 277,05 s de parede ou voo real. Ticks sem imagem
nova não acrescentam permanência; observações explicitamente repetidas/antigas,
perda, ambiguidade, colisão ou telemetria interrompida reiniciam a contagem.

### Inicialização passiva e integração preparada

Diagnóstico **somente passivo** efetivamente executado no container existente:

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py diagnose --backend px4 --output /workspace/logs/q2_03_run01/px4_passive_diagnose.json
# Interface visual/PX4, apenas transporte em memória:
.venv-vision/bin/python scripts/q2_integration_check.py --output logs/q2_03_run01/px4_interface_memory.json
```

O diagnóstico real observou pousado/desarmado, telemetria ~49,88 Hz e zero eventos
de comando. GCS/preflight ausentes não foram contornados. O probe de memória
publicou 20 referências e 20 heartbeats em memória, zero comandos de voo; não
substitui teste real do yaw ou Offboard. `camera_packet_integration.json` comprova
pixels arquivados Q2-02→detector→mailbox/clock/pose de fixture→tracking→referência
em memória, com as três cores. Não é sincronização de câmera e pose ao vivo.

A futura Q2-04 deve conectar callbacks Image/CameraInfo existentes ao
`DetectorWorker`, enviar frames à `ObservationInbox`, alimentar `PoseBuffer` com
posição/atitude observadas e validar continuamente `ImageClockMapping` antes de
chamar `align_frame`/`BalloonMission.tick`. Usar `VisualPX4Backend` sobre o mesmo
`RosTransport` e heartbeat; não chamar OpenCV sob seu lock. Mapear câmera-Gazebo
para host/PX4 por offset não validado é proibido. Roll/pitch ausentes não devem
virar zero; a exceção de nível é exclusiva do laboratório atestado.

Forma **proposta, ainda não implementada nem executável**, para o gate futuro:
`python scripts/q2_mission.py --backend px4 --profile development --allow-sitl-flight ...`.
Não executar: a CLI atual rejeita essas opções. A Q2-04 deverá definir a entrada
operacional após validar clocks, atitude, espaço controlado, resposta dinâmica e
supervisão. Nenhum comando de voo Q2 foi publicado ao SITL ou hardware nesta etapa.

Não declarar prontidão oficial/real: faltam envelope externo completo, referência
independente, incerteza e observabilidade em 0–5 cm, controle/latência e margem
contra contato. Não há percepção geral de obstáculos. `SafetyContext` bloqueia
espaço/corredores não verificados; ausência de detecção não os certifica. Energia
não observável fica explícita. Saturação de referência (0,18 m/s) é distinta da
resposta da planta (~0,203 m/s fora do HOLD), que deverá ser medida/limitada no
PX4 antes do voo. Nenhuma integração Android/DJI foi alterada. Q2-04 não iniciada.


## Q2-04 — execução operacional e retomada

Este bloco substitui a indicação histórica de CLI não implementada. A CLI
`q2_mission.py --backend px4` existe e usa exclusivamente o container SITL
verificado. As evidências novas devem usar pasta ainda inexistente.

A restauração usa o container existente e a bridge instalada:

```bash
.venv/bin/python scripts/q2_sim.py start
docker exec -d p2-q2-simulator bash -c 'exec /workspace/scripts/q2_bridge.sh > /workspace/logs/NEW_RUN/bridge.log 2>&1'
./scripts/gazebo-gui.sh
/home/edutrips/Downloads/QGroundControl-x86_64.AppImage
```

Criar `logs/NEW_RUN/` antes e consultar os processos: não iniciar outra bridge,
GUI, PX4 ou Agent se já estiverem ativos. Q1 deve permanecer parado. A GUI usa
container separado com a mesma imagem, X11/xauth e NVIDIA, ligado ao servidor Q2.
Não instalar `gz-gui8` por inferência de nome: nesta máquina já há `libgz-gui8`.

O container Q2 deve usar `UXRCE_DDS_SYNCT=0`, clock único Gazebo. A mudança foi
aplicada somente após confirmar pouso/desarmamento; reiniciou-se apenas o
cliente DDS com os comandos abaixo, sem alterar failsafes:

```bash
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-param set UXRCE_DDS_SYNCT 0
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-uxrce_dds_client stop
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-uxrce_dds_client start -t udp -h 127.0.0.1 -p 8888
```

Não executar esses comandos durante missão. O default de diagnóstico Q1 segue
esperando SYNCT=1; o runtime Q2 verifica explicitamente SYNCT=0. Se o Gazebo não
iniciar, `scripts/q2_container.sh` inclui `/usr/share/gz` no GZ_CONFIG_PATH.
Não usar Reset Simulation: um reset de época é falha fatal para a integração.

Captura passiva efetivamente executada, sem autorização de armamento:

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_mission.py --backend px4 --passive --config /workspace/configs/balloon_mission.yaml --duration 25 --output /workspace/logs/q2_04_resume01/passive04
.venv-vision/bin/python scripts/q2_live_analyze.py --runtime-recovery --attempt logs/q2_04_resume01/passive04 --output logs/q2_04_resume01/passive04_audit.json
```

Reprodução deve trocar as saídas por nomes novos. Para60s usar `--duration 60` e
`--minimum-duration 60` no auditor. A interrupção passiva aceita
`--drop-images-after 10 --drop-images-duration 2`, com `--interruption` no auditor.
Consultar `gate_r.json` e os relatórios atuais antes de iniciar voo.

Os PNGs original/anotado e `index.html` são snapshots exportados, distintos da
frequência DDS/câmera. Podem ser vistos com `xdg-open` ou servidos por
`python3 -m http.server --directory logs/NEW_RUN/ATTEMPT 8080`. A anotação mostra
contorno/distância proxy e o estado/temporizador da missão. Não é dashboard de
controle nem fonte de dados para a autonomia.

Cancelamento: enviar SIGINT uma vez ao processo exato de `q2_mission.py`; aguardar
a rotina supervisionada de pouso e desarmamento. Não matar PX4/container/Agent
para encerrar uma missão. Confirmar independentemente no PX4:

```bash
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-listener vehicle_status -n 1
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-listener vehicle_land_detected -n 1
```

Após aborto, Offboard pode permanecer selecionado no solo. O caminho existente
`prepare()` restaura Loiter e revalida preflight antes de armar. Nesta retomada
foi também usado `px4-commander mode auto:loiter` somente após guardar evidência
de pouso/desarmamento, para restaurar preflight antes de coleta passiva.

Diagnóstico adicional da retomada: `nvidia-smi` disponível não comprova que a
câmera usa GPU. O Ogre do servidor registrava `GL_RENDERER = llvmpipe` e só
`50_mesa.json` estava presente no container, embora `libEGL_nvidia.so.0` já
existisse. `compose.q2.yaml` agora seleciona `configs/egl_nvidia.json` via
`__EGL_VENDOR_LIBRARY_FILENAMES`. O log depois do reinício confirmou a RTX3050.
Isso seleciona uma biblioteca existente, sem instalar driver ou alterar Q1.
A descoberta por JSON segue a [documentação GLVND da NVIDIA](https://github.com/NVIDIA/libglvnd/blob/master/src/EGL/icd_enumeration.md).

A alteração de ambiente fez `q2_sim.py start` recriar o container. Como previsto
na seção Q2-01, a imagem base não contém o bridge instalado em sua camada
gravável. Foram executados `apt-get update`, dry-run e
`apt-get install -y --no-install-recommends ros-jazzy-ros-gz-bridge` dentro do
Q2; o plano continha13 pacotes novos e zero upgrades/remoções. Os logs ficam
em `logs/q2_04_resume01/bridge_*`. Não há instalação no host ou uso de sudo.
Preferir `q2_sim.py stop` / `start` quando não houver mudança de ambiente,
para conservar os pacotes. O guard de reinício agora também bloqueia enquanto
`q2_mission.py` estiver ativo. Conferir que a bridge iniciou de fato: uma
mensagem de pacote ausente exige restaurar a dependência antes da captura.
Depois de recriar, reaplicar o modo de clock Q2 no solo conforme acima e iniciar
uma única bridge com **novo** caminho de log. Não fechar/abrir GUI durante voo;
escolher o modo gráfico e validar a carga passivamente antes de armar.

## Q2-04-FINAL — entrega do armamento no Q2

O transporte Q2 admite até duas retransmissões do pedido ordinário ARM400,
espaçadas por pelo menos 500 ms e somente enquanto solo, desarme, Offboard,
GCS e links frescos forem observados. O prazo original de ACK permanece em
5 s desde o primeiro envio; ACK aceito e estado armado continuam obrigatórios.
Um ACK de rejeição ou progresso interrompe as retransmissões. `param2=0`
preserva o armamento normal. Esta extensão não modifica o backend Q1.
O diagnóstico, tentativas novas e comandos da demonstração ficam em
`logs/q2_04_final01/`; consultar `progress.md` e o relatório final dessa pasta.

O yaw Q2 utiliza `VisualReference.yaw_rate_rps` (rad/s, horário a partir de
Norte) como feedforward de `TrajectorySetpoint.yawspeed`. Ausência permanece
`None` e se converte em NaN; frenagem envia zero. A taxa já recebe os limites
originais de velocidade e aceleração no controlador visual. O envio apenas
de pequenos incrementos de heading ancorados na pose observada produziu giro
insuficiente para a busca: 0,726 rad em40s no dev02. O default Q1 continua NaN.

Resultado final da etapa: somente3x5s foi aprovado (`dev04`), com RTF solicitado
0,75 e passo físico0,004s, após início limpo guardado. `full60` foi tentado após
aprovação e abortou por Zestimador=-0,030744m, excedendo margemoriginal0,03m.
A base física não mudou nas amostras independentes; reiniciar não garante a
estabilidade da origem. Não ampliar tolerâncias nem reutilizar truth como controle.
A gravação ao vivo/3x60 aguarda solução desse blocker. Comandos efetivamente
exercitados, GUI/câmera/cancelamento/restart e limitações estão em
`logs/q2_04_final01/recording_commands.md`; relatório completo em `report.txt`.
GUI passiva15s passou24/24, mas o voo aceito foi headless. Snapshots anotados
são salvos a cada5sHOST, distintos da câmera15HzSIM e DDSposição37,5HzHOST.

## Q2-60S-FINAL — demonstração conservadora

O perfil `configs/balloon_demo60.yaml` mantém três alvos e os mínimos de
segurança development; usa 60 s contínuos de simulação por alvo, distância
proxy nominal1,20m e banda completa[0,65;1,55]m. O afastamento nominal extra
de0,30m evita aproximação excessiva aos vizinhos durante o HOLD longo;
margem de obstáculo0,15m e distância mínima segura0,55m são preservadas.
Não satisfaz nem certifica a aproximação oficial de 5 cm. O baseline de 5 s
`configs/balloon_mission.yaml` permanece intacto.

A captura Q2 exige janela de 0,8–1 s HOST de posição NED válida, pousado e
desarmado, preflight, velocidade <=0,05 m/s, >=15 amostras, span por eixo <=4 cm,
sem resets/timestamps repetidos e sem gaps >0,15 s. A origem é a mediana por eixo,
fica fixa após captura e transforma NED para NEU com Z positivo para cima.
O Z absoluto do estimador pode ser diferente de zero. Q1 mantém sua captura.

`limits.takeoff_z_margin_m` é opcional (default histórico 0,03 m). Apenas no
perfil development pode chegar a 0,10 m. Aplica-se à borda inferior Z em
PREFLIGHT/TAKEOFF, velocidade <=0,15 m/s, até o primeiro ganho observado de
0,15 m (latch permanente). O detector pode declarar airborne ainda no solo
durante spool-up; por isso a margem de lançamento não depende desse flag.
A origem continua exigindo pousado/desarmado antes do armamento. Outras fases,
subida já observada ou velocidade acima do limite preservam 0,03 m. Referências,
XY, teto, altitude operacional, timeout de decolagem e anticolisão não mudam.
A margem absorve datum relativo inicial; não mede penetração física no piso.
O perfil oficial recusa a configuração relaxada. Resets/freshness permanecem.

Global=600 s SIM; HOLD=180 s SIM por entrada; prazo externo interno=1290 s HOST
(2x global+90, para RTF >=0,5). ACKs, heartbeat e watchdogs curtos não mudam.
O runtime espera até8 s HOST pela janela de origem após restaurar Loiter e antes do prestream Offboard;
não recalibra no ar. Evidências, tutorial manual completo e estado final:
`logs/q2_60s_final01/progress.md`, `report.txt` e `recording_commands.md`.
