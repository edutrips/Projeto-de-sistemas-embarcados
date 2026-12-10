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
Nenhum comando arma aeronaves, inicia voo ou emite comandos a hardware.

`plan` gera referências nominais analíticas em memória/CSV; não executa voo.
`simulate` executa um modelo cinemático simplificado e acelerado; `visualize`
mostra e reproduz sem mudar os resultados. `mission` executa a FSM Q1 e verifica
permanências observadas no backend cinemático incremental. `monitor`, `replay`
e `run` continuam comandos futuros; adaptadores reais continuam pendentes.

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
contrato do próximo adaptador PX4 está em `ARCHITECTURE.md`. A CLI não oferece
backend PX4, ROS ou físico nesta versão.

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
no README original e não é necessária para nenhum procedimento deste manual.
