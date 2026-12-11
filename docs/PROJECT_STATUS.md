# Estado do projeto PSI3442

**Atualizado em 10/12/2026.** O pedido SIM-01B informa prazo final de projeto
em 11/12/2026; o enunciado local também registra entrega em 04/12/2026, já
passada. Não há prorrogação confirmada neste repositório.

## Objetivo e limites de evidência

A Questão 1 requer voo quadrado a 1,80 m, quatro arestas de 1,50 m, quatro
permanências físicas contínuas de ao menos 60 s, retorno e pouso medido. A
Questão 2 requer detecção/acompanhamento de balões, distância com incerteza,
supervisão e voo. Nenhum dos requisitos de voo está demonstrado pelo software
Python descrito aqui. Os critérios propostos seguem sem aprovação docente
comprovada. A infraestrutura Gazebo/PX4 existente simula um X500, não o DJI Mini
4 Pro.

## Marcos

| Marco | Estado e evidência |
|---|---|
| ENV-00 | Infraestrutura Docker, PX4 SITL, Gazebo Harmonic e ROS 2; histórico local registra leitura de telemetria e comandos manuais no simulador X500 |
| CORE-01 | Concluída: contratos, configuração estrita, relógio, backend mock e CLI; relatório local registra 48 testes aprovados |
| SIM-01A | Concluída: gerador quintico, amostragem e CLI `plan`; 66 testes anteriores preservados |
| SIM-01B | Concluída: seguidor cinemático, execução acelerada, perturbações, métricas, CSV, perfis dev/oficial e documentação |
| SIM-01C | Implementada: playback imutável, GUI Matplotlib opcional, CSV SIM-01A/B e exportação PNG headless; smoke de janela não disponível nesta sessão |
| MISSION-01 | FSM Q1 concluída no backend cinemático incremental, com permanências observadas, falhas essenciais e logs separados |
| PX4-01 | Adaptador ROS 2/Offboard implementado; smoke SITL concluído com pouso e desarmamento; percurso quadrado completo pendente |
| PX4-02A | PASS: versão final validada em smoke e quadrado de desenvolvimento executado no Gazebo, com quatro permanências válidas, retorno, pouso e desarmamento |
| PX4-02B | PASS: perfil oficial executado no Gazebo, quatro intervalos >=60 s e total >=240 s, retorno, pouso e desarme confirmados |
| Q2-01 | PASS: mundo separado com X500/câmera frontal e três cores; 321 frames RGB em janela de 25 s; ausência/interrupção/recuperação verificadas sem voo |
| Q2-02 | PASS para percepção: OpenCV/HSV, esfera calibrada, contrato FLU; 313 frames/25 s, referência estática independente e 193 testes; aproximação/5 cm pendentes |
| Q2-03 | PASS_FSM: tracking e FSM visual; 19 cenários cinemáticos, três permanências >=60 s no perfil conservador; sem voo e oficial bloqueado |
| Voo real | Pendente: integração, critérios aprovados e evidência física |

## SIM-01B — parâmetros e resultados observados

O modelo recebe posição/velocidade observadas para calcular aceleração, aplica
limites de rapidez XY, rapidez Z e aceleração 3D, integra velocidade por Euler e
posição pelo trapézio e restringe o plano z=0. O estado verdadeiro permanece
separado da telemetria com ruído opcional. `ManualClock` avança sem `sleep`.
Métricas de erro usam estado verdadeiro nos instantes registrados; máximos de
rapidez/aceleração percorrem todos os passos internos. Os limites em
`configs/simulation.yaml` são didáticos do modelo, não parâmetros de voo.

Execuções completas em 10/12/2026, seed 42, perturbações desativadas:

| Perfil | Permanência nominal | Duração | Amostras | Tempo computacional observado | RMSE 3D | Erro horizontal máximo | Erro vertical máximo | Erro final |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `P1-dev-01` (`development`) | 4 × 5 s | 110 s | 1101 | 0,237627 s* | 0,000325867 m | 0,000585757 m | 0,000702909 m | 0,000000000 m |
| `P1-proposta-01` (`official`) | 4 × 60 s | 330 s | 3301 | 0,548862 s* | 0,000188196 m | 0,000585757 m | 0,000702909 m | 0,000000000 m |

*Uma execução observada após a alteração das métricas; é informativo, não
benchmark estável. O tempo de CPU varia por máquina e execução. A configuração,
amostragem, seed e métricas de erro foram iguais. Simulação oficial não comprova
60 s de pareamento contínuo ou pouso seguro.

## Testes e reprodução

Teste completo:

```bash
.venv/bin/python -m unittest discover -s tests/unit -v
```

Baseline MISSION-01 confirmado: checkpoint `db818f9`, branch
`feature/simulation-mission`, 87 testes anteriores. Suíte MISSION-01: 116 testes
aprovados, zero falhas (inclui baseline). Critérios numéricos estão em
`docs/TEST_PLAN.md`; perfis reproduzíveis e CSV no manual. Reproduza os perfis:

```bash
.venv/bin/p2-drone simulate --config configs/square_dev.yaml --sim-config configs/simulation.yaml --output /tmp/simulation_dev.csv
.venv/bin/p2-drone simulate --config configs/square.yaml --sim-config configs/simulation.yaml --output /tmp/simulation_official.csv
```

## Arquitetura e branches

O pacote Python funciona sem iniciar Docker/ROS 2/Gazebo. `plan` produz apenas
referência matemática; `simulate` executa um modelo cinemático simplificado.
`visualize` exibe trajetória 3D/XY e diagnósticos, controla apresentação temporal
ou salva PNG. O playback não modifica os dados nem reproduz a dinâmica. Não há
aerodinâmica, atitude, modelo de motores ou adaptador físico. A FSM e o monitor
de permanência agora estão em `mission/` e consomem somente observações/status. Contato simulado com o solo não prova pouso.

SIM-01C foi testada em modo headless, incluindo PNG gerado pelo backend Agg, e
ambos os perfis passaram pela CLI com exportação estática. A tentativa de abrir
a janela caiu para backend `Agg`, sem interface interativa utilizável nesta
sessão; a inspeção manual dos controles permanece pendente. Testes automatizados
não exigem janela.

A extra `.[visualization]` está instalada somente em `.venv` (Matplotlib 3.11.2
e kiwisolver 1.5.1); nenhum pacote global foi alterado. O módulo gráfico continua
opcional para instalação limpa e os comandos anteriores não o importam.

Estratégia prevista; as branches abaixo serão criadas pelo usuário conforme a
necessidade, sem criação automática por este trabalho:

| Branch | Escopo planejado |
|---|---|
| `main` | Versões estáveis e validadas |
| `feature/simulation-mission` | Simulação Python e lógica de missão |
| `feature/px4-adapter` | Integração ROS 2 e Gazebo / X500 |
| `feature/dji-android` | Aplicativo Android e DJI SDK |
| `feature/balloon-mission` | Infraestrutura visual Q2-01; percepção/missão em etapas posteriores |
| `integration/flight` | Integração dos componentes quando necessária |

O desenvolvimento Android deve partir de uma base comum com contratos de
telemetria e comandos; o SDK e a compatibilidade do controle remoto ainda
precisam de verificação. Preservar `AGENTS.md`.

## Pendências e próximos passos

- Próximo gate desta branch: Q2-02, somente mediante solicitação futura.
  Preservar a aquisição Q2-01 e as evidências PX4-02B. Integração DJI pertence
  à branch separada `feature/dji-adapter`; hardware real segue sem validação aqui.
- Definir, aprovar e congelar limites antes de qualquer integração física.
- Validar separadamente interface Android/DJI; não presumir compatibilidade.
- Percepção/missão autônoma Q2, testes físicos e evidências de voo permanecem pendentes.

Não foram implementados comandos para hardware físico. PX4-01 usa ROS 2 e
Gazebo existentes sem alterar Compose/imagem, parâmetros de segurança ou Android.


## MISSION-01 — resultados e transferência

Enunciado `P2_PSI3442_2026_v2_5.docx` lido somente para confirmar P01–P06:
quatro vértices, 60 s contínuos, retorno sem segunda permanência, pouso suave
com evidência e critérios propostos antes do ensaio. Documentos acadêmicos,
Docker/ROS/Gazebo e GUI foram preservados. Nenhuma dependência foi instalada.

As duas execuções CLI `mission --backend mock` completaram em malha fechada;
`mock` nesta CLI corresponde a `simulation.backend.KinematicBackend`. O backend
inerte original de diagnose não foi modificado. `MissionBackend` estende a porta
CORE-01 apenas com `send_reference` e `mission_status`; estado real interno fica
no registrador externo, separado em `.truth.csv`. O modelo matemático SIM-01B é
reutilizado, com vz pré-contato adicionada antes da restrição do solo.

| Medida observada (seed 42, sem perturbações) | Desenvolvimento | Oficial |
|---|---:|---:|
| Resultado cinemático | COMPLETED | COMPLETED |
| Tempo lógico total | 110,5 s | 330,6 s |
| Tempo computacional desta execução | 0,193802 s | 0,675899 s |
| Permanência A | 5,1 s | 60,1 s |
| Permanência B | 5,0 s | 60,0 s |
| Permanência C | 5,0 s | 60,0 s |
| Permanência D | 5,1 s | 60,1 s |
| Reinícios | 0 | 0 |
| Máximo erro XY em HOVER | 0,000173768 m | 0,000173768 m |
| Máximo erro Z em HOVER | 0,000168131 m | 0,000168131 m |
| vz pré-contato | -0,000229737 m/s | -0,000229737 m/s |
| Retorno / pouso confirmados | Sim / Sim | Sim / Sim |
| Registros observados | 1106 | 3307 |

Pequenos acréscimos na duração resultam da confirmação discreta a 10 Hz, da
primeira amostra válida e do arredondamento do tempo lógico. Não há ajuste
retrospectivo de limites nem exigência de coincidir com a trajetória nominal.
Continuidade é amostrada; sensor de contato é virtual ideal, não dispositivo
físico. O perfil de desenvolvimento não cumpre o requisito oficial. O oficial
cumpre os intervalos no modelo cinemático, sem aprovar Gazebo ou voo real.

Ensaios essenciais passaram: reinícios por posição/altura/rapidez, lacuna,
invalidade e repetição; perda temporária recupera e perda persistente aborta;
timestamp regressivo aborta; destino inalcançável não avança; cancelamento
aguarda confirmação; aborto sem confirmação termina FAILED; sem vz pré-contato
não conclui pouso; toque acima do limite falha; comandos rejeitados e falhas de
leitura/planta não deixam execução infinita. Mesma seed preserva amostras/eventos.

Reprodução, sem Docker/ROS/GUI:

```bash
.venv/bin/python -m unittest discover -s tests/unit -v
.venv/bin/p2-drone mission --backend mock --config configs/square_dev.yaml --sim-config configs/simulation.yaml --output logs/mission_dev.csv
.venv/bin/p2-drone mission --backend mock --config configs/square.yaml --sim-config configs/simulation.yaml --output logs/mission_official.csv
```

Os CSVs foram conferidos em `/tmp/mission_dev.csv` e `/tmp/mission_official.csv`:
timestamps crescentes, quatro eventos `hover_complete`, resultado final e
observações separados dos sidecars de eventos, parâmetros/resumo e ground truth.
Tempos computacionais variam e não são evidência de tempo físico. As tolerâncias
permanecem propostas de engenharia sem aprovação docente.

## PX4-01 — conclusão e evidências

Branch `feature/px4-adapter`; baseline solicitado `5519c06`. A retomada encontrou
o checkpoint já existente `88640e8` (implementação e primeiro voo preservados).
Nenhum commit/push foi realizado pelo agente. Documentos acadêmicos e o arquivo
`roadmap.txt` permaneceram intocados. Não foram criadas branches ou instalados
pacotes. Nenhuma alteração de Compose ou reconstrução de imagem.

Infraestrutura efetivamente verificada: Docker `p2-simulator`, X500, Gazebo
Harmonic, ROS 2 Jazzy, um PX4 e um MicroXRCEAgent UDP/8888, domínio 0, host network.
Firmware 1.18.0 main, hash `61907962c9220437ec01a98fa26bfbf5cbb254b5`,
`PX4_SITL`, `SYS_AUTOSTART=4001`, `SIM_GZ_EN=1`. Oito interfaces, versões, QoS e
hashes de formato conferidos com o firmware; tabela em `ARCHITECTURE.md`.

Primeiro voo autônomo efetivamente executado pelo adaptador:

| Medida | Resultado observado em `logs/px4_smoke.csv*` |
|---|---:|
| Resultado | COMPLETED |
| Alvo | 1,0 m |
| Duração da sequência após preparo | 41,400328 s |
| Altitude máxima relativa à pose pousada | 0,994669273 m |
| Permanência contínua válida | 3,000087976 s |
| Reinícios do intervalo | 0 |
| Máximo erro XY durante permanência | 0,033308408 m |
| Máximo erro Z durante permanência | 0,068030044 m |
| Frequência observada de posição | 50,001677 Hz |
| Maior lacuna de posição | 0,024917879 s |
| Frequência Offboard observada | 19,999859 Hz |
| Maior lacuna de publicação | 0,051662630 s |
| Pré-publicação até pedido Offboard | 2,135889 s |
| ACKs Offboard / armar / pousar | Aceitos, comandos 176 / 400 / 21 |
| Navegação observada | Offboard 14 e AUTO_LAND 18 |
| Pouso / desarmamento final | Confirmado / confirmado |
| vz imediatamente anterior à borda do detector | +0,002309515 m/s (Z para cima) |

A vz é a última amostra de estimador anterior ao detector, com defasagem
0,015131317 s, não medição independente do impacto. A altura usa o ponto virtual
dos pés, zero na pose pousada; não certifica altura absoluta do corpo ao piso.
Não houve alteração de tolerâncias (XY 0,10 m, Z 0,08 m, rapidez 0,10 m/s).
Sem ground truth Gazebo na decisão ou nos registros adquiridos.

Na retomada, o serviço estava parado e foi iniciado pelo Compose existente.
Diagnóstico final passivo em `logs/px4_diagnose_final.json`: 49,999356 Hz, maior
lacuna 0,027213322 s, mensagens compatíveis, pousado e desarmado. O preflight
atual está bloqueado pela ausência de conexão GCS. O usuário escolheu concluir
com o voo registrado e diagnóstico atual, sem repetir voo. Ajustes finais de
watchdog/timestamps, confirmação explícita de AUTO_LAND e exportação foram
validados sem voo. Os arquivos originais do smoke foram preservados.

Validação final: 152 testes unitários no host, zero falhas (116 anteriores +36
novos); 36 testes direcionados também aprovados no Python do container ROS.
Inclui execução da FSM quadrada através da porta PX4 com mensagens injetadas,
sem veículo; não equivale a percurso quadrado no Gazebo. Diagnóstico real passou
sem publicar heartbeat ou comandos de movimento. `git diff --check` limpo.

Arquivos da implementação: `adapters/px4/{coordinates,backend,transport,runner}.py`,
`__init__.py`, `scripts/px4_cli.py` e `tests/unit/test_px4.py`; integração CLI e
pequenas extensões em `mission/{runner,interfaces,controller}.py`. As seis páginas
de documentação pertinentes foram atualizadas. CSV observado reutiliza o
exportador MISSION-01 com rótulo `px4_sitl_observed`; truth permanece vazio.

Limitações: `COM_OF_LOSS_T=1 s`, `COM_OBL_RC_ACT=0` (Position),
`COM_DISARM_LAND=2 s`, `MPC_LAND_SPEED=0,7 m/s` inspecionados e preservados.
Perda total de enlace não garante pouso. Testes de falha em voo, quadrado
completo, critérios acadêmicos físicos e hardware real permanecem pendentes.
O smoke de 1 m não satisfaz Q1 de 1,80 m e quatro permanências de 60 s.

Veredito do marco: PASS pela implementação e pelo smoke efetivamente observado,
com as limitações e a distinção da versão final sem novo voo acima. Próximo gate
PX4-02A não iniciado. Reprodução e interrupção estão em `MANUAL.md`.

## PX4-02A — quadrado executado no Gazebo

Em 10/12/2026, branch `feature/px4-adapter`, HEAD
`88640e85c8d8a82bdb71c07a8c862748246762cb`, com alterações PX4-01 não
commitadas preservadas. Um único PX4 SITL e MicroXRCEAgent; diagnóstico real
conferiu novamente interfaces/hashes, posição e velocidade válidas a 50,02 Hz,
GCS conectado e estado pousado/desarmado. Não houve comandos a hardware físico.

O primeiro smoke da versão recebida passou (`smoke.csv`). A primeira tentativa
do quadrado foi recusada antes de armar (`square.csv.px4.json`): após desarmamento
automático, o PX4 restaurou a seleção Offboard, sem heartbeat. Foi necessário
normalizar o modo no solo para AUTO_LOITER, confirmar ACK e modo e exigir
novamente preflight integral antes do prestream/armamento. Também foi corrigido
o descarte de ACK válido de pouso por pequeno offset de sincronização, usando
timestamp original crescente, recebimento, atualidade, comando e destinatário.
Não houve mudança de tolerâncias, parâmetros, failsafes ou FSM MISSION-01.

Depois dessas correções, novo smoke em `smoke_fixed.csv` confirmou Offboard,
armamento, subida, hover contínuo de 3,000322104 s, AUTO_LAND, pouso e desarme.
Altura máxima 0,996100754 m, erro máximo XY 0,028940342 m e Z 0,062404960 m;
sem falhas. A missão quadrada seguiu imediatamente, com o perfil existente
`configs/square_dev.yaml` e o mesmo `MissionController`.

| Resultado do quadrado | Valor observado |
|---|---:|
| Missão | COMPLETED |
| Altura nominal / lado | 1,80 m / 1,50 m |
| Hover contínuo A | 5.000474930 s |
| Hover contínuo B | 5.000454187 s |
| Hover contínuo C | 5.000436783 s |
| Hover contínuo D | 5.000418901 s |
| Máximo erro XY em HOVER | 0.060281509 m |
| Máximo erro Z em HOVER | 0.031152058 m |
| Máxima rapidez 3D em HOVER | 0.052170111 m/s |
| Reinícios de hover | 0 |
| Retorno a A / pouso / desarme | Confirmados |
| Duração incluindo espera pelo desarme | 108.702055463 s |
| Altitude máxima relativa observada | 1.816863298 m |
| Posição observada / heartbeat | 49.999343 Hz / 19.999956 Hz |
| Maior lacuna de posição | 0.024107818 s |
| Maior idade da telemetria usada pela FSM | 0.033254552 s |
| Amostras da FSM / inválidas | 1068 / 0 |
| vz anterior à borda do detector | +0.000120511 m/s |

A FSM percorreu PREFLIGHT, TAKEOFF, HOVER A, TRANSIT/HOVER B/C/D, RETURN A,
LANDING e COMPLETED. Há exatamente quatro eventos `hover_complete`, sem segunda
permanência em A. Retorno foi estabilizado antes da descida. Nenhum evento de
falha. AUTO_LAND foi confirmado por ACK e navegação; estado final pousado e
desarmado. A medida de vz antecede a borda do detector e mantém a limitação de
latência documentada em PX4-01; não certifica o instante físico exato de impacto.

`analysis.json` verifica independentemente 51 amostras por intervalo creditado,
com duração >=5 s, posição/velocidade dentro dos limites, idade <=0,25 s,
timestamps novos e crescentes e lacunas <=0,25 s. As tolerâncias originais
(XY 0,10 m, Z 0,08 m, rapidez 0,10 m/s) foram preservadas. Os testes de repetição,
estagnação de fonte e lacuna confirmam ausência de crédito nessas condições;
não foi provocada pausa/falha em voo. Continuidade é evidência amostrada a 10 Hz,
com telemetria recebida a ~50 Hz. Ground truth não foi usado nem adquirido.

Evidências novas em `logs/px4_02a_run01/`: `square_attempt02.csv`, seus sidecars,
`smoke_fixed.csv*`, diagnósticos, saídas de terminal, `analysis.json` e os gráficos
`square_overview.png` (XY, 3D, posição, velocidade e erros temporais) e
`square_hover_evidence.png` (rapidez, intervalos e eventos de conclusão). O script
`analyze.py` reutiliza leitor/figura da SIM-01C e identifica erros relativos à
referência publicada, sem tratá-los como ground truth. Manifestos SHA-256
preservam a identidade da implementação/configurações e comprovam que os logs
PX4-01 permaneceram intactos. Tentativas recusadas também foram preservadas.

Regressão: 155 testes no host, zero falhas, preservando os 152 anteriores; 39
testes direcionados também aprovados no container ROS. Código alterado nesta
etapa: `adapters/px4/backend.py` e `tests/unit/test_px4.py`; documentação:
`PROJECT_STATUS.md` e `MANUAL.md`. Demais alterações prévias permanecem como
recebidas. Nenhum commit, push ou branch criado. Nenhum pacote instalado,
Compose reconstruído ou parâmetro de segurança alterado. `git diff --check`
passou. Veredito: **PASS**, sustentado pelo voo completo efetivamente executado
no Gazebo. Perfil oficial não executado. Próximo gate **PX4-02B**, não iniciado.

## PX4-02B — perfil oficial executado no Gazebo

Em 10/12/2026, branch `feature/px4-adapter`, HEAD
`2a250cae49e476b3edeaf5e1279c9e823febbc70`. Arquivos rastreados inicialmente
limpos; evidências PX4-01/PX4-02A e arquivos não rastreados foram preservados.
Um único PX4 SITL X500 e um MicroXRCEAgent, GCS conectado, telemetria válida,
interfaces/QoS/hashes conferidos. Perfil `configs/square.yaml` confirmado:
1,80 m, lados de 1,50 m, A/B/C/D com 60 s, retorno a A sem nova permanência.

A primeira preparação foi recusada antes do armamento (`official.csv.px4.json`):
ACK aceito apareceu ~3,2 ms no futuro por incerteza da sincronização DDS. A
conversão agora subtrai margem fixa conservadora de 20 ms dos timestamps de
fonte normalizados. A idade fica maior, com o mesmo limite de 0,25 s; diferenças
de timestamps e duração de hover não mudam. Não há clamp por recebimento nem
crédito extra de permanência. Timestamps originais e margem são preservados.
Regressão (156 testes host e 40 ROS) e diagnóstico passivo passaram; a sequência
completa de preflight/ACK/Offboard/armamento e o voo oficial validaram o ajuste.
Nenhuma tolerância de voo, FSM, parâmetro ou failsafe foi alterado. Não houve
voo incompleto anterior nem repetição de smoke nesta etapa.

| Resultado oficial | Evidência quantitativa |
|---|---:|
| Missão | COMPLETED |
| Altitude nominal / lado | 1,80 m / 1,50 m |
| Hover contínuo A | 60.103418827 s (602 amostras) |
| Hover contínuo B | 60.103457928 s (602 amostras) |
| Hover contínuo C | 60.095492125 s (602 amostras) |
| Hover contínuo D | 60.003540039 s (601 amostras) |
| Total válido | 240.305908918 s |
| Máximo erro XY em HOVER | 0.065180331 m |
| Máximo erro Z em HOVER | 0.036303449 m |
| Máxima rapidez 3D em HOVER | 0.054383415 m/s |
| Reinícios de hover | 0 |
| Retorno / pouso / desarmamento | Confirmados |
| Duração incluindo espera de desarme | 329.002210230 s |
| Duração coberta pelo CSV da FSM | 327.000002570 s |
| Altitude máxima relativa observada | 1.817153811 m |
| Frequência de recepção DDS de posição | 50.000152 Hz |
| Frequência de registro das amostras FSM | 10.000000 Hz |
| Frequência de publicação Offboard | 19.999954 Hz |
| Amostras DDS / evidência FSM | 16828 / 3271 |
| Amostras inválidas / eventos de falha | 0 / 0 |
| Maior idade de fonte usada pela FSM | 0.053535022 s |
| Maior lacuna de recepção DDS | 0.087974263 s |
| vz anterior à borda do detector | +0.002190819 m/s |
| Antecedência da amostra em relação ao timestamp do detector | 0.012000084 s |

A análise independente reconstruiu cada intervalo a partir de amostras/eventos,
sem presumir que duração declarada no resumo comprova continuidade: posição,
altura, rapidez, idade e novos timestamps foram conferidos em cada ponto. Todos
os quatro intervalos têm >=60 s, soma >=240 s, mesma época, lacunas <=0,25 s e
zero resets. Maior lacuna entre fontes creditadas: ~0,120 s. Os máximos de erro e
rapidez foram recalculados das posições/velocidades e conferem com o resumo.
Transições completas terminam em RETURN A, LANDING e COMPLETED; há somente um
hover A. AUTO_LAND foi confirmado por ACK e navegação; pouso e desarme por
telemetria. Ground truth não foi adquirido nem fornecido ao controlador.

**Referência geométrica:** X=North, Y=East, Z=Up. A altitude mede o ponto virtual
dos pés relativo à pose observada do corpo/IMU em repouso na captura da origem.
Não certifica altura absoluta do corpo em relação ao piso. A medida de vz é a
última amostra válida anterior à borda de `ground_contact`; a latência do
detector impede certificação da velocidade no instante exato do impacto.

**Tempo:** a missão usa `host-monotonic` e fonte DDS normalizada com offset fixo
realtime-minus-monotonic e margem conservadora de 20 ms. A duração de missão é
tempo decorrido no host, incluindo espera de desarme; o hover usa diferenças
de timestamps de fonte nesse domínio. Não é duração integral medida por
`/clock` do Gazebo. Duas amostras passivas independentes de
`/world/default/clock` registraram 80.328000 s simulados em
80.328006 s do sistema (razão ~1) numa janela do voo; essa janela não cobre a
missão inteira e não alimenta o controlador. A estimativa boot PX4 também fica
identificada como estimativa, separada desse relógio independente. Não foi
provocada pausa ou mudança de velocidade; dados repetidos/atrasados/inválidos
não geram crédito e são cobertos pelos testes.

Evidências específicas em `logs/px4_02b_run01/`: `official_attempt02.csv*`,
`analysis.json`, diagnósticos, saídas de terminal, snapshots de supervisão,
`gazebo_clock_01.json`/`02.json`, manifestos SHA-256 e script `analyze.py`.
Gráficos inspecionados: `official_overview.png` (XY, 3D, posição/altitude,
velocidades e erros relativos à referência), `official_hover_evidence.png`
(intervalos válidos e rapidez) e `official_states.png` (estados/transições).
As evidências anteriores e a implementação/configurações do voo conferem com
os manifestos. Perfil oficial e tolerâncias permanecem intactos.

Código alterado somente para a correção temporal e sua evidência:
`adapters/px4/backend.py`, `adapters/px4/runner.py`, `tests/unit/test_px4.py`.
Documentação atualizada: `PROJECT_STATUS.md` e `MANUAL.md`. Regressão 156/156
no host (155 anteriores preservados), 40/40 direcionados no Python ROS do
container; zero falhas. Nenhum pacote instalado, infraestrutura reconstruída,
comando a hardware real, commit ou push. `git diff --check` passou.
**PX4-02B = PASS** pelo perfil oficial completo efetivamente executado no Gazebo,
com as limitações geométricas e temporais acima. Próximo gate **DJI-01**, não
iniciado. Validação em SITL não equivale a demonstração física no DJI.

## Q2-01 — cenário de balões e aquisição visual (10/12/2026)

**Q2_01_VERDICT = PASS.** Branch `feature/balloon-mission`, HEAD
`7bc68fd1055d87dce7602b62a7164155dbd0cfd5`. Novo serviço Docker
`q2-simulator`/`p2-q2-simulator`; o container Q1 foi parado somente após leitura
atualizada de pouso/desarmamento e ausência de missão, e continua preservado.
Nenhum commit, push, limpeza de disco ou mudança global. Android/DJI fora do escopo.

Enunciado local revisado, incluindo R01–R09 e progressão física P01–P06.
O desenvolvimento Q2 sem voo é permitido em paralelo, mas o PASS Gazebo Q1
não substitui voo físico. R04 exige 0 < d <=0,05 m entre superfície e envelope
com hélices, 60 s contínuos no relógio do simulador (real no voo físico), e R05
proíbe referência independente no detector/planejador. Q2-01 não demonstra
esses requisitos. O X500 e a câmera pinhole ideal não equivalem ao Mini 4 Pro:
a fidelidade pedida pelo enunciado continua uma lacuna explícita.
O ZIP acadêmico foi lido sem extração: modelos texturizados e cenário com
balões a ±50 m; nesta etapa usa-se cena simples de esferas com geometria conhecida.

Mundo `simulation/q2/generated/worlds/q2_balloons.sdf`, gerado a partir de
`configs/balloons.yaml`: piso plano visual de 20×20 m, luz direcional, três
balões de raio 0,25 m em x=3 m, y=-1/0/+1 m, z=1,2 m, vermelho/verde/azul.
Visual e colisão usam a mesma esfera estática. Caixas futuras são configuráveis.
Câmera oficial mono_cam reutilizada no X500: frontal, fixa, RGB 640×480,
15 Hz configurados, FOV 1,74 rad, extrínsecos conferidos em poses reais.

Bridge oficial `ros-jazzy-ros-gz-bridge` 1.0.25 instalado só no container Q2,
com 12 dependências: 5.935 kB de download e 53,1 MB instalados; sem upgrades,
rebuild, sudo ou OpenCV. Gazebo sim 8.15.0, sensors 8.2.2, rendering 8.2.3;
GPU NVIDIA RTX 3050 já disponível, renderização OGRE2/EGL headless.

| Evidência real da câmera embarcada | Resultado |
|---|---:|
| Janela de observação | 25,006613 s de parede |
| Frames válidos | 321 |
| Primeiro → último | 24,836450 s parede / 24,816 s simulação |
| Frequência recebida | 12,884289 Hz parede / 12,894907 Hz simulação |
| Maior lacuna de recepção | 0,274280 s |
| Inválidos / timestamps repetidos / interrupções nominais | 0 / 0 / 0 |
| PNGs preservados | 5, com as três cores visíveis |
| CameraInfo / extrínsecos | Conferidos |
| Ausência / interrupção / recuperação | Detectadas / detectada / confirmada |

A frequência efetiva fica abaixo dos 15 Hz configurados; as lacunas não foram
localizadas exclusivamente no renderizador, transporte, bridge ou consumidor.
Não houve alteração retrospectiva da configuração ou de limites Q1. Consumer
registra fonte em simulação e watchdog em host-monotonic, isolado do voo.

Referência em `reference_final.json`: poses reais, geometria de balões,
transformações e proxy do envelope X500 incluindo discos varridos das hélices,
sem entrada no consumidor. Limitação: colisões/meshes não certificam superfície
completa nem 5 cm; `distance_certified=false`. Nenhum detector ou missão Q2 foi
implementado. Regressão final **168/168** (156 baseline +12 novos), 22,061 s.

Evidências em `logs/q2_01_run01/`: tópicos/QoS, versões, cena resolvida,
campos/PNGs/CSV, `analysis.json`, `stream_timing.png`, referência, testes,
falhas iniciais corrigidas e teste de interrupção. A análise verificou as
111 evidências anteriores sem divergências e o SDF Q1 intacto.
Estado final: um PX4 e um MicroXRCEAgent no Q2, pousado/desarmado, bridge
restaurado; container Q1 parado e preservado. Comandos de voo SITL/hardware: 0.
Próximo gate desta branch: **Q2-02**, somente mediante nova solicitação.

## Q2-02 — percepção e localização relativa (10/12/2026)

**PASS para percepção visual no Gazebo; aproximação autônoma, faixa de 5 cm e
hardware físico não validados. Q2-03 não iniciada.** Branch
`feature/balloon-mission`, HEAD `8f4e6cccae6a79a004fde69cf452e201ce17cf40`.
Sem commits/pushes. O enunciado local, os materiais do ZIP e o exemplo ROS 1
`tf2_Broadcast.py` da disciplina foram consultados; nenhum ROS 1 foi instalado.

Pipeline independente de ROS: RGB→HSV configurável com vermelho em dois
intervalos, morfologia 3 px, contornos/múltiplos alvos, rejeição geométrica,
cone tangente calibrado de esfera e transformação óptico→corpo FLU com
translação. Contratos imutáveis têm validade, motivos, valores ausentes `None`,
incerteza de engenharia e IDs locais ao frame. A cor não identifica um alvo
persistentemente. Não há busca, tracking, seleção, aproximação, hover ou controle.

| Medida | Resultado / conjunto |
|---|---|
| Janela principal ao vivo | 25,017675 s parede; 313 frames distintos |
| Detecções válidas / inválidas | 939 / 0; 313 de cada cor; zero candidatos inesperados observáveis |
| Processamento | 12,697426 Hz de parede; média 5,726847 ms, p95 8,497992 ms |
| Imagens Q2-01 arquivadas | 5 PNGs, 15 detecções válidas (desenvolvimento) |
| Holdout de laboratório | 10 casos, 320 frames: 233 válidos em 7 poses, 51 observações recortadas rejeitadas, 36 frames sem alvo |
| MAE profundidade / RMSE distância | 0,012083 m / 0,019805 m no holdout válido |
| Erro máximo de distância | 0,049426 m (pose axial a 4,50 m) |
| MAE lateral / vertical óptica | 0,003122 m / 0,003324 m |
| Retorno dos balões à cena original | Conferido nos dois blocos de laboratório |
| Regressão | 193/193: 168 anteriores +25 novos; 19,363 s na venv de visão |

Os 233 frames de holdout são amostras correlacionadas de sete poses, não 233
condições independentes. Há viés positivo de distância (0,012234 m), compatível
com discretização de silhueta; nenhum parâmetro foi reajustado no holdout.
As comparações usam timestamps de imagem encerrados por poses reais estáticas
antes/depois e identidade externa conhecida por isolamento do alvo. As posições
reais entram exclusivamente no laboratório/avaliador. A frequência declarada é
de processamento dos callbacks, não uma medição independente de publicação DDS;
os PNGs são snapshots a cada 5 s na captura principal. Latência é recepção local
até conclusão, excluindo renderização/transporte/fila anterior ao callback.

A captura nominal não teve interrupção. O caso curto `near_clipped` registrou
um timeout inicial de descoberta e recuperação; seus 13 frames recebidos foram
rejeitados por recorte. O ensaio deliberado parou apenas o bridge: 75 frames,
225 observações antes da perda e um timeout, exit2; recuperação final 42 frames,
126 válidas em 4,0067 s sem perdas. Uma pose planejada abaixo do piso foi
bloqueada pelo laboratório; a cena foi restaurada e os casos restantes retomados
em outro diretório com altura corrigida, sem repetir aquisições concluídas.

Clearance continua **proxy não certificado**: percepção usa caixa no corpo;
referência independente usa união de caixas orientadas de colisão e cilindros
varridos das hélices. Diferença entre esses modelos tem MAE 0,073775 m e máximo
0,123987 m; não é erro contra a superfície externa completa. MAE/máximo de
clearance acadêmico são indisponíveis. A montagem da câmera, meshes e motores
impedem certificação do envelope. Intervalos de incerteza usam hipóteses nominais
(raio 0,25±0,005 m, erro de pixel 1,5 px, envelope ±0,03 m assumido), sem calibração
estatística nem garantia para alvos reais. A 0,35 m de distância câmera-centro o
balão recorta a imagem e sua geometria retorna ausente; a 0,45 m cabe e foi medido.

Dependências isoladas em `.venv-vision`: OpenCV headless 4.11.0.86, NumPy 1.26.4,
Matplotlib 3.10.8 para gráficos. Downloads truncados foram rejeitados por hash;
os wheels foram verificados com SHA256 oficial. Um primeiro ensaio de regressão
identificou import antecipado de OpenCV: corrigido por carregamento sob demanda;
os 168 testes passam também no ambiente Q1 sem OpenCV (25 novos opcionais pulados).
Nenhum código/configuração Q1, PX4, Android, cenário Q2-01 ou evidência anterior foi
alterado; o manifesto SHA256 foi conferido sem divergências.

Evidência: `logs/q2_02_run01/`, principalmente `live01/`, `lab_holdout*/`,
`evaluation_verified/analysis.json`, `matched_observations.jsonl`,
`errors_by_distance.png`, `vision_tests.log`, `regression_final.log` e
`report.txt`. X500 final pousado/desarmado, um PX4/um Agent/um bridge;
GCS ausente e preflight bloqueado, sem contorno ou alteração de segurança.
Nenhum comando de voo SITL ou hardware foi enviado. Q1 continua parado/preservado.

Próximo gate: **Q2-03**, ainda não iniciado. Antes de autorizar aproximação:
associação temporal conservadora, freshness/watchdog no consumidor e parada por
perda de visão; antes de permanência R04, validar envelope completo e orçamento
de erro específico em 0–5 cm. Estes itens são pendências, não implementações desta etapa.

Auditoria de preservação: ao parar o bridge antigo, seu stdout herdado acrescentou
71 bytes de mensagem SIGTERM em `logs/q2_01_run01/bridge_recovery.log`. A cópia
completa e o motivo foram preservados em `prior_bridge_log_with_shutdown_append.log`
e `prior_bridge_restoration.json`; os 506 bytes originais foram identificados pelo
SHA256 anterior à tarefa e restaurados exatamente. A análise autoritativa é
`evaluation_verified/analysis.json`, com as 198 evidências anteriores intactas.
`evaluation_final` permanece como registro intermediário dessa descoberta.

## Q2-03 — tracking, FSM e feedback visual (10/12/2026)

**PASS_FSM em malha fechada cinemática. Sem voo Gazebo/PX4 ou físico; Q2-04 não
iniciada.** Branch `feature/balloon-mission`, HEAD
`cb71f02577437853671a21baaa3fba9baf5bf995`. Nenhum commit/push.

O enunciado v2.5 e o SysML local foram revistos. R04 continua exigindo distância
entre superfície do balão e envelope externo completo, incluindo hélices,
`0 < d <= 0,05 m`, sem colisão, por >=60 s contínuos. Simulação usa relógio do
simulador; demonstração física usa tempo real. O desenvolvimento sem voo Q2 pode
ocorrer em paralelo; a progressão para Q2 **físico** ainda depende da demonstração
Q1 física. O SysML existente cobre Q1 e não foi apresentado como modelo Q2.
Nenhuma divergência de R04 foi relaxada: esta etapa comprova somente lógica.

Implementados: associação geométrica um-para-um em coordenadas locais observadas,
compensação de posição/atitude, incerteza/qualidade, IDs persistentes por missão,
estados candidato/confirmado/selecionado/perdido/visitado/ambíguo e prevenção de
recontagem. Reencontro sem identidade confiável interrompe progressão; cor não é
identidade. Tracking, FSM e controlador não recebem coordenadas do cenário.

FSM: IDLE, PREFLIGHT, TAKEOFF, SEARCH, SELECT_TARGET, ALIGN, APPROACH, HOLD,
RECOVER, RETREAT, NEXT_TARGET, LAND, COMPLETED, ABORT, ABORTED e FAILED. Busca por
yaw limitada, escolha determinística de alvo confirmado, alinhamento estável,
aproximação proporcional incremental, permanência contínua, recuo condicionado,
próximo alvo e pouso/desarmamento supervisionados. Cancelamento é ABORTED,
nunca COMPLETED. `ContinuousHover`/`TelemetryGuard`, planta cinemática e caminho
de pouso/interrupção do backend são reutilizados da Q1.

Perfil de desenvolvimento: proxy alvo 0,90 m, banda inteira de incerteza dentro
de [0,65;1,15] m e limite mínimo de avanço 0,55 m. A câmera fica aproximadamente
a 1,39 m do centro quando alinhada, bem acima do caso recortado de 0,35 m da
Q2-02. Margens consideram erro monocular, discrepância dos proxies, tamanho do
envelope, latência e frenagem; não certificam o envelope completo. Visitas são
marcadas `development`, com `academic_requirement_certified=false`.

Resultados autoritativos em `logs/q2_03_run01/accepted_runs/` e
`analysis_final/analysis.json`:

| Ensaio | Resultado |
|---|---|
| Um alvo | COMPLETED, uma visita de desenvolvimento |
| Três cores | COMPLETED, três IDs/alvos distintos |
| Dois alvos da mesma cor | COMPLETED, dois IDs distintos |
| Desenvolvimento com >=60 s/alvo | COMPLETED; 60,1 / 60,0 / 60,0 s; total 180,1 s; duração lógica 277,05 s |
| Ausência de alvos | FAILED por timeout; pouso virtual confirmado |
| Perda durante aproximação/permanência | Recuperação limitada e nova confirmação; permanência reiniciada |
| Telemetria/comando/energia/identidade | FAILED, sem visita indevida |
| Tentativa de contar um balão duas vezes | Somente uma visita; busca seguinte termina por timeout |
| Cancelamento | ABORTED, ação de pouso confirmada |
| Recuo sem corredor verificado | FAILED, sem recuo autorizado |
| Balão não selecionado no caminho | FAILED antes de violar a margem conhecida |
| Cor não alvo / alvo em movimento lento | Discriminação / acompanhamento verificados no modelo controlado |
| Oficial sem habilitação de teste | Bloqueado em t=0, sem chamada de comando |
| Oficial com clearance sintético certificado | >=60 s de lógica; geometria real do teste permaneceu ~0,90 m, sem validação R04 |

A análise independente verifica timestamps/novidade/lacunas, telemetria,
identidade física por referência separada, banda completa, rapidez de hover e
saturação das referências. Ticks de controle sem imagem nova não ganham tempo.
Amostras repetidas, inválidas, antigas, perda de identidade/telemetria, colisão ou
saída da faixa reiniciam a contagem. Clock/época inutilizável termina em FAILED
após solicitar ação segura, sem inventar confirmação.

Referências normais: até 0,18 m/s, Z 0,12 m/s, aceleração 0,30 m/s² e passos de
até 0,04 m; yaw até 0,25 rad/s. Frenagem de emergência substitui a referência de
avanço por posição observada fixa e velocidade feed-forward zero; a dinâmica
real de frenagem continua a cargo do backend. A planta respondeu com pico de
~0,203 m/s fora do HOLD, distinto da saturação de referência de 0,18 m/s. Durante
as permanências completas a rapidez observada respeitou 0,08 m/s. Essa diferença
é registrada como limitação para validar controle/latência na Q2-04.

Regressão completa: **255 testes (193 anteriores +62 novos)**; resultado e tempo
em `regression_gate.log`. Há também regressão no ambiente mínimo sem OpenCV.
Os componentes novos não acrescentam dependências. As 632 evidências anteriores
são verificadas por SHA256; testes antigos permanecem preservados.

PX4: extensão mínima `VisualPX4Backend` adiciona heading observado com qualidade e
referência yaw; um hook mantém exatamente o yaw observado no caminho Q1. Os 40
testes PX4 anteriores passaram. Diagnóstico ROS real somente passivo inicializou
interfaces, observou ~49,88 Hz, pousado/desarmado, sem eventos de comando; preflight
segue bloqueado sem GCS. Testes com transporte de memória verificaram heartbeat,
referências e yaw, incluindo caminho de pixels arquivados até tracking/controle.
Não são apresentados como voo. Worker de visão e mailbox limitada evitam processar
imagens sob o lock do heartbeat.

Prontidão: **sem voo nesta etapa**. Q2-04 deverá validar correlação contínua dos
relógios câmera-simulação/PX4-host, adquirir atitude completa temporalmente
compatível e integrar callbacks/worker ao executor existente. Roll/pitch ausentes
não viram zero: somente fixtures cinemáticas explicitamente niveladas usam zero.
R06 permanece parcial: não há detector geral de paredes/mobiliário; volume,
corredores de recuo/pouso devem ser previamente verificados, e os defaults não
assumem espaço livre. Energia desconhecida é registrada como indisponível.
Perfil oficial permanece bloqueado por seis requisitos de geometria/medição/
visibilidade/controle/margem; hardware físico não validado. Próximo gate: Q2-04,
somente mediante nova etapa.


## Q2-04 — retomada de 11/12/2026

Este bloco atualiza as descrições históricas acima. Branch
`feature/balloon-mission`, HEAD publicado `020bdc1`; código Q2-04 local ainda
sem commit. Gates A e B históricos permanecem PASS: B `single_target/attempt03`
completou1 alvo,5,016 s contínuos, pouso/desarme e análise independente.
O checkpoint antigo terminou em attempt02; o relatório de recuperação
identificou e preservou a evidência posterior.

A recuperação do ambiente terminou PARTIAL_RECOVERY. A retomada corrigiu a
origem dos timestamps e aprovou 25s,60s e interrupção visual sem voo. A GUI
existente foi restaurada em container separado, sem instalação: o diagnóstico
anterior consultara nome de pacote inadequado; `libgz-gui8` já estava disponível.
O mundo Q2/X500/três balões foi conferido visualmente, sem segundo servidor.

No Q2 foi adotado clock Gazebo direto (`UXRCE_DDS_SYNCT=0`) conforme o guia PX4,
sem alterações de firmware, parâmetros de segurança, tolerâncias ou container Q1.
O relato detalhado das tentativas, correções e gates atuais está em
`logs/q2_04_resume01/progress.md`. Não confundir PASS conservador com R04 oficial
0–5 cm ou hardware físico. O perfil oficial continua bloqueado.


Encerramento parcial Q2-04-RESUME após limite explícito de duas rodadas:
GateR aprovado em round2_passive25/60, readiness contínua, residual máximo8ms,
gapPX4 máximo31,9ms. Single07 revalidou GateB:5,016sSIM, recuo/pouso/desarme,
análise independentePASS. Multi_dev01 bloqueou na preparação: comandos176
aceitos, ARM400 publicado sem ACK observado; timeout5s, nenhum armamento.
C60 não executado. Estado final direto: pousado/desarmado/emrepouso,
semfailsafe; Offboard retido, preflightFalse, sem bypass. HistóricoGateB
preservado e986+239 evidências verificadas sem alterações. Relatório/checkpoint:
logs/q2_04_resume01/report.txt e progress.md.5cm, ensaios complementares e
aperfeiçoamento documental adiados pelo operador. Q2-05 permanece bloqueado.

## Q2-04-FINAL — resultado parcial de11/12/2026

`PARTIAL_MULTI_TARGET_SITL`: dev04 completou autonomamente green_01/red_01/blue_01,
5,016s contínuos cada (15,048sSIM), zero duplicatas, recuos/pouso/desarme.
Análise independente17 verificações globais +10 por alvo PASS; auditoria adicional
de fontes confirma telemetria/capturas estritamente novas nos intervalos aceitos.
122,212sSIM/162,950096sHOST (ratio0,749996); erro/proxy geométrico não certifica5cm.

ACK: o ARM400 histórico não apareceu no último uORB, que conservava176 anterior;
camada exataDDS/XRCE não comprovada, sem rejeição observada. Q2 ganhou até2
retransmissões limitadas, mantendo prazo original5s/ACK+estado/semforcearm.
Nesta sessão os primeiros envios400 foram aceitos, sem precisar retransmitir.
Busca multi-alvo também exigiu enviar a taxa yaw já limitada ao yawspeed PX4:
antes apenas0,726rad em40s, causando timeout. Q1 conserva yawspeedNaN.
321 testes host e165ROS PASS,7regressões novas; sem commits/pushes/hardware.

Full60 foi tentado SOMENTE após dev04 aprovado e falhou antes de permanência:
observed_volume_exceeded, Zrelativo=-0,030744m para margemoriginal0,03m.
Comparação offline: base física Gazebo permaneceu0,226999m (deltaamostrado0),
indicando variação do estimador/datum pré-armamento. Reinício limpo não resolveu;
sem alterar tolerância/origem retrospectivamente ou usar truth na autonomia.
Pouso/desarme finais confirmados; Loiter, preflighttrue e GCSconectado.
GUI/câmera exercitadas no solo;15spassivo24/24, sem vooGUI. Gravação ao vivo
confiável e3x60 permanecem bloqueadas pela estabilidade da origem/preparação.
GateR e GateB históricos intactos; tentativas rejeitadas preservadas.
Evidências, comandos exatos, relatório e checkpoint: `logs/q2_04_final01/`.
Próximo: diagnóstico de capture_origin()/prestream/inícioFSM com registros
coletados; só então revalidar comportamento afetado e3x60. Q2-05/5cm bloqueados.


## Q2-60S-FINAL — demonstração conservadora aprovada

`logs/q2_60s_final01/full60_03` e análise independente `analysis_full60_03`:
PASS_MULTI_TARGET_SITL,green_01→red_01→blue_01,60,060s contínuosSIM poralvo,
180,180s válidos,zero duplicatas;281,736sSIM/375,651sHOST,RTF0,749994;
pouso/desarme confirmados.17globais+10porvisitaPASS. Separação mínima do modelo
collision/rotor amostrado0,699277m; nenhuma colisão observada, sem certificação
absoluta de contato/envelope.329unittesthost/188containerPASS,sem skips finais.

Captura Q2 por mediana de janela estável, sem exigir NEDz absoluto zero;
ORIGIN_WAIT após Loiter, antes de prestream/armamento. Demo separado em
`configs/balloon_demo60.yaml`:60SIM, margem Z inicial10cm latched após+15cm,
velocidade<=.15m/s; standoff nominal1,20m/banda[.65,1.55]m para manter reserva
frente aos vizinhos durante60s. Mínimos.55seguro/.15obstáculo e watchdogs mantidos.
Prazo HOST1290s compatível com global600SIM. Sem truth na autonomia.
Baseline5s YAML/evidências e backendQ1 preservados porSHA256. Sem commit/push.

Tentativasfull60_01/02 rejeitadas preservadas: detecção de solo retirada no
spool-up e margem de vizinho durante últimoHOLD, respectivamente. Correções
justificadas antes de cada ensaio em progress.md. Passivo03 bloqueou corretamente
apenas1alvo visível após pouso; restart guardado e passivo04PASS24/24 precederam
voo aceito. Tutorial manual Q1/Q2, GUI/QGC/câmera/cancelamento/alternância em
`logs/q2_60s_final01/recording_commands.md`; relatório completo report.txt/json.

Pronto para gravação conservadora headless. GUI tem validação passiva anterior,
sem voo completo comGUI nesta entrega. Restaurar cena inicial porstop/start
somente com solo/desarme e sem missão, então repetir física/bridge/passivo/gate.
Estado final:nav4,preflightTrue,GCSconectado,failsafeFalse,landed/contactTrue,
arming1,umPX4/Agent/bridge,sem missão/coletor,Q1parado. Perfil oficial5cm continua
NOT_VALIDATED/FLIGHT_BLOCKED; nenhuma alegação de cumprimento integral do enunciado.
