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
| `feature/balloon-perception` | Visão computacional |
| `integration/flight` | Integração dos componentes quando necessária |

O desenvolvimento Android deve partir de uma base comum com contratos de
telemetria e comandos; o SDK e a compatibilidade do controle remoto ainda
precisam de verificação. Preservar `AGENTS.md`.

## Pendências e próximos passos

- Próximo gate: PX4-02B, somente mediante solicitação futura. Preservar os
  registros do quadrado de desenvolvimento PX4-02A e os critérios oficiais;
  o perfil de 60 s por vértice e hardware físico não foram executados.
- Definir, aprovar e congelar limites antes de qualquer integração física.
- Validar separadamente interface Android/DJI; não presumir compatibilidade.
- Questão 2, testes físicos e evidências de voo permanecem pendentes.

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
