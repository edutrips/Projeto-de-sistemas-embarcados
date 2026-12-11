# Arquitetura Python — CORE-01

Fundação implementada para os dois projetos da PSI3442. Inclui contratos,
relógios, configuração da Questão 1, backend inerte, gerador matemático,
simulador cinemático incremental, FSM Q1 e CLI. A Q1 foi validada no backend
cinemático e no PX4/Gazebo; integração com aeronave física continua pendente.
Q2-01 acrescenta cenário e aquisição RGB embarcada. Q2-02 acrescenta percepção
OpenCV opcional e observações relativas tipadas, sem missão Q2 ou voo.

## Responsabilidades e dependências

| Módulo | Responsabilidade | Estado |
|---|---|---|
| `core.types` | Dataclasses imutáveis, qualidade por campo, estados, pedidos e resultados | Implementado |
| `core.interfaces` | `DroneBackend`, contrato estrutural via `Protocol` | Implementado |
| `core.clock` | `Clock`, `MonotonicClock`, `ManualClock`, `MissionTimer` | Implementado |
| `core.config` | Carregamento YAML seguro e validação estrita da Questão 1 e parâmetros de planejamento | Implementado |
| `trajectory` | Segmentos e referências quinticas nominais com amostragem analítica | Implementado em SIM-01A; não controla aeronave |
| `simulation.config` | Limites, condições iniciais e perturbações do simulador | Implementado em SIM-01B |
| `simulation.model` | Seguidor P baseado em telemetria e planta cinemática limitada | Implementado em SIM-01B; modelo simplificado |
| `simulation.runner` | Relógio manual, amostragem, observações e métricas | Implementado em SIM-01B; não executa missão supervisionada |
| `visualization.playback` | Leitura de CSV imutável, timestamps e relógio de apresentação | Implementado em SIM-01C; sem imports gráficos |
| `visualization.plotting` | Figura 3D/XY, diagnósticos, janela e exportação estática | Implementado em SIM-01C; Matplotlib opcional |
| `adapters.px4` | Transporte ROS, coordenadas NED, telemetria, Offboard e agendamento SITL | Implementado em PX4-01; ROS importado sob demanda |
| `adapters.mock` | Conexão em memória, telemetria indisponível e erros explícitos | Implementado |
| `cli` | Inspeção, validação, planejamento, simulação e visualização | Implementado; gráfico importado sob demanda |
| `mission` | FSM Q1, qualidade temporal, permanência, falhas, logs e agendador cinemático | Implementado em MISSION-01 |
| `estimation` | Estimar posição, velocidade, distância e incerteza | Planejado |
| `perception` | Aquisição RGB, HSV e geometria esférica; observações relativas | Q2-01/02 implementadas |
| `balloon` | Tracking, poses observadas, controle visual e FSM Q2 | Q2-03 implementada e verificada cinemáticamente; voo pendente |
| `simulation.balloon_scene` | Geração configurável e determinística de mundo/câmera Q2 | Implementado em Q2-01; sem comandos de missão |
| `validation.q2_reference` | Poses Gazebo e geometria independente, reservadas à avaliação | Implementado em Q2-01; proibido como entrada da percepção/controle |
| `supervision` | Supervisão operacional futura | Monitor de permanência/falhas Q1 está em `mission.monitor` |
| `telemetry` | Transporte/correlação genérica de evidências | Planejado; registros Q1 implementados em `mission.runner` |
| `visualization` | Replay temporal imutável e renderização de registros | Implementado em SIM-01C |

Os demais diretórios planejados não foram criados: evitam-se módulos vazios e
dependências sem uso. O núcleo usa a biblioteca padrão, exceto `core.config`, que
usa PyYAML; Matplotlib é um extra opcional carregado apenas pela visualização.
Os comandos não gráficos não importam o stack de visualização.

```mermaid
flowchart TD
    CLI[CLI implementada] --> CFG[Configuração YAML implementada]
    CLI --> MOCK[MockBackend implementado]
    MOCK --> PORT[DroneBackend e tipos implementados]
    MOCK --> CLOCK[Clock implementado]
    M[FSM Q1 implementada] --> PORT
    M --> CLOCK
    M --> CFG
    CLI --> M
    M --> KB[Backend cinemático incremental]
    KB --> SIM
    SIM[Simulação cinemática SIM-01B] --> TRAJ[Gerador matemático SIM-01A]
    CLI --> SIM
    SIM --> TEL[Telemetria observada]
    SIM --> MET[Métricas ground truth e CSV]
    CLI --> VIS[Visualize]
    VIS --> PLAYER[Relógio de apresentação e cursor]
    PLAYER --> PLOT[Matplotlib opcional]
    VIS --> CSV[CSV SIM-01A / SIM-01B]
    TRAJ --> CFG
    TRAJ --> TYPES[Tipos fundamentais]
    PX4[Adaptador PX4 SITL] --> PORT
    DJI[Adaptador DJI futuro] -.-> PORT
    PX4 --> INFRA[Infraestrutura existente PX4 / Gazebo / ROS 2]
    DJI -.-> ANDROID[Ponte Android futura]
```

Setas contínuas representam dependências implementadas; tracejadas representam
integrações planejadas. A infraestrutura existente permanece independente do pacote.

## Reprodução SIM-01C

`visualization.playback` converte `SimulationRun` ou carrega CSV sem editar,
reamostrar ou recalcular a trajetória. O leitor aceita o CSV detalhado do SIM-01B
e o CSV nominal do SIM-01A; campos que o arquivo não fornece permanecem
explicitamente indisponíveis. Timestamps devem ser finitos, não negativos e
estritamente crescentes. Mistura de identificadores de perfil é rejeitada.

`PlaybackController` mantém estado de apresentação mutável separado do registro
imutável. Sua navegação usa busca binária em timestamps pré-calculados e
interpolação apenas para posicionar o marcador entre amostras; não altera nem
insere valores nos dados originais. `advance()` escala o tempo de parede pela
velocidade escolhida e para no fim. A simulação não é reexecutada por quadro.

`visualization.plotting` importa Matplotlib somente quando se cria uma figura.
O modo interativo usa widgets do Matplotlib e o modo `--save-figure` força Agg.
`pyproject.toml` declara o extra `visualization`, mantendo instalação e comandos
anteriores livres da dependência gráfica. Os gráficos exibem nominal, ground
truth do simulador e posição observada em estilos separados; CSV sem uma série
não inventa valores. A visualização não transforma ground truth em telemetria
DJI, e não altera a SIM-01B.

## Referencial, unidades e disponibilidade

A origem está no piso sob a decolagem. X aponta de A para B, Y de B para C e Z é
positivo para cima. Posição em metros, velocidade em m/s, yaw em radianos (zero
em +X, positivo em direção a +Y), duração em segundos e frequência em Hz.
Yaw não é normalizado automaticamente. A futura integração deve declarar o ponto
geométrico da aeronave, calibrar a transformação do sensor até esse ponto e
mantê-lo em todas as medições. Conversões NED e de outros referenciais pertencem
aos adaptadores, nunca à lógica de missão.

`Measurement[T]` distingue `UNAVAILABLE`, `INVALID` e `VALID`. Um valor válido
exige dado; indisponível exige `None`; inválido exige motivo e pode reter uma
medição finita para diagnóstico. NaN e infinito não são aceitos como posições:
um adaptador futuro deverá transformar esse caso em medição inválida sem valor.
Zero é uma medição possível, jamais substituto de informação ausente. Qualidade
é por campo: posição disponível não implica velocidade ou yaw disponíveis.
Estado de voo desconhecido não equivale a aeronave pousada.

## Contrato dos backends

`DroneBackend` define conexão, desconexão, consulta de capacidades, telemetria,
prontidão, pedidos de decolagem, movimento, pouso e interrupção segura.
`PositionTarget` e `VelocityTarget` são pedidos diferentes, associados às
capacidades `POSITION_TARGET` e `VELOCITY_TARGET`. Nenhum deles é obrigatório
para um equipamento; não se presume equivalência entre DJI e PX4.

Capacidade descreve uma operação potencial; prontidão descreve condições atuais;
`CommandResult` descreve o resultado de um pedido. `ACCEPTED` não confirma
execução. `COMPLETED` exige confirmação explícita. `UNSUPPORTED`, `REJECTED` e
`FAILED` distinguem indisponibilidade, recusa e falha. Correlação assíncrona,
timeouts, identificadores de comandos e transporte ainda precisam ser definidos
antes de qualquer adaptador operacional. Type hints são complementados por
validações de construção; `runtime_checkable` verifica a presença da interface,
não prova comportamento nem compatibilidade de todas as assinaturas.

`MockBackend` somente confirma conexão/desconexão em memória. Sua única
capacidade é consultar um envelope de telemetria; todos os sensores permanecem
indisponíveis, o estado de voo é desconhecido e a prontidão é sempre falsa.
Todos os pedidos de voo/interrupção retornam `UNSUPPORTED`, mesmo conectado.
Ele não abre sockets, processos externos ou dispositivos e não simula movimento.

## Tempo

`Timestamp` contém segundos e `clock_id`, que identifica domínio e época.
`Telemetry.source_timestamp` pertence à fonte e pode estar ausente;
`received_at` registra recepção no relógio do consumidor. Nunca se subtraem
timestamps de domínios diferentes sem sincronização explícita.

`MonotonicClock` usa o relógio monotônico do host. `ManualClock.advance()` avança
o tempo lógico dos testes e do simulador. `MissionTimer` mede duração desde sua
construção, rejeitando mudança de época ou retrocesso. A permanência contínua é
verificada por `mission.monitor.ContinuousHover` e `TelemetryGuard`, usando cada
amostra, lacunas e limites. Reiniciar o simulador exige reiniciar temporizadores
e declarar uma nova época. Timestamps
monotônicos de execuções diferentes não devem ser comparados sem identificação.

## Configuração e ligação ao SysML

`configs/square.yaml` declara A–B–C–D–A (também é aceita a ordem inversa),
altura 1,80 m, arestas 1,50 m, permanência mínima de 60 s por vértice e retorno
sem segunda permanência obrigatória. O esquema v1 fixa a geometria da Questão 1;
uma missão genérica exigirá outro esquema. As verificações são propostas de
engenharia, sem aprovação docente comprovada. O validador rejeita campos
desconhecidos, ausentes ou duplicados, unidades diferentes, valores não finitos,
geometria inconsistente e limites incoerentes.

Os parâmetros `planning` declaram 12 s para decolagem, 12 s por deslocamento
horizontal, 30 s para pouso e 10 Hz por padrão. Durações e frequência precisam
ser positivas e finitas. Não há limite explícito de velocidade ou aceleração de
planejamento; a tolerância de pairado não é usada como tal.

## Gerador matemático SIM-01A

`trajectory.generator` constrói os segmentos takeoff, hover, translate e land,
respeitando o sentido de rota do perfil. Movimentos usam
`s(u)=10u³−15u⁴+6u⁵`, com velocidade e aceleração derivadas analiticamente.
As amostras contêm timestamp relativo com `clock_id`, identificação do segmento,
posição, velocidade, aceleração e indicação de permanência **nominal**.
`Acceleration3D` expressa a aceleração separadamente da velocidade.
O agendamento é global, acrescenta fronteiras exatas e coalesce timestamps que
coincidem numericamente, sem emitir amostras duplicadas.

## Simulador cinemático SIM-01B

`simulation.config` valida o passo, taxa de registro, ganho, limites cinemáticos,
condição inicial e configuração de perturbações. `simulation.model` separa
controlador e planta: o controlador recebe somente `Telemetry` observada e
`TrajectorySample`; calcula `v_cmd = v_ref + Kp(p_ref - p_obs)`, limita XY como
vetor e Z separadamente, e limita a aceleração 3D. A planta soma eventual
aceleração externa, limita novamente aceleração e escala a aceleração aplicada
quando necessário para respeitar ambos os limites de velocidade após Euler.
Atualiza velocidade por Euler e posição pelo trapézio; no solo, restringe z e
vz, registrando `IMPACT` ou `RESTING_CONSTRAINT` à parte.

`simulation.runner` avança `ManualClock` sem espera de tempo real, integra com o
passo configurado e registra em frequência própria incluindo t=0 e o extremo
final. `SimulationFrame` mantém referência, estado verdadeiro e telemetria
observada distintos; apenas o campo observado alimenta o controlador. Ruído de
medição usa gerador pseudoaleatório local com seed configurada. RMSE e erros
avaliam estado verdadeiro nos timestamps registrados; os máximos de velocidade
e aceleração percorrem todos os passos internos. O CSV identifica perfil,
tempo lógico, segmentos, referência, estado verdadeiro, observação, erros e
contatos.

Os perfis oficial e de desenvolvimento são validados explicitamente. No perfil
de desenvolvimento, 5 s não satisfazem nem representam o requisito oficial de
60 s. Nem a execução oficial do simulador comprova permanência contínua medida,
aprovação de limites, pouso seguro ou voo. O modelo não inclui aerodinâmica,
atitude, motores, bateria, sensores físicos ou dinâmica específica DJI.

As quatro permanências de 60 s totalizam 240 s nominais. Com os parâmetros
iniciais, a duração total é 330 s e a distância horizontal é 6 m. Pouso termina
na origem em z=0. Essas são propriedades do plano; não comprovam execução física,
permanência contínua ou adequação das durações para voo real. A amostragem
materializada é limitada a 10 milhões de amostras para evitar exaustão de memória.

O SysML local `Projeto1_SysML/Projeto1_VooQuadrado.sysml` é uma referência
preliminar preservada. Suas classes Kotlin propostas não foram traduzidas
automaticamente nem atualizadas. A divisão Python mantém os conceitos de
estado local, adaptador e tempo; a alocação da FSM e dos registros Python
implementados em MISSION-01 ainda precisa de atualização explícita no SysML.


## Missão Q1 — FSM MISSION-01

`mission.controller.MissionController` depende de `MissionBackend`, `Clock` e
configurações existentes; não importa o modelo cinemático, ROS 2 ou ground truth.
O agendador `mission.runner` conecta esse controlador ao `simulation.backend`.
A planta reutiliza `KinematicModel` e o gerador de observações da SIM-01B. A única
extensão ao resultado de integração é a velocidade vertical pré-contato opcional,
medida antes da restrição z=0 zerar vz. `plan`, `simulate` e `visualize` mantêm
seus caminhos e contratos. `core.types.MissionState` legado não foi alterado;
a FSM Q1 usa `MissionPhase`, com os estados específicos desta missão.

```text
IDLE -> PREFLIGHT -> TAKEOFF -> HOVER A -> TRANSIT B -> HOVER B
 -> TRANSIT C -> HOVER C -> TRANSIT D -> HOVER D -> RETURN A
 -> LANDING -> COMPLETED
qualquer fase ativa -> ABORTING -> ABORTED (operador, ação confirmada)
                             -> FAILED (falha ou ação inconclusiva)
```

Preflight exige geometria/configuração válida, capacidades, prontidão, origem
observada compatível, estado GROUNDED e referenciais conhecidos. Cada movimento
usa `TrajectorySegment.evaluate` quintico e tempo relativo à entrada na fase.
Após a duração nominal, mantém o destino; só avança com erros XY/Z e rapidez 3D
dentro dos limites. HOVER considera posição/velocidade válidas, atuais e novas;
começa no primeiro timestamp válido, reinicia em violações, repetição/invalidade
ou lacuna acima do máximo. Não interpola evidência entre amostras. O primeiro
intervalo após uma lacuna começa na nova amostra, sem crédito retroativo.

Landing requer retorno confirmado, quatro permanências, telemetria estabilizada
na origem, GROUNDED e status fresco de pouso/contato ocorrido após o início da
fase. Exige vz pré-contato disponível com módulo <= limite. Ausência de evidência
termina como falha/inconclusiva por timeout; vz artificialmente zerada no solo
não comprova suavidade. O sensor de contato cinemático é ideal e explicitamente
identificado; não presume sensor ou segurança do DJI.

Telemetria inválida, atrasada ou repetida interrompe a contagem imediatamente.
Até 2 s de indisponibilidade (padrão), a FSM mantém/reenvia a última referência
apropriada sem progredir; depois solicita interrupção segura. Regresso de tempo
ou troca de domínio aborta imediatamente. Aborto interrompe a progressão,
solicita a ação do backend uma única vez e aguarda confirmação por até 60 s.
`ACCEPTED` nunca confirma execução. `ABORTED` confirma a ação de interrupção,
sem implicar conclusão ou pouso da missão. Falha de backend também tem espera
limitada de confirmação. Fases terminais não emitem referências novas.

## Contrato da missão para PX4

O adaptador PX4-01 implementa `mission.interfaces.MissionBackend`, extensão
mínima de `core.interfaces.DroneBackend`. A FSM é reutilizada sem importar
ROS; o adaptador e seu agendador provêm:

| Interface | Contrato exigido |
|---|---|
| `Clock.now()` | Tempo monotônico do consumidor, mesma época dos timestamps normalizados; acompanhar `/clock`/pausas no SITL e reportar reinícios |
| `read_telemetry()` | `Telemetry`: posição XYZ local com Z para cima/solo zero; velocidade XYZ, qualidade por campo, conexão, FlightState, source_timestamp e received_at; ausente é None |
| `capabilities()` | TELEMETRY, POSITION_MEASUREMENT, VELOCITY_MEASUREMENT, POSITION_TARGET, TAKEOFF, LAND e SAFE_INTERRUPT, somente se funcionais |
| `check_readiness()` | Pré-condições efetivas de localização, referencial, enlace e disponibilidade de controle; motivos explícitos |
| `connect()/disconnect()` | Resultados explícitos; converter falhas de transporte em resultado ou exceção operacional |
| `request_takeoff(altitude_m)` | Pedido correlacionado; ACK não substitui chegada observada |
| `send_reference(TrajectorySample)` | Referência XYZ, velocidade e aceleração no tempo normalizado; IDs/fase do segmento, SI, Z positivo para cima; a 10 Hz no padrão; mapear ao controle suportado |
| `request_movement(PositionTarget)` | Alvo de posição legado quando suportado; não substitui streaming com feed-forward |
| `request_land()` | Solicitar pouso pelo mecanismo disponível; não reportar COMPLETED só por ACK |
| `request_safe_interrupt(reason)` | Interrupção proporcional ao PX4/SITL e confirmação subsequente; não presumir que executou |
| `mission_status()` | `BackendStatus` com timestamp fresco, `local_z_up`, `ground_plane_z0`, pousado/contato, instante do contato, vz pré-contato e confirmação da ação segura; None quando indisponível; origem da evidência identificada |

O agendador deve chamar `tick()` a pelo menos 10 Hz no padrão, manter streaming
com a cadência realmente exigida pelo PX4 e converter o referencial local/NED no adaptador. O
controle de referências, ACKs assíncronos e status devem ser atualizados sem
bloquear a FSM. Erros de comandos, telemetria >0,25 s, regressão de tempo,
timeouts e interrupção do operador devem seguir os testes deste marco. Não
expor `diagnostic_state()` à FSM: esse método existe só na avaliação cinemática.
Sem evidência confiável de contato/vz pré-contato, a versão atual não pode
concluir pouso; resolver aquisição/correlação no PX4 antes de declarar resultado.
O adaptador concreto SITL e suas limitações estão descritos abaixo; hardware
físico permanece fora do escopo.

## PX4-01 — adaptador concreto e execução SITL

`adapters/px4/coordinates.py` transforma coordenadas; `backend.py` implementa
`MissionBackend`, observações, ciclo Offboard e ACKs; `transport.py` concentra
imports ROS, descoberta, QoS, verificação de formatos e executor; `runner.py`
agendador real, smoke e exportação. `scripts/px4_cli.py` executa com o Python do
container. A FSM Q1, as tolerâncias e o quintico não foram duplicados. O smoke
possui apenas sua sequência curta e usa o mesmo adaptador/controlador PX4 de
posição, gerador e monitor de permanência. A missão quadrada usa a FSM original.

Interfaces verificadas no firmware `1.18.0 main`, hash
`61907962c9220437ec01a98fa26bfbf5cbb254b5`, ROS Jazzy:

| Tópico | Tipo `px4_msgs/msg/` | Versão | QoS do endpoint PX4 |
|---|---|---:|---|
| `/fmu/out/vehicle_local_position_v1` | VehicleLocalPosition | 1 | BEST_EFFORT, TRANSIENT_LOCAL |
| `/fmu/out/vehicle_status_v4` | VehicleStatus | 4 | BEST_EFFORT, TRANSIENT_LOCAL |
| `/fmu/out/vehicle_land_detected` | VehicleLandDetected | 0 | BEST_EFFORT, TRANSIENT_LOCAL |
| `/fmu/out/vehicle_command_ack_v1` | VehicleCommandAck | 1 | BEST_EFFORT, TRANSIENT_LOCAL |
| `/fmu/out/timesync_status` | TimesyncStatus | 0 | BEST_EFFORT, TRANSIENT_LOCAL |
| `/fmu/in/offboard_control_mode` | OffboardControlMode | sem constante | BEST_EFFORT, VOLATILE |
| `/fmu/in/trajectory_setpoint` | TrajectorySetpoint | 0 | BEST_EFFORT, VOLATILE |
| `/fmu/in/vehicle_command` | VehicleCommand | sem constante | BEST_EFFORT, VOLATILE |

A aplicação usa KEEP_LAST/20, BEST_EFFORT e VOLATILE, compatível com os endpoints
observados. Descobre nomes pelo `MESSAGE_VERSION` disponível, recusa ambiguidade
ou versões diferentes e exige um único participante DDS. Consulta ainda
`/fmu/in/message_format_request` e `/fmu/out/message_format_response` (protocolo 1,
sem sufixo), comparando FNV-1a dos campos das definições locais com o firmware.
A consulta de formato usa o nome uORB sem sufixo; o transporte usa o tópico
versionado efetivo. Diagnóstico não publica nas três entradas de controle.

**Referencial:** X=North e Y=East; Z=Up. Antes de armar, com veículo pousado e
desarmado e estimador válido, captura `(x0,y0,z0)` NED observado. Publica
`(x0+x,y0+y,z0-z)` e inverte a transformação na leitura. Velocidades e acelerações
invertem somente o sinal Z. Não há troca implícita ENU/NED. Contadores de reset
XY/Z, velocidades, heading e `ref_timestamp` são congelados com a origem; mudança
interrompe a missão e invalida a referência espacial.

`VehicleLocalPosition` representa a posição estimada do corpo/IMU (`base_link`
no X500), não os pés. O X500 possui pernas: no SDF, o corpo inicia a 0,24 m e os
apoios inferiores estão em torno de -0,2195 m. O adaptador remove a coordenada
vertical do corpo em repouso, definindo um **ponto virtual dos pés** abaixo dele
por esse deslocamento constante. Assim, z=0 corresponde à pose pousada observada;
z=1 indica elevação de 1 m relativamente à pose pousada. Não usa ground truth,
nem identifica essa calibração como medição absoluta do piso ou altura absoluta
do corpo. Inclinação, deriva do estimador e mudança de superfície limitam essa
aproximação; geometria absoluta permanece para validação posterior.

**Tempo:** não foi encontrado `/clock` ROS. `UXRCE_DDS_SYNCT=1` e cliente XRCE
convergido convertem timestamps PX4 para época realtime do computador. A missão
usa `host-monotonic`; um offset realtime-minus-monotonic fixo converte timestamps
DDS para esse domínio. Para posição, usa `timestamp_sample`, preservando também
`timestamp` original e recebimento em JSONL. `TimesyncStatus.estimated_offset`
permite registrar uma estimativa de timestamp boot PX4, identificada como tal.
Não compara boot diretamente com monotônico. Salto do relógio realtime >0,1 s,
regresso de fonte, dados futuros/atrasados ou falta de atualização interrompem o
controle. Não há avanço de `ManualClock` em SITL. A permanência usa timestamps
de novas amostras; pausa/repetição não ganha crédito. Sem `/clock`, as durações
são do host e não validam tempo simulado sob mudança de velocidade do Gazebo;
manter execução em tempo real. Watchdogs continuam no host durante pausa.

**Controle e supervisão:** executor ROS dedicado publica a 20 Hz, separado do
`tick()` da missão a 10 Hz. Pré-publica referência de repouso e heartbeat por
>=2,1 s contínuos; solicita modo Offboard (176, parâmetros 1/6), espera ACK aceito
e `nav_state=14`, solicita armamento normal (400, param1=1, sem force arm) e
espera ACK e `arming_state=2`. A FSM então inicia a subida quintica Offboard;
não há comando automático TAKEOFF concorrente. Posição, velocidade e aceleração
são usadas coerentemente; `jerk` e `yawspeed` não utilizados são NaN. O controle
ativo é de posição, sem comandos de motores/atitude/thrust. Pré-publicação de
posição ocorre somente em repouso; em voo as referências pertencem ao Offboard.

Posição/velocidade exigem idade <=0,25 s. Estado de veículo e detector de pouso
publicam mais lentamente (~2 e ~1 Hz) e têm TTL próprio de 1,5 s; o snapshot
composto não inventa atualização desses flags. ACK é correlacionado por comando,
timestamp e destino 245/191; rejeição e ausência por 5 s falham. Perda de Offboard,
armamento, heartbeat (>0,25 s) ou referência (>0,5 s) interrompe movimento. Os
prazos do adaptador são mais estritos que o timeout recuperável da FSM.

A descida usa o quintico existente, transferindo ao PX4 AUTO_LAND (21) somente
próximo ao solo; cessa referências/heartbeat e registra ACK e `nav_state=18`.
`ground_contact` em borda de subida, após voo observado, fixa a amostra de vz
válida mais recente **anterior à borda do detector**, com defasagem <=0,25 s.
Contato detectado, `landed`, armamento e conformidade de vz são evidências
separadas. A latência do detector significa que essa amostra não comprova o
instante físico exato de impacto; nunca é substituída pela velocidade zerada no
solo. Sem amostra, vz permanece None e a FSM Q1 não aprova pouso. O smoke exige
pouso e desarmamento e registra vz para avaliação, sem certificar Q1.

Cancelamento/falha com comunicação pede AUTO_LAND e supervisiona pouso/desarme
por no máximo 60 s; sem comunicação encerra streaming e reporta ação não
confirmada. Falha de transporte encerra referências e deixa atuar o PX4. O
executor encerra com join limitado a 2 s; o transporte é encerrado antes de
exportar logs, para que erro de disco não mantenha o nó ativo.

Parâmetros inspecionados e preservados: `COM_OF_LOSS_T=1 s`, `COM_OBL_RC_ACT=0`
(Position), `COM_DISARM_LAND=2 s`, `MPC_LAND_SPEED=0,7 m/s`. Perda total de enlace
**não garante pouso**: a seleção final depende dos failsafes disponíveis do PX4.
Não foi injetada perda de enlace em voo. Nenhuma verificação/failsafe foi
reduzida ou desabilitada. Referências oficiais para as decisões de
[Offboard](https://docs.px4.io/main/en/flight_modes/offboard),
[sincronização ROS/PX4](https://docs.px4.io/main/en/ros/ros2_comm) e
[parâmetros](https://docs.px4.io/v1.18/en/advanced_config/parameter_reference).

## Q2-01 — cenário e aquisição visual isolados

`configs/balloons.yaml` define o mundo determinístico, três esferas coloridas,
raios/poses, caixas opcionais e parâmetros da câmera. O gerador
`simulation.balloon_scene` exporta SDFs para `simulation/q2/generated/`.
Os originais `mono_cam` e `x500_mono_cam` do pacote PX4 instalado foram copiados
com licença BSD e hashes em `simulation/q2/upstream/`; o X500/dinâmica/plugins
continuam vindo da imagem existente. Nenhum modelo Q1 foi substituído.

```mermaid
flowchart LR
    CFG[balloons.yaml] --> GEN[balloon_scene]
    GEN --> GZ[Gazebo Q2 + X500]
    GZ --> CAM[Sensor RGB frontal embarcado]
    CAM --> BR[ros_gz_bridge unidirecional]
    BR --> RX[perception.ros_camera]
    RX --> PNG[RGB PNG + metadados + saúde]
    GZ --> REF[validation.q2_reference somente leitura]
    REF --> EVID[JSON independente de avaliação]
```

O consumidor só assina Image/CameraInfo; não assina poses Gazebo, não lê a
configuração dos balões e não importa missão, estimador, adaptadores ou
referência independente. Não existe detector/seleção/aproximação nesta etapa.
A separação é arquitetural, não uma barreira de permissões do sistema.
`perception.image` usa apenas biblioteca padrão: valida stride/tamanho,
normaliza RGB/BGR/RGBA/BGRA, grava PNG sem sobrescrever snapshots e rejeita
repetição/regressão de timestamp. `perception.ros_camera` importa ROS apenas na
execução da CLI. ROS e OpenCV não se tornaram dependências do núcleo.

Imagem Gazebo `/q2/camera/image` → ROS `/q2/camera/image_raw`
(`sensor_msgs/msg/Image`, rgb8, 640×480, step1920).
CameraInfo permanece `/q2/camera/camera_info`; relógio Gazebo
`/world/q2_balloons/clock` → ROS `/clock`. Bridge apenas GZ_TO_ROS,
SensorData QoS BEST_EFFORT/VOLATILE, profundidade configurada 5.
O watchdog é monotônico do host (timeout padrão 1 s), enquanto timestamps de
imagem e `/clock` são tempo de simulação. Uma imagem estática com timestamp
novo é válida; repetir o timestamp não mantém o fluxo saudável. Q2-01 não
contabiliza permanências. A futura permanência R04 em simulação deverá usar o
relógio do simulador; não reutilizar implicitamente o tempo de parede da Q1.

Câmera oficial `mono_cam`, rigidamente ligada por CameraJoint a base_link:
translação FLU `(0,12; 0,03; 0,242) m`, rotação nominal identidade. Sensor olha
em +X do corpo; corpo +Y esquerda e +Z cima. Frame de mensagem
`q2_camera_optical_frame`: +X direita, +Y baixo, +Z frente. O frame óptico está
representado no SDF pela pose do óptico expressa no sensor, RPY
`(-π/2, 0, -π/2)`; essa rotação leva vetores ópticos ao frame FLU do sensor,
e sua transposta faz a conversão inversa. Não há broadcaster
TF ROS nesta etapa. Extrínsecos estão no SDF/JSON e foram conferidos nas poses
reais do Gazebo. FOV horizontal 1,74 rad (~99,69°), pinhole ideal sem distorção;
fx=fy=640/(2 tan(1,74/2))≈269,968184 px, cx=320, cy=240. CameraInfo recebido
concorda dentro da precisão de ponto flutuante. Frequência configurada 15 Hz;
a recepção efetiva foi ~12,884 Hz, não se presume igualdade entre elas.

`validation.q2_reference` consulta Pose_V diretamente no Gazebo, sem publicar
poses no caminho da percepção. Registra pose global ENU do modelo, origem e
orientação do corpo, transformação real da câmera, centros/raios dos balões,
9 caixas de colisão do X500 e 4 discos varridos pelas hélices. Distingue pose
do modelo da pose de base_link: no modelo atual há offset vertical de 0,24 m.
Zeros omitidos no JSON Protobuf são decodificados conforme os defaults escalares
do protocolo; entidades/poses ausentes e quaternions inválidos são erros.

A geometria é um proxy do X500: caixas de colisão e discos varridos não
certificam a superfície completa dos meshes visuais, carcaças dos motores ou
câmera. O raio varrido das caixas de hélice é ~0,139872 m; cada centro fica em
(±0,174; ±0,174; 0,06) m de base_link. O JSON declara `distance_certified=false`.
Distância entre centros e distância à câmera são diferentes da menor distância
superfície do balão ↔ envelope completo exigida em R04. Não há certificação de
5 cm nem equivalência geométrica/dinâmica/sensorial com o Mini 4 Pro.

## Q2-02 — observação visual modular

O núcleo da Q1 e seus adaptadores não importam visão. Os módulos novos podem
ser importados no ambiente mínimo; NumPy/OpenCV só são carregados ao utilizar
visão ou geometria numérica. O extra `vision` fixa `opencv-python-headless==4.11.0.86`
e `numpy==1.26.4`, compatível com o NumPy do ROS Jazzy, em venv separada.

| Módulo | Responsabilidade / fronteira |
|---|---|
| `perception.observations` | Dataclasses imutáveis sem ROS/NumPy/OpenCV; timestamps, IDs por frame, cor, silhueta, geometria opcional, validade e incerteza |
| `perception.detector` | RGB/HSV, intervalos YAML sem posições do cenário, máscaras, contornos, filtros e observações múltiplas |
| `perception.geometry` | Calibração pinhole/distorção, cone tangente esférico, transformações rígidas próprias e proxy AABB |
| `perception.ros_detector` | Apenas assinaturas Image/CameraInfo/Clock; reutiliza `rgb_bytes`/`save_png` Q2-01; JSONL/PNGs/HTML headless |
| `validation.balloon_metrics` | Referência independente de poses/colisões, envelopes orientados e estatísticas; nunca importado pela percepção |
| `scripts/q2_lab.py` | Ensaio Gazebo estático, somente `set_pose` nos três balões, restauração em `finally`; processo de percepção separado |
| `scripts/q2_analyze.py` | Associação offline por intervalo temporal estático e identidade externa, erros, JSON e gráfico |

### Geometria, unidades e incerteza

Balões efetivos: esferas visuais/de colisão de raio 0,25 m. Os parâmetros
intrínsecos efetivos vêm de CameraInfo (640×480, fx=269,9681663513,
fy=269,9681854248, cx=320, cy=240; plumb_bob, D=0). Nenhum ROI, filtro ou escolha
de alvo usa posições reais. A configuração de percepção contém apenas faixas,
limiares, dimensão nominal e montagem; campos desconhecidos são rejeitados.

Contornos são corrigidos em 0,5 pixel para aproximar a fronteira da célula
rasterizada (convenção fixada antes da avaliação, sem ajuste no holdout).
`undistortPoints` fornece raios calibrados, normalizados para unidade. Para uma
esfera, todos os raios tangentes satisfazem `n·r=cos(α)`. Ajusta-se esse plano por
mínimos quadrados totais/SVD; `n` é a direção do centro e `α` o semiângulo do cone.
A distância euclidiana é `ρ=R/sin(α)` e a posição óptica `p=ρn`. Isso considera
perspectiva esférica e deslocamento fora do eixo; profundidade é `p.z`, diferente
de `ρ`. Distância câmera–superfície é `ρ−R` e não mede drone–balão.

Elipse aparente serve à validação/visualização; não é tratada como círculo
axial para calcular alcance. Circularidade, solidez, razão de eixos, resíduos de
elipse e do cone rejeitam silhuetas inconsistentes. O indicador `geometric_quality`
é heurístico em [0,1], sem interpretação probabilística. Mudanças de iluminação
que saem das faixas HSV causam ausência/rejeição; não há robustez universal ou
reconhecimento semântico. Uma oclusão que ainda imite silhueta esférica pode não
ser identificável monocularmente; nenhuma certificação decorre do score.

Intervalo de alcance: variar raio em ±0,005 m e semiângulo em
`atan(1,5/min(fx,fy))`. O limite de posição soma erro radial e angular; o intervalo
de clearance soma também incerteza de raio e ±0,03 m **assumido** para o envelope.
São limites de engenharia condicionados ao modelo, não intervalos de confiança
calibrados ou garantia matemática de todos os vieses do ajuste/rasterização.
Raio real variável/desconhecido, distorção errada, silhueta parcial e calibração
física diferente invalidam a interpretação de escala.

### Referenciais

Metros e radianos, rotações próprias de mão direita. Óptico: X direita, Y baixo,
Z frente; corpo FLU: X frente, Y esquerda, Z cima. Com a montagem atual:

```text
p_body = R_body_optical * p_optical + t_body_camera
R_body_optical = [[0,0,1],[-1,0,0],[0,-1,0]]
t_body_camera = [0.12,0.03,0.242] m
p_body = [Zopt+0.12, -Xopt+0.03, -Yopt+0.242]
```

Montagem física FLU identidade não é identidade óptico→FLU. `RigidTransform`
verifica ortonormalidade/determinante +1 e oferece inversão; permite futura
composição corpo→local com pose observada no mesmo instante. Nesta etapa não há
necessidade de localizar alvos no mundo ou importar ground truth no consumidor.
Conversões ENU/NED continuam exclusivamente na fronteira já existente de
`adapters.px4.coordinates`; nenhuma conversão PX4 foi duplicada. Testes analíticos
cobrem sinais, handedness, inversão, yaw e esferas fora do eixo. Referência real
conferiu rotação e translação a erros numéricos <1e−15.

### Contrato, freshness e perda

`FrameObservations` contém sequência, timestamp de imagem, recepção e conclusão,
validade do frame, motivos e tupla de `BalloonObservation`. Cada observação contém
centroide/bbox/diâmetro aparente/área/circularidade/qualidade e geometria opcional
óptica/FLU, bearings, distâncias, intervalos e motivos. Identificador `frame:index`
é temporário; cor não é identidade persistente. Não há associação temporal ou
tracking. Informação ausente é `None`, jamais uma posição zero inventada.

Frames com formato/calibração/frame_id inválidos, timestamp ausente/repetido/
regressivo, idade >0,25 s ou avanço >0,02 s em relação a `/clock` são rejeitados.
Clock sem atualização por >1 s invalida a freshness. Imagens válidas sem balões
retornam lista vazia e `no_detections`. Contornos recortados, pequenos ou
inconsistentes mantêm somente características visuais e motivos; posição,
range e clearance ficam ausentes. Ruído <12 px² é descartado e contado.
Watchdog de 1 s usa parede monotônica e só é renovado por frame válido: repetição
ou pausa não mantém observação utilizável. O consumidor futuro deve respeitar
validade/tempo e perda do stream; nenhum hover é contado aqui.

Timestamp de imagem e `/clock`: simulação Gazebo. Recepção, processamento e
watchdog: host monotônico. Latência exclui tempo anterior ao callback; frequência
medida é de callbacks processados, não publicação DDS independentemente medida.
Todas as observações vão ao JSONL, snapshots/máscaras têm cadência separada.
Modo offline não afirma freshness física nem idade em relação à simulação atual.

### Clearance e referência externa

Percepção: distância assinada esfera→caixa no corpo, limites
`[-0,36,-0,36,-0,25]` a `[0,36,0,36,0,30]` m. É dependente da direção, inclui uma
margem nominal para discos/hélices/câmera e é um proxy conservador assumido,
sem validação do envelope externo completo. Não usa subtração de raio fixo do
drone em qualquer orientação. Valores negativos indicam interseção **do proxy**.
`clearance_certified=false` é invariável.

Referência: poses reais ENU e montagem real do Gazebo; transformação calculada
independentemente com quaternions/RPY. Distância mínima à união de caixas de
colisão orientadas e cilindros finitos varridos pelos rotores, menos raio da
esfera. Não usa `sphere_box_clearance`, cone ou posição estimada da percepção.
Mesh/carcaças/motores/câmera completos não estão certificados. Comparar os proxies
quantifica discrepância de modelos, não precisão do requisito de superfície
completa. O relatório mantém métricas de clearance completo ausentes. A menor
intervenção necessária é validar um envelope externo conservador, inclusive
hélices e câmera, e medir erros em curtas distâncias sob variação de pose e imagem.
Nenhuma aproximação física é autorizada por esta etapa.

Referências de implementação: [modelo pinhole e undistortPoints do OpenCV](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)
e [material tf2 da disciplina](https://github.com/SkyRats/psi3442/tree/master/10a_aula/learning_tf2).
O exemplo ROS 1 foi usado para conferir composição pai/filho, timestamps e
quaternions; transformações explícitas testadas evitam introduzir ROS 1 ou uma
árvore TF sem necessidade.

## Q2-03 — tracking e autonomia observada

O pacote `balloon` depende dos contratos core, observações Q2-02, porta de backend,
relógio e monitores Q1. Não importa cenário, ground truth, ROS ou adaptadores.
A integração fica na fronteira; somente o simulador e a análise independente
conhecem posições verdadeiras. Não há SLAM, rede neural ou nova comunicação.

| Componente | Responsabilidade |
|---|---|
| `balloon.config` | YAML estrito, perfis e limites; rejeita coordenadas de alvos/campos desconhecidos |
| `balloon.pose` | Pose observada completa e buffer temporal, transformação FLU/local e inversa |
| `balloon.tracking` | Associação um-para-um, IDs persistentes, memória de visitados e ambiguidades |
| `balloon.control` | Proporcional visual com saturação, slew, margem de parada e `VisualReference` |
| `balloon.fsm` | Busca/seleção/alinhamento/aproximação/permanência/recuo/finalização/falhas |
| `balloon.integration` | Mailbox de último frame, worker de visão e alinhamento explícito de clocks/poses |
| `adapters.px4.visual` | Especialização mínima do backend existente: yaw com qualidade e referência de heading |
| `simulation.balloon_mission` | Sensor sintético/planta Q1, cenários e truth separados da porta observada |
| `validation.visual_px4_probe` | Transporte exclusivamente em memória e ligação de pixels arquivados às interfaces |
| `scripts/q2_mission_analyze.py` | Verificações independentes dos registros e gráficos |

### Contratos e referenciais

`VisualPacket` combina `FrameObservations`, timestamp de fonte normalizado,
`BodyPose` compatível e indicação explícita de mapeamento temporal validado
(default false). `BodyPose` exige posição, heading, roll e pitch finitos. Atitude
ausente não é substituída por zero. Somente o caminho cinemático explicitamente
nivelado atesta roll/pitch zero. O buffer interpola dentro de brackets observados
com lacuna <=0,10 s; não extrapola. Igualdade numérica admite 1 ns, sem crédito
adicional de permanência. A época é obrigatória.

O local herdado do PX4 é **North/East/Up**, com heading positivo de North para
East (clockwise de cima). É uma base de mão esquerda; FLU é de mão direita.
Em nível e heading h:

```text
v_local = [cos(h)*vx_body + sin(h)*vy_body,
           sin(h)*vx_body - cos(h)*vy_body,
           vz_body]
p_target_local = p_body_observed + transform(v_target_body)
```

A forma geral usa atitude FRD→NED observada e as mudanças de base FLU↔FRD e
NED↔NEU; a inversa é a transposta da transformação ortogonal. Isso não é uma
rotação física de reflexão: as duas bases possuem handedness diferente.
Não trocar silenciosamente East/North por convenção ENU. O adaptador continua
invertendo apenas Z ao publicar NED, como Q1. O heading da referência usa a mesma
convenção do PX4. A transformação óptico→FLU Q2-02 permanece inalterada.

A translação da câmera é parâmetro injetado do controlador e deve concordar com
`configs/perception.yaml`; o probe confere essa igualdade. O perfil atual supõe
câmera frontal com os eixos já validados na Q2-02. Roll/pitch/heading são radianos;
posição é metro e velocidade m/s. Z representa elevação relativa à pose inicial
observada, não altura absoluta certificada ao piso. Posição do corpo e montagem
devem usar o mesmo datum; inclinação e ponto virtual de altura exigem validação
na integração real.

### Identidade e associação

Cada observação válida é transformada pela pose observada no instante da imagem.
O tracking filtra qualidade e incerteza totais (imagem+pose+ângulo), usa cor como
compatibilidade e distância local como custo. Gates e margem de ambiguidade
consideram incertezas da observação e do histórico. Correspondência exige
unicidade nos dois sentidos, antes de atualizar qualquer alvo. Uma média
exponencial e oito posições recentes estabilizam o histórico; não há estimador
de mapa ou reidentificação complexa. O movimento lento controlado é testado;
movimentos/deslocamentos além da associação confiável provocam perda/ambiguidade.

IDs `balloon-NNNN` duram toda a missão e diferem de `frame:index` da percepção.
Estados: candidato, confirmado (>=3 observações), selecionado, perdido,
visitado, inválido/ambíguo. A memória de visitados não expira. Reencontro compatível
preserva ID; novo candidato que possa ser um alvo perdido/visitado não ganha nova
identidade automaticamente. Em ambiguidade a FSM estabiliza e tenta recuperação
limitada; não avança nem soma permanência. Alvos da mesma cor são distinguidos
geometricamente; alvos já visitados continuam obstáculos conhecidos.

### FSM, controle e temporização

```text
IDLE → PREFLIGHT → TAKEOFF → SEARCH → SELECT_TARGET → ALIGN → APPROACH
 → HOLD → RETREAT → NEXT_TARGET → SEARCH ... → LAND → COMPLETED
ALIGN/APPROACH/HOLD → RECOVER → ALIGN
falha → ABORT → FAILED; cancelamento → ABORT → ABORTED
```

Busca inicial gira yaw sem translação exploratória; limites de tempo, rotação,
volume, altitude e deslocamento são configurados. Escolha é determinística por
distância observada, qualidade, ordem de cores e ID. A aproximação só começa após
alinhamento estável e confirmação da identidade. Controle proporcional usa erro
de clearance, desalinhamento angular e vertical da câmera. Gera posição local,
velocidade feed-forward, aceleração nominal e heading em `VisualReference`.
Referências normais têm saturação de velocidade/aceleração/yaw e horizonte/step
limitados. Posição, velocidade e referência não são intercambiadas.

O limite inferior inteiro da incerteza participa da margem de avanço, com
velocidade observada, velocidade comandada, latência/horizonte e distância de
parada. Recuo é um estado separado, com heading fixado, distância observada e
corredor explicitamente verificado. O segmento de referência verifica volume e
afasta-se de todos os balões conhecidos não selecionados, inclusive cores não
alvo/visitados/perdidos, usando envelope esférico conservador de 0,60 m e margem.
Não existe detector geral de obstáculos: percepção ausente não significa espaço
livre. `SafetyContext` inicia com volume/corredores **não verificados** e bloqueia
progressão até sua verificação em cenário controlado.

`ContinuousHover` e `TelemetryGuard` são os da Q1. A condição exige identidade
selecionada, frame novo/válido/atual, banda completa de incerteza autorizada,
alinhamento, rapidez <=0,08 m/s, telemetria válida e ausência de colisão observada.
Imagem a 10 Hz e controle a 20 Hz no laboratório: ticks sem frame novo não somam
tempo; recebimento explicitamente repetido invalida/reinicia. Lacunas acima de
0,20 s, dados inválidos, mudança de identidade, banda/rapidez violada, perda de
telemetria ou colisão reiniciam o intervalo. O tempo é diferença entre timestamps
de imagens novas no relógio da planta, não contagem de frames nem parede.

Frenagem de emergência congela posição observada e zera o feed-forward, sem
repetir referência de avanço. Sob perda de telemetria usa explicitamente a
**última pose válida** como referência fixa; não preenche sensores ausentes.
A frenagem física permanece limitada pelo backend; não se afirma parada
instantânea nem slew normal em comandos de emergência. A inércia/margem deverá
ser medida no PX4. Saturação de referência não certifica resposta da planta:
pico observado ~0,203 m/s para referência limitada a 0,18 m/s fora do HOLD.

Visita só é registrada após permanência completa e recuo confirmado. No perfil
de desenvolvimento nunca é uma neutralização oficial. Finalização usa
`request_safe_interrupt('q2_final_landing')`, caminho existente de pouso virtual/
AUTO_LAND e confirmação de pouso+desarme, com contato atual e vz pré-contato
<=0,15 m/s. Sucesso exige quantidade concluída e evidências finais; cancelamento
e falha permanecem distintos. Clock/época inutilizável gera falha explícita com
confirmação inconclusiva, sem loop ilimitado ou sucesso presumido.

### Perfis, supervisão e integração

Desenvolvimento: clearance proxy alvo 0,90 m, intervalo autorizado [0,65;1,15] m,
limite de avanço 0,55 m. Aproximadamente 1,39 m câmera-centro alinhado, com ~100 px
de silhueta e amplo campo de visão; referência Q2-02 a 0,45 m ainda era visível e
a 0,35 m foi recortada. A margem é maior que discrepância de proxy observada
(~0,124 m), erro monocular local e orçamento de latência/frenagem; continua
hipótese de engenharia, sem garantia do envelope completo.

Oficial: `0 < clearance <=0,05 m`, >=60 s, banda inteira compatível e flag de
certificação. Execução é bloqueada antes de qualquer conexão/comando, exceto
fixture explicitamente cinemática de lógica. Nenhum parâmetro YAML desbloqueia
voo oficial. Seis validações pendem: envelope completo, referência independente,
incerteza curta, visibilidade, controle/latência e margem contra contato. Na
fixture o valor de clearance é artificial: a geometria verdadeira permanece
~0,90 m. O relatório não o apresenta como R04 validado.

`ObservationInbox` guarda apenas o último frame, contando descartes. `DetectorWorker`
processa fora do lock do heartbeat; fila é limitada a um job, erros são explícitos
e ausência de saída causa freshness/recovery. `ImageClockMapping` exige validade
externa e expira; não infere offset de timestamps de recepção. Um offset fixo
câmera-simulação/PX4-host não é válido sob pausa/rate change. Q2-04 deverá validar
continuamente a correlação e alimentar `PoseBuffer` com atitude completa.

O heartbeat/executor são os existentes em `RosTransport` a 20 Hz. A extensão
`VisualPX4Backend` publica heading desejado somente em ACTIVE; fora dessa fase
mantém heading observado. O hook padrão no backend Q1 mantém comportamento
anterior. Autorização SITL, prestream, ACKs, watchdogs, reset do estimador e pouso
continuam no backend existente, sem alteração de firmware/failsafe. A câmera
não deve executar OpenCV no callback/timer do heartbeat.


## Q2-04 — integração operacional e retomada temporal

A integração local em `adapters/px4/balloon_runtime.py` liga a câmera RGB e
CameraInfo da bridge ao worker OpenCV, inbox limitada, tracking e FSM Q2-03.
`VisualPX4Backend` conserva o caminho Offboard, preflight, ACK, watchdog e
AUTO_LAND existente. O transporte aceita tópicos extras somente de saída e
recusa a substituição de interfaces Q1. Posição/atitude de controle vêm do
PX4; a geometria Gazebo pertence exclusivamente ao avaliador separado.

O runtime Q2 exige `UXRCE_DDS_SYNCT=0` no container Q2: o timestamp DDS é hrt
PX4, atualizado pelo Gazebo, e a câmera usa a mesma época `/clock`. Essa
configuração segue o [guia PX4 para tempo de simulação](https://docs.px4.io/v1.18/en/ros2/user_guide).
O default de `inspect_sitl()` e o container Q1 continuam exigindo SYNCT=1.
O parâmetro altera tradução de relógio, sem modificar preflight/failsafes.
O runtime não usa o relógio ROS implícito do node como fonte da missão.

| Tempo | Origem e uso |
|---|---|
| Monotônico host | timeout, recepção, scheduling, ACK e watchdog backend |
| Realtime host | somente guarda de salto do relógio de parede do backend |
| Gazebo `/clock` | FSM, captura RGB, permanência e pose PX4 em segundos |
| Cabeçalho RGB | timestamp de captura Gazebo, preservado |
| PX4 odometria | `timestamp_sample` em µs, posição e quaternion atômicos |
| PX4 atitude | Hamilton wxyz FRD→NED, q válido e contador de reset |
| XRCE TimesyncStatus | diagnóstico histórico; no modo direto não define a época |

`SimTimeLink` exige amostras de relógio e fonte antes da prontidão. Verifica
pausa via recepção host ≤0,15 s, época e idade de cada amostra; um reset de
`/clock` é fatal. A taxa sim/host é medida, sem presumir igualdade no modo
compartilhado. No caminho histórico XRCE a banda [0,95;1,05] continua necessária.
Não há clamp de timestamp nem substituição de sensor ausente.

O backend Q2 converte fontes para watchdog por pares observados host/sim,
conservando os limites originais: posição/ACK 0,25 s, estado/pouso 1,5 s. A
odometria/imagem da missão tem seus limites mais curtos próprios.
`SimulationRosTransport` modifica somente timestamps enviados no fio; o
relógio real do backend continua separado. `wire_messages.jsonl` registra
publicações reais e mede heartbeat, em vez de inferi-lo de chamadas do timer.

`ObservedPoseBuffer` interpola posição e quaternion por SLERP, sem extrapolação
e com bracket máximo0,10 s. Clock/pose e tick da missão usam o mesmo lock. Uma
pose que chega antes do `/clock` fica pendente até o instante de captura estar
no passado observado; seu carimbo permanece intacto. Startup aguarda também
estado e pouso frescos, por no máximo15 s, antes de preparar o voo.

O TAKEOFF usa o quintico Q1 para1,2 m, com os limites configurados de velocidade
e aceleração. Os demais estados reutilizam tracking/FSM/controle visual Q2-03.
As bandas conservadoras são [0,65;1,15] m, nominal0,90 m, mínimo avanço0,55 m.
Elas medem proxy AABB, sem certificar envelope externo completo ou R04.

A referência independente usa coletor Gazebo separado a20 Hz solicitados e
análise offline em `validation/balloon_live.py`; nunca entra na autonomia.
A análise verifica todos os balões em cada pose de referência amostrada, além
dos intervalos por imagens novas, identidade, telemetria, clocks e banda.
Sem sensor de contato/envelope completo, separação positiva amostrada não
certifica ausência absoluta de colisão entre amostras.

Evidências históricas A/B: `logs/q2_04_run01/`. Recuperação sem voo:
`logs/q2_04_recovery01/`. Retomada e decisões anteriores aos ensaios:
`logs/q2_04_resume01/`, especialmente `time_mode_decision.md` e `progress.md`.

No relógio direto, snapshots de clock/pose/associação usam o mesmo lock do tick.
Uma odometria que chega antes de seu `/clock` é guardada com o timestamp
original, mas só fica disponível quando aquele instante já foi observado.
Isso evita falsos futuros por ordem entre tópicos, sem extrapolar ou reescrever
capturas. Startup requer também a primeira posição/status/pouso fresca.
Os TTLs originais por tópico continuam distintos dos limites de pose e imagem.

Pose indisponível fornece medições INVALID sem valores e sem timestamp de fonte
fabricado. Uma falha do backend/clock operacional encerra o caminho nominal;
o shutdown reutiliza a interrupção existente e conserva a recepção por até65s
adicionais para observar pouso/desarme se o primeiro supervisor perdeu o link.
Sem observação fresca, a conclusão permanece indisponível. Não há comando
forçado nem alegação de pouso com base apenas em ACK; os failsafes PX4 continuam
responsáveis durante perda de comunicação.

Renderização é parte da infraestrutura de aquisição: GPU exposta ao container
não implica que Ogre a selecione. O perfil Q2 fornece um ICD GLVND explícito
para a biblioteca NVIDIA já presente. A câmera mantém640×480/15Hz configurados;
suas frequências reais e gaps são medidos, separados do controle20Hz host e
dos relógios de captura em simulação. Q1 e sua seleção gráfica não mudam.

Q2-60S-FINAL: `ClockedVisualPX4Backend` captura origem NED pela mediana de uma
janela observada estável; `ORIGIN_WAIT` ocorre após restauração normal do modo
ocioso e antes do prestream/armamento. O backend Q1 mantém sua implementação.
A FSM aceita `Limits.takeoff_z_margin_m` opcional (default0,03m, development até
0,10m), exclusivamente no corredor inicial PREFLIGHT/TAKEOFF, velocidade<=0,15m/s,
até o primeiroZ>=0,15m, latched. A origem permanece fixa; dados de referência
Gazebo continuam restritos à validação independente offline. TTLs não mudam.
