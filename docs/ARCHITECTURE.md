# Arquitetura Python — CORE-01

Fundação implementada para os dois projetos da PSI3442. Inclui contratos,
relógios, configuração da Questão 1, backend inerte, gerador matemático,
simulador cinemático incremental, FSM Q1 e CLI. A missão foi validada somente
no backend cinemático local; integração com aeronave continua pendente.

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
| `adapters.mock` | Conexão em memória, telemetria indisponível e erros explícitos | Implementado |
| `cli` | Inspeção, validação, planejamento, simulação e visualização | Implementado; gráfico importado sob demanda |
| `mission` | FSM Q1, qualidade temporal, permanência, falhas, logs e agendador cinemático | Implementado em MISSION-01 |
| `estimation` | Estimar posição, velocidade, distância e incerteza | Planejado |
| `perception` | Detecção, classificação e identidade de balões | Planejado |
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
    PX4[Adaptador PX4 futuro] -.-> PORT
    DJI[Adaptador DJI futuro] -.-> PORT
    PX4 -.-> INFRA[Infraestrutura existente PX4 / Gazebo / ROS 2]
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

## Contrato para PX4-01A

O adaptador futuro implementará `mission.interfaces.MissionBackend`, extensão
mínima de `core.interfaces.DroneBackend`. A FSM será reutilizada sem importar
ROS; o adaptador e seu agendador deverão prover:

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
com a cadência realmente exigida pelo PX4 e converter ENU/NED no adaptador. O
controle de referências, ACKs assíncronos e status devem ser atualizados sem
bloquear a FSM. Erros de comandos, telemetria >0,25 s, regressão de tempo,
timeouts e interrupção do operador devem seguir os testes deste marco. Não
expor `diagnostic_state()` à FSM: esse método existe só na avaliação cinemática.
Sem evidência confiável de contato/vz pré-contato, a versão atual não pode
concluir pouso; resolver aquisição/correlação no PX4 antes de declarar resultado.
Não há adaptador PX4 ou backend físico implementado nesta etapa.
