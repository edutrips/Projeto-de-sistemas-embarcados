# Arquitetura Python — CORE-01

Fundação implementada para os dois projetos da PSI3442. Inclui contratos,
relógios, configuração da Questão 1, backend inerte, gerador matemático,
simulador cinemático offline e CLI. A execução da missão e o controle de
aeronave continuam fora do escopo.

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
| `mission` | Sequência de estados e seleção de objetivos | Planejado |
| `estimation` | Estimar posição, velocidade, distância e incerteza | Planejado |
| `perception` | Detecção, classificação e identidade de balões | Planejado |
| `supervision` | Prontidão operacional, continuidade do pairado, limites e falhas | Planejado |
| `telemetry` | Registro, correlação temporal e exportação de evidências | Planejado |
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
    M[Missão e supervisão futuras] -.-> PORT
    M -.-> CLOCK
    M -.-> CFG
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
apenas o relógio de teste. `MissionTimer` mede duração desde sua construção,
rejeitando mudança de época ou retrocesso. Ele não confirma permanência contínua:
o futuro monitor precisará verificar cada amostra, lacunas e limites, reiniciando
a contagem quando necessário. Um futuro relógio de simulação implementará `Clock`;
reiniciar o simulador deverá criar nova época e novo temporizador. Timestamps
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
estado local, adaptador e tempo; missão, controle, supervisão e registro ainda
precisam de implementação e atualização explícita da alocação no modelo.
