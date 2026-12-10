# Diagnóstico — CORE-01 / SIM-01B / SIM-01C

Comece com `.venv/bin/p2-drone diagnose`. A saída identifica o interpretador,
ambiente virtual, pacote instalado, PyYAML e backend. Ela não testa conectividade
com ROS 2, Docker ou drone. `Pronto para voo: False` e `Posição: unavailable`
são resultados esperados do backend inerte.

| Sintoma | Investigação |
|---|---|
| `p2-drone` não encontrado | Ativar `.venv` ou usar `.venv/bin/p2-drone`; instalar `-e .` |
| `No module named p2_drone` | Confirmar interpretador e instalação do src layout |
| PyYAML ausente | Instalar dependências declaradas no venv; `diagnose` continua disponível |
| Falha de DNS no pip | Usar wheels previamente obtidos ou procedimento offline do manual |
| YAML rejeitado | Ler erro com caminho e conferir campos, unidades e números |
| Comando `run` desconhecido | Funcionalidade planejada; não disponível em CORE-01 |
| Pedido de pouso retorna `UNSUPPORTED` | Comportamento correto do backend de teste |
| Arquivos de `core` somem do Git | Conferir exceção `!src/p2_drone/core/` no `.gitignore` |

## Diagnóstico independente

## Simulação SIM-01B

Execute sem infraestrutura externa e confira perfil e caminho de configuração:

```bash
.venv/bin/p2-drone simulate --config configs/square_dev.yaml --sim-config configs/simulation.yaml --output /tmp/simulation_dev.csv
```

Confirme `profile_type`, `seed`, `perturbations_enabled` e a coluna
`timestamp_s`. O modo padrão desativa ruído e aceleração externa. Com perturbações
ativas, a mesma seed e configuração reproduzem as amostras; outra seed altera o
ruído. O estado verdadeiro alimenta a integração e as métricas; somente posição
e velocidade observadas chegam ao cálculo de aceleração de controle.

Se o movimento parecer saturado, reveja `max_horizontal_speed_mps`,
`max_vertical_speed_mps`, `max_acceleration_mps2` e `time_step_s` em
`configs/simulation.yaml`. Saturação é explícita e pode aumentar o erro de
seguimento. Ajustar limites do simulador não aprova parâmetros de voo. Os máximos
reportados são medidos em todos os passos internos, enquanto RMSE/erros são
avaliados nos instantes amostrados e usam ground truth.

Contato `impact` ou `resting_constraint` informa apenas a aplicação da restrição
matemática do plano z=0; não é evidência de pouso físico seguro. Erros de YAML
aparecem como `Falha na simulação` com status 2; confira campos obrigatórios,
valores finitos e limites compatíveis com as condições iniciais.

## Visualização SIM-01C

| Sintoma | Investigação |
|---|---|
| `Matplotlib não está funcional` | Instale `.venv/bin/python -m pip install -e '.[visualization]'` no venv |
| `backend ... não oferece janela gráfica` | Sessão pode não ter display; use `--save-figure arquivo.png` |
| CSV rejeitado | Confira cabeçalho único, timestamps finitos e estritamente crescentes, e identidade de perfil consistente |
| Séries/erros ausentes no gráfico | O CSV não contém esses campos; a interface deixa o dado indisponível em vez de preencher com zero |
| `--config` exige sim config | Passe `--sim-config configs/simulation.yaml`; para logs existentes use `--input arquivo.csv` |
| Imagem não é criada | Verifique permissão/diretório do destino e extensão; saída é PNG |

Reproduza em modo sem janela com `--save-figure`; os testes validam o cabeçalho
PNG e importação preguiçosa do Matplotlib. Para janela interativa, use um backend
como TkAgg/QtAgg e uma sessão gráfica ativa. A velocidade escala apenas o
relógio de apresentação; se precisar depurar valores, compare timestamps do CSV
e os painéis de série temporal.

Execute separadamente os arquivos `test_types.py`, `test_config.py`,
`test_clock_backend.py` e `test_cli.py`, conforme o manual. Tipos e relógio não
dependem do parser YAML. No backend, conexão em memória não disponibiliza
sensores nem habilita voo. Telemetria inválida deve conservar o motivo, e a
ausente não deve ser substituída por zeros.

Para validar um perfil, use:

```bash
.venv/bin/p2-drone validate-config --config configs/square.yaml
```

Use ponto decimal em YAML. Strings como `"1.80"`, booleanos no lugar de números,
`.nan`, `.inf`, valores negativos para limites, chaves repetidas, tags de
objetos Python e campos extras são rejeitados. O erro sai em stderr com status
2. Unidades devem ser exatamente `m`, `m/s`, `rad`, `s`, `Hz`. Conversão implícita
de centímetros ou referencial NED não faz parte do carregamento.

## Missão Q1 — MISSION-01

| Sintoma | Verificação |
|---|---|
| `preflight_*` | Capacidades, prontidão, origem observada, GROUNDED e `BackendStatus` com referencial/solo conhecidos |
| `takeoff_timeout` / `transit_timeout` | Confronte referência e observação no CSV; tempo nominal sozinho não comprova chegada |
| `hover_timeout` | Veja erros XY/Z, rapidez 3D, resets, invalidade e lacunas; não aumente tolerâncias para aprovar |
| `telemetry_timeout` | Observe idade, conexão, source_timestamp e validade por campo; repetição não acumula permanência |
| `timestamp_backwards` / troca de domínio | A FSM aborta; adaptador deve normalizar épocas e detectar reinício |
| `landing_timeout_inconclusive` | Falta contato, GROUNDED, status atual, origem estabilizada ou vz pré-contato; z=0 e vz=0 isolados não confirmam |
| `touchdown_vertical_speed_exceeded` | Consulte a velocidade antes do clamp em `.summary.json`; não use a velocidade zerada no solo |
| `abort_confirmation_timeout` | Ação foi solicitada mas não confirmada; resultado FAILED e pouso não presumido |
| `--backend px4` rejeitado | Usar ambiente ROS do container; voo exige `--allow-sitl-flight` e identificação SITL válida |

Reproduza falhas essenciais com `test_mission.py`; para cancelamento real da
CLI use `--cancel-after 14`. Campos observados e ground truth estão em arquivos
separados; eventos registram comandos e resultados, não só transições. Cada
intervalo concluído aparece uma vez como `hover_complete` no arquivo de eventos.

## Telemetria e comunicação

O adaptador PX4 registra separadamente
timestamp da fonte, recepção no consumidor, domínio/época do relógio, qualidade
por campo, referencial e motivo de invalidação. Calibrar transformação espacial
e temporal antes de calcular atrasos, erros ou velocidade. Medir taxa efetiva,
latência, jitter, lacunas e perda de enlace; não inferir atualidade apenas porque
uma amostra chegou. `VALID` não significa que uma amostra continua recente.

Pedidos aceitos precisam de confirmação correlacionada. Perda de conexão,
timeout, reinício de relógio e dados parciais devem ser injetados primeiro em
testes sem voo. O monitor MISSION-01 já reinicia a contagem em violações, repetição e lacunas;
os testes de falha permanecem sem voo. Transporte e correlação PX4 estão
implementados; consultar a seção seguinte e o manual para diagnóstico real.

## PX4-01 — diagnóstico objetivo

Use os comandos completos de `MANUAL.md`. `diagnose --backend px4` verifica
ambiente/formatos/telemetria sem armar. No host sem ROS, a indisponibilidade é
esperada; execute pelo entrypoint ROS com o Python do container.

| Resultado/motivo | Verificação e ação |
|---|---|
| `XRCE local/sincronizado não confirmado` | Aguardar inicialização; consultar `px4-uxrce_dds_client status` dentro do container; não iniciar outro agente |
| `No connection to the GCS` / preflight não aprovado | Conectar QGroundControl ao X500 Docker; consultar `px4-commander check`; não desabilitar verificações |
| Tópico incompatível/ambíguo | Conferir `ros2 topic list -t`, versões de `px4_msgs` e firmware; não remover sufixos por tentativa |
| Hash de formato incompatível | Recusado antes do voo; definições e firmware precisam coincidir; a consulta usa nome uORB sem versão |
| Mais de um endpoint/participante/publicador de controle | Encerrar o cliente concorrente identificado; conferir processos do host; não iniciar PX4 duplicado |
| `estimator_reference_reset` / `source_clock_backwards` | Origem/época perdeu validade; execução interrompida; nova missão exige nova captura no solo |
| `command_rejected` / `command_ack_timeout` | Consultar ACK no JSON PX4 e preflight no GCS; envio não confirma execução |
| `communication_watchdog` | Posição >0,25 s, inválida ou flags lentos expirados; movimento cessa; ação de pouso pode ser não confirmada |
| `offboard_or_arming_lost` / `heartbeat_watchdog` / `reference_watchdog` | Inspecionar navegação, armamento e lacunas registradas; com enlace, solicita LAND |
| vz pré-contato null | Não houve amostra válida anterior à borda do detector; não usar velocidade após contato como substituta |
| Arquivo de saída não gravável | Transporte encerra antes da exportação; corrigir caminho/permissões e preservar os logs existentes |

Comandos passivos úteis, a partir do host:

```bash
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh bash -c '/opt/px4-gazebo/bin/px4-ver all; /opt/px4-gazebo/bin/px4-commander check; /opt/px4-gazebo/bin/px4-uxrce_dds_client status'
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh bash -c 'ros2 topic info -v /fmu/out/vehicle_local_position_v1; ros2 interface show px4_msgs/msg/VehicleLocalPosition'
docker compose logs --tail 80 simulator
```

O failsafe atual de perda Offboard é Position (`COM_OBL_RC_ACT=0`, prazo 1 s),
sem garantia de pouso em perda total. Este marco não alterou esses parâmetros
nem validou falhas em voo; ensaios de falha são automatizados sem veículo.
