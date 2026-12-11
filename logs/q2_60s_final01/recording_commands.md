# Tutorial manual — Q1 e Q2 em Docker SITL

Executar da raiz:

```bash
cd '/home/edutrips/Documentos/poli/projeto sistemas embarcados'
```

Nunca executar Q1 e Q2 juntos. Uma missão por vez; guardar cada gravação em pasta
nova. Os diretórios desta entrega são evidências e não devem ser reutilizados.
Q2 usa o perfil development conservador: proxy nominal1,20m, banda[0,65;1,55]m,
sem certificação5cm; os mínimos de separação não foram reduzidos.

Os exemplos `gravacao_q1_01`, `gravacao_q2_5s_01` e `gravacao_q2_60s_01` devem
estar ausentes antes de começar. Não há scripts novos de encapsulamento.

## QGroundControl e Gazebo

QGC deve permanecer conectado durante a missão. Abrir apenas se não estiver
aberto (a conexão já existe na sessão desta entrega):

```bash
/home/edutrips/Downloads/QGroundControl-x86_64.AppImage
```

Em terminal separado, GUI do mesmo servidor (Q1 OU Q2):

```bash
./scripts/gazebo-gui.sh
```

A GUI exige sessão X11/DISPLAY/xauth, conforme o próprio script. Ao trocar Q1/Q2,
fechar a janela GUI e reabri-la após iniciar o outro servidor. Não clicar Reset
Simulation. GUI foi validada passivamente na etapa anterior; os voos desta
entrega usam servidor headless. O impacto da GUI em um voo completo é limitação
remanescente; o voo headless é a configuração reproduzida.

## Q1 — iniciar, executar e encerrar

Após confirmar ausência de missão ativa, pouso e desarme do ambiente anterior:

```bash
.venv/bin/python scripts/q2_sim.py q1
mkdir -p logs/gravacao_q1_01
docker exec p2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py diagnose --backend px4 --output /workspace/logs/gravacao_q1_01/diagnose.json
```

Abrir QGC e, opcionalmente, GUI pelos comandos acima. Confirmar no diagnóstico
preflight aprovado, sem readiness_reasons, solo/desarme e DDS sincronizado.
Q1 usa sua sincronização padrão; não aplicar a ele os comandos SYNCT=0 de Q2.
Missão Q1: quadrado1,5m, altitude1,8m, quatro permanências60s:

```bash
docker exec p2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py mission --backend px4 --allow-sitl-flight --config /workspace/configs/square.yaml --mission-config /workspace/configs/mission.yaml --output /workspace/logs/gravacao_q1_01/official.csv
```

Depois da conclusão, confirmar estado fresco:

```bash
docker exec p2-simulator /opt/px4-gazebo/bin/px4-listener vehicle_status -n 1
docker exec p2-simulator /opt/px4-gazebo/bin/px4-listener vehicle_land_detected -n 1
```

Exigir arming_state1, landedTrue e ground_contactTrue, sem missão ativa. Encerrar
ambos os ambientes por guard passivo (não inicia missão):

```bash
.venv/bin/python scripts/q2_sim.py stop
```

O guard verifica Q1 e Q2 antes de parar Q2; para Q1, após o guard passar, executar:

```bash
docker stop p2-simulator
```

Q1 já foi validada e gravada pelo usuário; não foi repetida nesta entrega.
Comandos Q1 são os documentados na validação anterior; sua execução completa e
a troca Q1↔Q2 não foram repetidas agora. Nenhuma mudança na captura/backend Q1.

## Q2 — iniciar e preparar

A transição guardada para Q2 verifica ambos os containers e para Q1.
Depois de uma missão completa, o drone pode ficar no ponto final olhando apenas
um alvo. Para voltar à cena inicial de gravação, confirmar solo/desarme e
ausência de missão, então usar stop antes de start (não Reset Simulation):

```bash
.venv/bin/python scripts/q2_sim.py stop
```

Iniciar:

```bash
.venv/bin/python scripts/q2_sim.py start
mkdir -p logs/gravacao_q2_preflight_01
```

Abrir QGC se necessário. Confirmar solo/desarme/preflight/GCS:

```bash
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-listener vehicle_status -n 1
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-listener vehicle_land_detected -n 1
docker top p2-q2-simulator -eo pid,args
```

Uma instância PX4/Agent e uma bridge. Se a bridge estiver ausente, iniciar:

```bash
docker exec -d p2-q2-simulator bash -c 'exec /workspace/scripts/q2_bridge.sh > /workspace/logs/gravacao_q2_preflight_01/bridge.log 2>&1'
```

Não iniciar segunda bridge se `parameter_bridge` já estiver presente.
Confirmar configuração:

```bash
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-param show UXRCE_DDS_SYNCT
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-param show MPC_LAND_SPEED
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-param show MPC_LAND_CRWL
```

Valores Q2 esperados:0 /0,1 /0,1. Se diferirem, SOMENTE no solo/desarmado,
sem missão ativa, aplicar os valores normais conservadores:

```bash
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-param set MPC_LAND_SPEED 0.1
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-param set MPC_LAND_CRWL 0.1
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-param set UXRCE_DDS_SYNCT 0
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-uxrce_dds_client stop
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-uxrce_dds_client start -t udp -h 127.0.0.1 -p 8888
```

Se nav_state14/preflightFalse após auto-disarm, com solo/desarme frescos,
restaurar o modo ocioso normal antes do diagnóstico passivo:

```bash
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-commander mode auto:loiter
```

Isso não arma nem ignora preflight. O adaptador também restaura Loiter durante
prepare, mas a auditoria passiva exige preflight previamente aprovado.
Física conservadora (solo, antes do ensaio):

```bash
docker exec p2-q2-simulator bash -c 'gz service -s /world/q2_balloons/set_physics --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean --timeout 5000 --req "real_time_factor: 0.75 max_step_size: 0.004"'
```

Abrir GUI agora se for usá-la na gravação; realizar o passivo com a mesma carga
pretendida. Em outro terminal, após a pasta da missão/passiva aparecer, snapshots:

```bash
xdg-open logs/gravacao_q2_preflight_01/passive/index.html
```

São imagens original/anotada salvas a cada5sHOST, HTMLrefresh2s; não vídeo15Hz.
A câmera/detector inicia com a CLI passiva ou missão, sem processo extra.
Diagnóstico passivo curto e gate atual:

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_mission.py --backend px4 --passive --config /workspace/configs/balloon_demo60.yaml --duration 15 --output /workspace/logs/gravacao_q2_preflight_01/passive
.venv-vision/bin/python scripts/q2_live_analyze.py --runtime-recovery --minimum-duration 15 --attempt logs/gravacao_q2_preflight_01/passive --output logs/gravacao_q2_preflight_01/gate.json
```

Prosseguir apenas com PASS_INTEGRATION, preflight/GCS/posição válidos e volume
controlado sem mudança de geometria. A captura estável é revalidada antes do
armamento; nunca usar truth como entrada da missão. Um gate histórico não libera
um startup alterado.

## Q2 — executar uma das missões

5 segundos, configuração original aprovada e margem histórica3cm:

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_mission.py --backend px4 --config /workspace/configs/balloon_mission.yaml --allow-sitl-flight --controlled-volume-verified --gate-a /workspace/logs/gravacao_q2_preflight_01/gate.json --output /workspace/logs/gravacao_q2_5s_01
```

Essa alternativa conserva a sensibilidade histórica ao datum durante a decolagem.
Para duração5s com a tolerância operacional corrigida desta entrega (variante
não executada em voo nesta sessão), usar:

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_mission.py --backend px4 --config /workspace/configs/balloon_demo60.yaml --hold 5 --allow-sitl-flight --controlled-volume-verified --gate-a /workspace/logs/gravacao_q2_preflight_01/gate.json --output /workspace/logs/gravacao_q2_5s_demo_01
```

60 segundos contínuos por alvo (perfil conservador corrigido, sem5cm oficial):

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh /workspace/.venv-vision/bin/python /workspace/scripts/q2_mission.py --backend px4 --config /workspace/configs/balloon_demo60.yaml --allow-sitl-flight --controlled-volume-verified --gate-a /workspace/logs/gravacao_q2_preflight_01/gate.json --output /workspace/logs/gravacao_q2_60s_01
```

Para mostrar snapshots durante a missão:

```bash
xdg-open logs/gravacao_q2_60s_01/index.html
```

Aguardar terminal, summary.json, pouso e desarme. Antes de nova missão, verificar
Loiter/preflight e criar novo passivo/gate se houve restart ou alteração de carga.
Não reutilizar destinos. Não rodar as duas missões simultaneamente.

## Cancelar com supervisão

Os comandos acima usam `docker exec` sem PTY. Ctrl-C no cliente Docker NÃO é
confirmação de SIGINT no processo remoto. Para cancelamento seguro, em outro
terminal localizar o PID DENTRO do container:

```bash
docker exec p2-q2-simulator ps -eo pid,args
```

Identificar exclusivamente a linha Python de `/workspace/scripts/q2_mission.py`
da missão ativa (não PX4/Agent/bridge/coletor). Substituir PID pelo inteiro lido:

```bash
docker exec p2-q2-simulator kill -INT PID
```

Para Q1, a mesma sequência com `p2-simulator` e o processo `px4_cli.py mission`.
SIGINT/SIGTERM são tratados pelo controlador e solicitam AUTO_LAND. Se executar
a missão manualmente com `docker exec -it`, Ctrl-C uma vez na PTY também envia
SIGINT; essa variante interativa não foi exercitada nesta sessão.

Não repetir sinais nem usar SIGKILL, docker stop, Reset Simulation ou matar
PX4/Agent em voo. Aguardar confirmação fresca nos dois listeners:

```bash
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-listener vehicle_status -n 1
docker exec p2-q2-simulator /opt/px4-gazebo/bin/px4-listener vehicle_land_detected -n 1
```

Exigir arming_state1, landedTrue e ground_contactTrue. Encerramento do processo
sozinho não confirma segurança. Se link caiu, manter PX4 e observar seu failsafe;
ausência de confirmação não autoriza parar o servidor.

## Encerrar Q2 ou alternar para Q1

Somente após ausência de missão e solo/desarme frescos:

```bash
.venv/bin/python scripts/q2_sim.py stop
```

Ou parar Q2 e iniciar Q1 existente com guard:

```bash
.venv/bin/python scripts/q2_sim.py q1
```

Para voltar a Q2: encerrar missão Q1, confirmar solo/desarme, fechar GUI antiga,
executar `q2_sim.py start` e repetir o diagnóstico Q2. O guard recusa troca com
missão ativa ou estado ausente/antigo. Fechar QGC por último pela janela normal.

## Evidência independente opcional da gravação

Iniciar antes da missão em outro terminal (não fornece dados ao controlador):

```bash
docker exec p2-q2-simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/q2_reference_stream.py --output /workspace/logs/gravacao_q2_60s_reference.jsonl --duration 1000
```

Após pouso/desarme, encerrar só esse coletor por SIGTERM no seu PID e analisar:

```bash
MPLCONFIGDIR=/tmp/q260-plots .venv-vision/bin/python scripts/q2_live_analyze.py --attempt logs/gravacao_q2_60s_01 --reference logs/gravacao_q2_60s_reference.jsonl --geometry logs/q2_04_resume01/reference_geometry.json --output logs/gravacao_q2_60s_analysis
```

Referência válida para a geometria atual, sem reposicionamentos. Auditor registra
separação geométrica amostrada; não há sensor de contato nem certificação do
envelope físico completo. Resultados e comandos efetivamente testados desta
entrega serão registrados no report.txt, sem atribuir ao Q1 ou GUI testes novos.

### O que foi exercitado

| Comando/fluxo | Evidência e limite |
|---|---|
| CLI passiva15s + auditor | passive01 e passive02, PASS24/24 cada, perfil corrigido |
| Missão60s com config nova | full60_01/02 abortados seguros; full60_03 aprovado PASS_MULTI_TARGET_SITL,3x60,060s; consultar report.txt final |
| Coletor independente + auditor | Executados para as tentativas desta sessão; somente análise offline |
| Restauração normal auto:loiter no solo | Executada após full60_01, preflight recuperado em passive02 |
| Listeners status/land, parâmetros e processos | Executados nesta sessão |
| Visualização câmera | PNG anotado atual inspecionado; index.html gerado; abertura browser documentada na etapa anterior |
| Missão5s original | dev04 anterior aprovado, preservado porSHA256; não repetido agora |
| Missão5s com config demo e --hold5 | Variante disponível, não executada em voo agora |
| Q1 completa | Já validada/gravada pelo usuário; comandos históricos, não repetidos nesta sessão |
| q2_sim start/stop/q1 e bridge startup | stop/start e bridge foram executados nesta sessão após gate com apenas1alvo visível; guard coberto porunittest; transição completa paraQ1 não repetida |
| GUI | Etapa anterior:15s passivoPASS24/24; nenhum voo completo com GUI nesta entrega |
| QGC | LinkGCS conectado observado; não aberta segunda instância |
| Ajustes físicos/parâmetros | Valores0/.1/.1 preservados e inspecionados; física.75/.004 reaplicada após restart; aplicação dos parâmetros exercitada na etapa anterior |
| Cancelamento manual aéreo porSIGINT | Não provocado voo extra; caminho de aborto/AUTO_LAND exercitado pelo abortofull60_01; handlersSIGINT/SIGTERM presentes |

Os nomes de gravação são destinos novos de exemplo, não execuções já realizadas.
O resultado final do voo60s e suas limitações prevalecem no report.txt.
Aceito: full60_03,281,736sSIM/375,651sHOST,green→red→blue,60,060s contínuos
cada,zero duplicatas e pouso/desarme; análise independentePASS. Voos semGUI.
