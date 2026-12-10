# P2 — Simulação de drone com PX4, Gazebo e ROS 2

Ambiente de simulação em contêiner para o projeto da disciplina **PSI3442 — Projeto de Sistemas Embarcados**.

O repositório reúne a infraestrutura utilizada para executar um drone **X500** em **PX4 SITL**, com **Gazebo Harmonic** como simulador físico e **ROS 2** para o controle autônomo Offboard. A interface gráfica é opcional; o simulador pode operar sem janela (*headless*).

> **Estado em 10/12/2026:** FSM Q1 validada no simulador cinemático; adaptador ROS 2/PX4 Offboard implementado e smoke autônomo de 1 m executado no Gazebo, com 3 s de permanência, pouso e desarmamento confirmados. Percurso quadrado completo no Gazebo e voo físico permanecem pendentes.

## 1. Arquitetura

```text
                  Computador Linux
                       │
        ┌──────────────┴──────────────────┐
        │ Docker Compose                  │
        │                                 │
        │  simulator (obrigatório)         │
        │  ├── PX4 SITL (X500)            │
        │  ├── Gazebo Server (headless)    │
        │  ├── Micro XRCE-DDS Agent       │
        │  └── ambiente ROS 2             │
        │                                 │
        │  gui (opcional, NVIDIA + X11)    │
        │  └── Gazebo GUI (somente janela) │
        └──────────────┬──────────────────┘
                       │
                 QGroundControl
                 (opcional, host)
```

O contêiner `simulator` executa o servidor Gazebo e o PX4. O contêiner gráfico executa **somente `gz sim -g`** e se conecta ao servidor existente; não inicia outro PX4.

## 2. Pré-requisitos

### Para simular sem interface gráfica

- Computador **Linux x86-64** (ambiente validado em **Ubuntu 24.04**).
- **Docker Engine** funcionando.
- **Docker Compose v2** (`docker compose`, não necessariamente o comando antigo `docker-compose`).
- Conexão à internet para obter a imagem na primeira execução e espaço em disco para a imagem (aproximadamente **3,4 GB** na versão testada).

Instalação oficial:

- [Docker Engine para Ubuntu](https://docs.docker.com/engine/install/ubuntu/)
- [Plugin Docker Compose](https://docs.docker.com/compose/install/linux/)

Verifique a instalação:

```bash
docker --version
docker compose version
docker info >/dev/null && echo 'Docker OK'
```

Se aparecer erro de permissão no socket Docker, configure o acesso conforme a documentação oficial. **Não use `chmod 666 /var/run/docker.sock`.**

### Para a interface gráfica com NVIDIA (opcional)

Além dos requisitos acima:

- Sessão gráfica **X11** (`echo "$XDG_SESSION_TYPE"` deve retornar `x11`).
- Driver NVIDIA funcional no host (`nvidia-smi`).
- **NVIDIA Container Toolkit** instalado e configurado no Docker.
- Ferramenta `xauth` disponível no host.

Guias: [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html) e [Gazebo GUI em contêineres PX4](https://docs.px4.io/main/en/simulation/gazebo_container_gui).

Depois de instalar o Toolkit, o runtime pode ser configurado com:

```bash
sudo nvidia-ctk runtime configure --runtime=docker
sudo systemctl restart docker
```

**Atenção:** reiniciar o Docker pode interromper contêineres ativos. A GUI NVIDIA é uma conveniência adicional; **não é necessária** para a simulação headless. Máquinas com GPU Intel/AMD não devem usar o arquivo `compose.nvidia-gui.yaml` sem adaptação.

## 3. Obter o projeto

Clone este repositório usando a URL informada pelo responsável pelo projeto:

```bash
git clone URL_DO_REPOSITORIO
cd NOME_DA_PASTA_CLONADA
```

> Substitua `URL_DO_REPOSITORIO` e `NOME_DA_PASTA_CLONADA` pelos valores reais; esses nomes são apenas exemplos.

Arquivos principais:

```text
.
├── compose.yaml               # PX4 + Gazebo Server + ROS 2
├── compose.nvidia-gui.yaml    # GUI opcional com GPU NVIDIA
├── scripts/
│   └── gazebo-gui.sh          # prepara X11 e inicia a GUI
└── README.md
```

## 4. Iniciar a simulação (todos os integrantes)

Na pasta do repositório:

```bash
docker compose up -d
```

Na **primeira execução**, o Docker fará o download da imagem `px4io/px4-sitl-gazebo-ros2:latest`. A imagem **já inclui os binários necessários**; **não é necessário compilar o PX4 ou o Gazebo no host** para executar este ambiente.

Confira o estado:

```bash
docker compose ps
```

Acompanhe os logs, se necessário:

```bash
docker compose logs --tail=80 simulator
```

O serviço pode levar alguns instantes para inicializar. O contêiner usa `network_mode: host`, apropriado para o ambiente Linux testado.

> **Importante:** não execute outra instância nativa de PX4/Gazebo ao mesmo tempo. Instâncias simultâneas podem disputar portas e afetar a conexão de telemetria.

## 5. Abrir o Gazebo GUI (opcional, NVIDIA + X11)

Deixe o simulador do passo anterior rodando e, em outro terminal, execute:

```bash
./scripts/gazebo-gui.sh
```

Se o script não tiver permissão de execução após o clone:

```bash
chmod +x scripts/gazebo-gui.sh
./scripts/gazebo-gui.sh
```

Uma janela com o mundo `default` e o drone X500 deverá aparecer. O script cria um arquivo temporário de autenticação X11, inicia um contêiner **apenas com a GUI** e remove a credencial temporária ao encerrar.

**Não é necessário executar `docker compose up` para a GUI**: ela é iniciada pelo script. Fechar a janela gráfica **não encerra** o simulador headless.

Para verificar o uso da GPU NVIDIA:

```bash
nvidia-smi
```

Enquanto a GUI estiver aberta, deve aparecer um processo relacionado a `gz sim -g`.

## 6. Verificar a comunicação ROS 2 ↔ PX4

Com `simulator` em execução:

```bash
docker compose exec simulator /usr/local/bin/ros2-entrypoint.sh \
  bash -lc 'ros2 topic list | grep /fmu/'
```

Para receber uma amostra de posição local:

```bash
docker compose exec simulator /usr/local/bin/ros2-entrypoint.sh \
  bash -lc 'ros2 topic echo /fmu/out/vehicle_local_position_v1 \
  px4_msgs/msg/VehicleLocalPosition --once --qos-reliability best_effort'
```

**Observação:** a imagem validada usa tópicos com sufixos de versão, como `/fmu/out/vehicle_local_position_v1` e `/fmu/out/vehicle_status_v4`. Alguns tutoriais antigos utilizam nomes sem esses sufixos.

O `ROS_DOMAIN_ID` está definido como `0` no Compose e deve ser mantido coerente com o ambiente PX4.

## 7. QGroundControl (opcional)

O QGroundControl pode ser executado **no Linux host** para inspecionar a telemetria, utilizar o console MAVLink e realizar comandos manuais de decolagem e pouso **no simulador**.

Página oficial: [QGroundControl](https://qgroundcontrol.com/).

O ambiente testado utiliza rede `host`, permitindo a comunicação MAVLink local. A conexão exata pode depender da configuração de rede e das portas disponíveis. **Não execute simultaneamente outro PX4 nativo.**

## 8. Encerrar

Para parar apenas a GUI, feche a janela do Gazebo ou interrompa o script com `Ctrl+C` no terminal que o iniciou.

Para encerrar o simulador:

```bash
docker compose down
```

Os arquivos do projeto não são removidos por esse comando.

## 9. Solução de problemas

| Sintoma | O que conferir |
|---|---|
| `docker: command not found` | Instalação do Docker Engine |
| `docker compose` não reconhecido | Plugin Docker Compose v2 |
| `permission denied` no Docker | Permissões do usuário no serviço Docker |
| `simulator` parado | `docker compose ps -a` e `docker compose logs simulator` |
| GUI não abre | Sessão X11, `DISPLAY`, `xauth`, driver NVIDIA e NVIDIA Container Toolkit |
| `could not select device driver` | Runtime NVIDIA não configurado no Docker |
| Janela abre, mas mundo não aparece | Servidor `simulator` em execução e comunicação `GZ_PARTITION` / hostname |
| Tópicos `/fmu` ausentes | PX4 e Micro XRCE-DDS Agent ativos; aguardar inicialização; `ROS_DOMAIN_ID=0` |
| Dados ROS 2 intermitentes | Verificar se há **mais de uma instância** de PX4/Gazebo no host |

## 10. Estado do trabalho e próximos passos

**Concluído e testado:**

- Inicialização do X500 com PX4 SITL + Gazebo Harmonic em Docker.
- Agente Micro XRCE-DDS e leitura de telemetria por ROS 2.
- Decolagem e pouso comandados no QGroundControl, em simulação.
- Interface gráfica separada, usando NVIDIA RTX 3050 em Linux/X11.
- Script de inicialização gráfica.

**Ainda não implementado:**

- Percurso quadrado completo via ROS 2 / PX4 Offboard; o smoke autônomo já foi executado.
- Missão supervisionada da Questão 1 em Gazebo ou equipamento real: decolagem até **1,80 m**, quadrado de **1,50 m** de lado, permanência física contínua de **60 s em cada vértice**, retorno e pouso. Há um simulador cinemático Python offline, mas ele não verifica permanência nem pouso físico.
- Testes quantitativos, registro de evidências e desenvolvimento da Questão 2.
- Integração com drone físico. **DJI Mini 4 Pro não executa PX4**; a interface para o teste real precisará ser definida separadamente.

## 11. Reprodutibilidade e limitações

- O arquivo Compose utiliza a tag **`latest`**. Ela pode mudar no registro de imagens. Antes de congelar uma entrega avaliativa, recomendamos **fixar a imagem por digest** e retestar em outro computador.
- O procedimento foi **validado em Ubuntu 24.04 + Docker Compose v2 + GPU NVIDIA em X11**. Outras distribuições, Wayland, Windows e macOS não foram validados neste projeto.
- A opção NVIDIA é específica de hardware; o ambiente **headless é a opção padrão e portátil**.
- Esta infraestrutura **simula o X500 em PX4**, não o DJI Mini 4 Pro real.

## 12. Referências

- [Documentação oficial do PX4](https://docs.px4.io/)
- [Imagens SITL pré-compiladas do PX4](https://docs.px4.io/main/en/simulation/px4_sitl_prebuilt_packages)
- [Gazebo GUI em contêineres PX4](https://docs.px4.io/main/en/simulation/gazebo_container_gui)
- [ROS 2](https://docs.ros.org/)
- [Docker Engine / Ubuntu](https://docs.docker.com/engine/install/ubuntu/)
- [Docker Compose](https://docs.docker.com/compose/)
- [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html)

## 13. Núcleo Python — CORE-01, SIM-01 e MISSION-01 (10/12/2026)

O pacote `p2-drone` acrescenta contratos independentes de hardware, configuração
validada da Questão 1, relógios injetáveis, backend de teste inerte e CLI.
Inclui trajetória matemática, simulador cinemático, visualização e FSM da missão
Q1 em malha fechada. O adaptador PX4-01 acrescenta execução SITL e smoke de voo;
percurso completo no Gazebo e demonstração física continuam pendentes.
As instruções Docker acima permanecem aplicáveis à infraestrutura PX4 existente.

Instalação e execução na raiz do repositório, sem iniciar Docker ou ROS 2:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
p2-drone --help
p2-drone diagnose
p2-drone validate-config --config configs/square.yaml
p2-drone simulate --config configs/square_dev.yaml --sim-config configs/simulation.yaml
python -m unittest discover -s tests/unit -v
```

Python mínimo: 3.10; validado com 3.12.3. Única dependência de execução: PyYAML.
Matplotlib é opcional; instale-o no venv somente para visualização:
`python -m pip install -e '.[visualization]'`. Para o procedimento offline
utilizado nesta entrega, veja o manual.
`plan` gera referências matemáticas nominais; `simulate` acompanha a trajetória
com um modelo cinemático simplificado e acelerado, sem depender de Docker, ROS 2
ou Gazebo. `monitor`, `replay` e `run` continuam planejados.

`visualize` abre uma interface Matplotlib para o resultado SIM-01B ou reproduz
um CSV de `plan`/`simulate`; com `--save-figure`, exporta PNG em modo sem janela.
O relógio de reprodução altera apenas a apresentação dos registros existentes.

O perfil configura 1,80 m de altura, arestas de 1,50 m, quatro permanências
contínuas de 60 s e retorno a A sem segunda permanência obrigatória.
Os limites quantitativos são **propostas de engenharia**, sem aprovação
docente comprovada. Validação do arquivo não comprova execução da missão.

- [Arquitetura e contratos](docs/ARCHITECTURE.md)
- [Manual de instalação e execução](docs/MANUAL.md)
- [Diagnóstico e erros comuns](docs/DEBUG.md)
- [Plano de testes e rastreabilidade](docs/TEST_PLAN.md)
- [Proposta de integração DJI e lacunas](docs/DJI_INTEGRATION.md)
- [Auditoria e resultados CORE-01](docs/CORE_01_REPORT.md)
- [Estado do projeto e próximos marcos](docs/PROJECT_STATUS.md)

Geração de trajetória nominal sem movimento físico:

```bash
p2-drone plan --config configs/square.yaml
p2-drone plan --config configs/square.yaml --frequency 5 --output trajectory.csv
```

SIM-01B fornece perfis `configs/square_dev.yaml` (5 s) e
`configs/square.yaml` (60 s por vértice), ambos com a mesma geometria e tempos de
movimento. Para exportar registros completos, acrescente
`--output /tmp/simulation.csv` ao comando `simulate`. As métricas de erro usam o
estado verdadeiro nos instantes registrados; máximos cinemáticos inspecionam
todos os passos internos. A execução oficial é somente simulação e não confirma
60 s contínuos em voo ou pouso físico.

Os limites de `configs/simulation.yaml` são ilustrativos e exclusivos do modelo
cinemático, não aprovados para voo. O simulador não modela aerodinâmica, atitude,
motores ou o DJI Mini 4 Pro.

Visualização e exportação estática:

```bash
p2-drone visualize --config configs/square_dev.yaml --sim-config configs/simulation.yaml
p2-drone visualize --config configs/square.yaml --sim-config configs/simulation.yaml --speed 10
p2-drone visualize --input /tmp/simulation_dev.csv
p2-drone visualize --input /tmp/simulation_dev.csv --save-figure /tmp/simulation.png
```

Controles de reprodução: iniciar/pausar, reiniciar, deslizar até um timestamp e
escolher 0.5x, 1x, 2x, 5x, 10x ou 20x (padrão 5x). Referência, estado verdadeiro
simulado e observação têm cores/estilos distintos; estado verdadeiro não é
telemetria real. Campos ausentes no CSV são mostrados como indisponíveis.


## 14. Missão Q1 em malha fechada — MISSION-01

A FSM decide a partir de telemetria observada, confirma cada chegada, verifica
quatro permanências contínuas por amostragem, retorna sem nova espera em A e
exige evidência de contato/pouso com velocidade pré-contato. A CLI `mission`
usa o backend cinemático incremental local; o nome `mock` nessa CLI não altera
nem habilita o `MockBackend` inerte de `diagnose`.

```bash
.venv/bin/p2-drone mission --backend mock --config configs/square_dev.yaml --sim-config configs/simulation.yaml --output logs/mission_dev.csv
.venv/bin/p2-drone mission --backend mock --config configs/square.yaml --sim-config configs/simulation.yaml --output logs/mission_official.csv
```

`--mission-config configs/mission.yaml` permite ajustar timeouts e cadência.
`--cancel-after 14` solicita aborto em tempo lógico; Ctrl+C também solicita a
interrupção suportada pelo backend. Retornos: 0 concluída, 1 falha/inconclusiva,
2 erro de entrada, 130 interrupção confirmada. Não há `sleep` para permanência.
O CSV principal contém observações; arquivos `.events.csv`, `.truth.csv` e
`.summary.json` contêm eventos, avaliação independente e parâmetros/resumo.
Os diretórios de saída são criados quando necessário.

No ensaio registrado, dev/oficial completaram em 110,5/330,6 s lógicos. Tempos de
planejamento não aprovam transições e a duração não é forçada a 110/330 s.
Continuidade é evidência discreta a 10 Hz, com lacuna máxima de 0,25 s. Os
limites continuam propostas de engenharia sem aprovação docente; esse resultado
não aprova Q1 no Gazebo nem no equipamento real. Ver manual e arquitetura para
reprodução e contrato do adaptador PX4.

## 15. PX4-01 — execução autônoma no Gazebo

O adaptador usa posição PX4, heartbeat Offboard a 20 Hz e monitoramento a 10 Hz.
Imports ROS ficam isolados; comandos Python anteriores continuam independentes.
No host, após iniciar o serviço e conectar o QGroundControl ao X500:

```bash
docker compose up -d simulator
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py diagnose --backend px4 --output /workspace/logs/px4_diagnose.json
docker compose exec -T simulator /usr/local/bin/ros2-entrypoint.sh python3 /workspace/scripts/px4_cli.py px4-smoke --allow-sitl-flight --output /workspace/logs/px4_smoke.csv
```

O diagnóstico não emite comandos de voo. O smoke exige ambiente Docker/SITL X500
verificado e autorização explícita; sobe a 1 m, confirma 3 s contínuos e aguarda
pouso/desarmamento. Ctrl+C solicita pouso supervisionado. Acompanhe o mesmo
servidor com `./scripts/gazebo-gui.sh`. Logs ficam em `logs/`. Comandos para
reprodução, interrupção e execução futura da missão quadrada estão em
[MANUAL.md](docs/MANUAL.md#px4-01--diagnóstico-e-voo-exclusivo-sitl). Resultados e
limitações estão em [PROJECT_STATUS.md](docs/PROJECT_STATUS.md).
