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
| Missão / voo real | Pendente: máquina de estados, supervisão, integração, critérios aprovados e evidência física |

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

SIM-01C: suíte completa com 87 testes aprovados e zero falhas, incluindo os 79
testes do baseline SIM-01B. Critérios numéricos estão em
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
aerodinâmica, atitude, modelo de motores, adaptador físico, máquina de estados ou
monitor dos pairados. Contato simulado com o solo não prova pouso.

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

- Próximo gate: MISSION-01A, conforme solicitação futura; não iniciar nesta etapa.
- Implementar depois máquina de estados e supervisão, usando somente telemetria
  observada para decisões; verificar intervalos contínuos, lacunas e falhas.
- Definir, aprovar e congelar limites antes de qualquer integração física.
- Validar separadamente interface Android/DJI; não presumir compatibilidade.
- Questão 2, testes físicos e evidências de voo permanecem pendentes.

Não foram implementados comandos físicos de voo. Esta etapa não alterou Docker,
ROS 2, Gazebo ou Android.
