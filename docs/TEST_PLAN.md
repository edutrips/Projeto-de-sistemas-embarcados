# Plano de verificação e rastreabilidade

Este plano distingue aceitação da fundação CORE-01 de evidência de missão ou
voo real. Os requisitos P01–P06 e R01–R09 vêm do enunciado local
`P2_PSI3442_2026_v2_5.docx`; o modelo preliminar está em
`Projeto1_SysML/Projeto1_VooQuadrado.sysml`. Nenhum requisito de voo foi
demonstrado pelos testes Python desta etapa.

## Etapas e critérios

| Etapa | Verificação | Critério / evidência | Situação |
|---|---|---|---|
| CORE-01 | Instalação, CLI, tipos, configuração, relógio e contrato | Pacote instalado em venv, comandos funcionais, 48 testes aprovados, infraestrutura preservada | Executada; ver `CORE_01_REPORT.md` |
| SIM-01A | Gerador matemático de trajetória | Geometria, continuidade quintica, amostragem, duração/distância nominais e CSV | Implementada; suíte completa atual com 66 testes aprovados |
| SIM-01B | Simulador cinemático offline | Dois perfis, timestamps, limites, métricas ground truth, telemetria separada, perturbações com seed e CSV | Implementada; testes unitários e simulações completas |
| SIM-01C | Visualização e reprodução | Gráficos 3D/XY e diagnósticos; navegação e controles; CSV; PNG Agg; dados imutáveis | Implementada; 87 testes completos passaram; janela manual pendente (backend Agg nesta sessão) |
| Simulação com falhas | Ruído, atraso, lacunas, posição/velocidade ausentes, falhas de comando | Contagem reiniciada e transições de falha verificadas; sementes e parâmetros registrados | Planejada |
| Gazebo / PX4 | Adaptador, eixos, capacidades e confirmações | Validar conversões, temporização, erro de trajetória e pouso em simulação; distinguir X500 de Mini 4 Pro | Planejada para a aplicação Python |
| Integração sem voo | Ponte Android e telemetria do conjunto disponível | Compatibilidade documentada, comandos indisponíveis explícitos, desconexão/timeout e intervenção manual verificados | Planejada |
| Equipamento real P1 | Altura, quadrado, pairado, retorno e pouso | Limites aprovados previamente, registros e confirmação de pouso; supervisão local | Planejada |
| Equipamento real P2 | Percepção, aproximação e acompanhamento | Medição independente com incerteza, continuidade e falhas, após comprovação física de P1 | Planejada |

SIM-01B não implementa monitor de missão nem comprova continuidade dos pairados.
Antes do voo real, congelar perfil e registrar aprovação docente dos
limites, ponto geométrico e método de medição. Simulação não substitui demonstração
física. Os 60 s reais e os 60 s de relógio manual devem permanecer identificados.

## Testes automatizados CORE-01, SIM-01A e SIM-01B

```bash
.venv/bin/python -m unittest discover -s tests/unit -v
```

| Arquivo | Cobertura |
|---|---|
| `test_types.py` | Tipos finitos e imutáveis, timestamp, estados, capacidades, qualidade ausente/inválida/parcial, pedidos e confirmação |
| `test_config.py` | Perfil nominal/inverso, parâmetros ausentes/extras, unidades, geometria, limites, não finitos, YAML seguro, duplicação e arquivos inválidos |
| `test_clock_backend.py` | 60 s sem espera, monotonicidade, mudança de época, avanço inválido, contrato, conexão, prontidão e operações não suportadas |
| `test_cli.py` | Entrypoint instalado, ajuda, diagnóstico, configuração, códigos de erro, comandos futuros rejeitados e independência |
| `test_trajectory.py` | Geometria, ordem e rota inversa, permanências nominais, distância, duração, derivadas nas extremidades, continuidade, amostragem e entradas inválidas |
| `test_simulation.py` | Perfis, configuração, condições iniciais, integração, saturações, solo, limites, reprodutibilidade, perturbações, isolamento truth/observed, métricas e timestamps |
| `test_visualization.py` | Leitura CSV SIM-01A/B, dados indisponíveis, timestamps, seek, limites, pausa, reinício, velocidades, preservação e PNG sem janela |

SIM-01A acrescenta também casos de duração e frequência ao `test_config.py`,
e casos de `plan`, override da frequência e exportação CSV ao `test_cli.py`.
O gerador calcula propriedades da trajetória nominal apenas; seus testes não
comprovam movimento, dinâmica, controle, execução da permanência ou segurança
de uma aeronave.

SIM-01B acrescenta `test_simulation.py` e testes de CLI para ambos os perfis e
CSV. Critérios numéricos: equações discretas conferidas com tolerância absoluta
de `1e-12`; módulo de velocidade horizontal, módulo vertical e aceleração 3D não
ultrapassam o limite configurado por mais de `1e-12`; altura permanece `z >= 0`;
timestamps são estritamente crescentes, começam em 0 e incluem o tempo final;
para os perfis de 10 Hz há 1101/3301 amostras. Mesma seed/configuração produz
amostras idênticas. RMSE é igual à raiz da média dos quadrados dos erros 3D
verdadeiros registrados. Não há limiar de RMSE inventado para aprovar a missão;
os erros reportados são observações quantitativas da simulação, não critério de
voo. Máximos de rapidez/aceleração percorrem os passos internos, enquanto erros
e RMSE usam os timestamps registrados.

SIM-01C testa relógio de apresentação determinístico via `advance(elapsed_wall)`:
tempo novo = min(fim, tempo atual + elapsed × velocidade); velocidades permitidas
são exatamente 0.5, 1, 2, 5, 10 e 20. Seek fora de `[0, duração]` é rejeitado;
pausa conserva o instante, reinício zera e chegada ao fim pausa. Interpolação é
somente para o marcador visual entre amostras, sem editar o registro. Teste PNG
usa Agg e não exige janela. Teste de CLI valida perfil oficial e desenvolvimento.
Inspeção manual de controles na janela gráfica é separada da suíte automatizada.

O teste de independência importa todos os módulos, bloqueia imports das
integrações (`rclpy`, `ros2`, `gazebo`, `gz`, `docker`, `dji`, `px4_msgs`) e
bloqueia criação de sockets. A CLI também é executada de diretório temporário,
com PATH restrito ao venv e sem variáveis ROS. Isso verifica que as operações
atuais não necessitam da infraestrutura; não é teste de integração com ela.
Não há espera de 60 s, acesso à rede ou hardware nos testes.

## Rastreabilidade preliminar

| Requisito | Função / elemento SysML | Código CORE-01 | Teste / evidência atual | Pendência |
|---|---|---|---|---|
| P01 | PerfilDeMissao / decolarA | `SquareConfig.altitude_m`, `Position3D`, `request_takeoff` | `test_reference_config`, operações não suportadas | Decolagem e medição real |
| P02 | PerfilDeMissao / ControleTrajetoria | `SquareConfig.vertices`, `route`, `PositionTarget` | Vértices, sentido e geometria validados | Controle e erro de trajetória |
| P03 | MonitorPermanencia / CicloDaPermanencia | `dwell_s`, `repeat_dwell_on_return`, `MissionTimer` | 60 s determinísticos e regra do retorno | Monitor contínuo e sequência de missão |
| P04 | CicloQuadrado / pousar | `FlightState`, `request_land`, `CommandResult` | Estado desconhecido e resultado explícito | Pouso confirmado e toque medido |
| P05 | DentroDoPairado / Supervisor | `VerificationConfig`, `Measurement`, `FaultEvent` | Limites coerentes e qualidade validados | Aprovação, supervisão e séries temporais |
| P06 | Registrador / modelo e evidências | `Timestamp`, interfaces e documentação | Relatório CORE-01 e testes | Atualizar alocação SysML, logs e demonstração |
| R01, R07, R09 | Configuração, falhas e reprodutibilidade P2 | Base de tipos, relógios, instalação e erros | Testes fundamentais reutilizáveis | Esquema P2 e tratamento operacional |
| R02–R06, R08 | Percepção, distância, restrições e interface P2 | Nenhum algoritmo implementado | Sem evidência nesta etapa | Implementação e validação futuras |

Nas etapas futuras, evidenciar reinício da contagem por posição, altura,
rapidez, invalidade, lacunas e troca de vértice; evento de conclusão deve ocorrer
uma vez por visita. Na Questão 2, testar alvo único, múltiplos alvos, cores
incorretas, ausência de alvos, oclusão, iluminação, obstáculos, perda de
detecção/enlace e tempo excedido. A faixa de distância do enunciado deverá usar
superfície do balão e envelope externo do drone, com incerteza e referência
independente; o algoritmo não deve receber verdade de referência reservada à
avaliação. Esses testes estão somente planejados.
