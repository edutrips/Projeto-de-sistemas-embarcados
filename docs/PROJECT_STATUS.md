# Estado do projeto PSI3442

**Atualizado em 10/12/2026. Prazo final indicado no enunciado local: 11/12/2026.**
O enunciado também registra a entrega final em 04/12/2026; esse prazo já passou
na data desta atualização. Nenhuma prorrogação foi confirmada neste repositório.

## Objetivo e requisitos

O projeto da segunda prova prevê dois desafios com o DJI Mini 4 Pro:

1. **Questão 1 — voo quadrado:** decolar do ponto inicial até 1,80 m; percorrer
   quatro arestas horizontais de 1,50 m no referencial local, pairando pelo menos
   60 s contínuos em cada vértice; retornar a A, sem repetir a espera, e pousar
   suavemente com confirmação. Critérios quantitativos devem ser definidos,
   justificados e aprovados pelos docentes antes da demonstração. Entregar modelo
   SysML 2.0, implementação, logs e evidências reais.
2. **Questão 2 — balões:** configurar cores e missão; detectar e classificar
   balões; buscar, selecionar, aproximar, acompanhar e afastar-se sem pilotagem
   manual contínua. A conclusão virtual exige pairado sem colisão por pelo menos
   60 s à distância superficial `0 < d ≤ 0,05 m`, com medição e incerteza
   justificadas, reinício da contagem em falhas e registro. Restringir obstáculos,
   tratar falhas, observar o estado e reproduzir resultados.

O enunciado local exige a demonstração dos dois projetos em voo real e identifica
o Mobile SDK Android como referência candidata de integração. Este estado não
atesta atendimento desses requisitos de voo.

## Infraestrutura e evidência existente

O README preexistente registra infraestrutura Docker Compose com PX4 SITL, modelo
X500, Gazebo Harmonic, ROS 2 Jazzy e Micro XRCE-DDS Agent, além de GUI NVIDIA
opcional. Também registra validação anterior de comunicação ROS 2/PX4, decolagem
e pouso manuais no simulador e abertura da GUI. A etapa SIM-01A não acessou nem
alterou contêineres, Compose, Gazebo ou ROS 2. Essa infraestrutura simula X500;
não equivale a validar o Mini 4 Pro.

## Etapas

| Marco | Estado |
|---|---|
| CORE-01 | Concluída: pacote `p2-drone`, contratos, CLI, configuração estrita e backend inerte; 48 testes aprovados conforme o relatório CORE-01 |
| SIM-01A | Implementada nesta etapa: perfil quintico determinístico, amostras analíticas, CLI `plan`, CSV; suíte completa com 66 testes aprovados |
| SIM-01B | Próximo gate: simulador com dinâmica, sequência e avaliação de falhas; não iniciado |
| Integração física | Pendente: selecionar/validar interfaces e executar testes sem voo antes de qualquer demonstração |
| Questão 1 em equipamento real | Pendente, incluindo critérios aprovados, registros e evidência de pouso |
| Questão 2 | Pendente, incluindo percepção, distância, supervisão, testes e voo real |

O prazo final de 11/12/2026 vem do pedido SIM-01A. O enunciado local especifica
entrega final em 04/12/2026; confirmar com a equipe/docentes qual prazo efetivo
se aplica. Nenhuma resposta ou prorrogação foi presumida.

## Arquitetura planejada

```text
Missão Python futura
  ├── Mock: implementado; memória apenas, nenhuma operação de voo
  ├── PX4: adaptador futuro para a infraestrutura X500 / ROS 2, ainda ausente
  ├── Replay: futuro leitor/reprodutor de logs, ainda ausente
  └── DJI: adaptador via ponte de aplicativo Android, ainda ausente
       Android ↔ controle remoto compatível ↔ enlace DJI ↔ Mini 4 Pro
```

O `DroneBackend` define contratos; a missão completa não está implementada.
SIM-01A gera referências matemáticas que ainda não são enviadas a esses backends.
Com o perfil inicial, o plano tem duração nominal de 330 s, quatro permanências
nominais que totalizam 240 s, 6 m de deslocamento horizontal e 3301 amostras a
10 Hz; esses valores descrevem a referência calculada, não evidência física.
O controle remoto disponível e sua compatibilidade com o SDK seguem
desconhecidos. A ponte Android, protocolo Python/Android, latência, versões do
Mobile SDK, APIs de telemetria/comando e processo de interrupção manual precisam
ser verificados. O operador e o mecanismo manual local devem manter supervisão
independente; um pedido de parada não comprova pouso.

## Limitações conhecidas

- Os 12 s de decolagem, 12 s por aresta e 30 s de pouso são valores de
  planejamento ilustrativos, sem aprovação para voo real.
- As 4 permanências totalizando 240 s são segmentos **nominais**. O gerador não
  mede pairado contínuo, qualidade de telemetria nem cumprimento físico.
- Não há limites configurados de velocidade ou aceleração em deslocamento.
  Tolerância de pairado de 0,10 m/s não é tratada como limite de deslocamento.
- A aceleração e a velocidade são derivadas do polinômio; não há modelo de
  dinâmica, restrições de aceleração, controle em malha fechada ou verificação
  de viabilidade para aeronave.
- O waypoint usa o referencial geométrico do enunciado; ponto de referência no
  corpo do drone e calibração do sensor ainda precisam ser definidos.
- Não há garantia de localização horizontal válida em ambiente interno nem
  precisão centimétrica.
- O relógio das amostras é relativo e identificado ao plano; não é relógio de
  simulação nem timestamp de telemetria.
- A exportação CSV e os testes unitários não são evidência de missão executada.

## Estratégia de ferramentas

Para reduzir custo de tokens, o plano de trabalho sugere Luna em implementação
simples, Sol para integrações e Astra reservada a etapas críticas. É uma
preferência de alocação, não validação técnica; a disponibilidade dos modelos
pode variar.

Consulte `ARCHITECTURE.md`, `MANUAL.md`, `TEST_PLAN.md` e `DJI_INTEGRATION.md`
para contratos, uso, verificações e lacunas de integração.
