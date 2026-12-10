# Integração DJI — proposta, não implementada

O equipamento-alvo informado é o DJI Mini 4 Pro. CORE-01 não contém SDK DJI,
adaptador físico, aplicativo Android, comunicação com controle remoto ou
comando de voo. Nenhuma API ou capacidade foi validada no conjunto real.

## Caminho proposto

```mermaid
flowchart LR
    PY[Missão Python futura] <-->|Protocolo a definir| APP[Aplicativo Android futuro]
    APP <-->|SDK e conexão a verificar| RC[Controle remoto compatível a confirmar]
    RC <-->|Enlace DJI| UAV[DJI Mini 4 Pro]
    OP[Supervisor local] --> RC
    OP --> PY
```

A missão Python fica fora do controlador de voo. O aplicativo Android será a
ponte candidata entre contratos da aplicação e APIs suportadas pelo conjunto
real. A compatibilidade do controle remoto disponível **ainda não foi
confirmada**. A arquitetura é uma hipótese de integração condicionada à
verificação de SDK, firmware, controle e dispositivo Android.

## Dependências e lacunas

| Item | Situação / evidência necessária |
|---|---|
| Modelo exato do controle remoto e dispositivo móvel | Inventariar; compatibilidade não confirmada |
| SDK Android, firmware e versões de ferramentas | Verificar na documentação oficial para o conjunto disponível e registrar versões |
| APIs de telemetria e comandos | Mapear documentação, compilar e ensaiar; nenhuma chamada validada |
| Posição, velocidade, yaw e estado de pouso | Verificar disponibilidade, referenciais, qualidade, taxas e confirmações |
| Movimento por posição ou velocidade | Capacidades separadas no contrato; não assumir ambas nem equivalência com PX4 |
| Ponte Python ↔ Android | Definir protocolo, serialização, sessão, correlação, timeout, autenticação e validade temporal dos pedidos |
| Atraso e perda de comunicação | Medir; projetar rejeição de pedidos antigos e comportamento local na perda da ponte |
| Logs e evidências | Implementar registro de versões, capacidades exercitadas e resultados reais |

O enunciado local, seção 6, indica o Mobile SDK Android como referência e exige
checagem oficial da compatibilidade. Este documento não seleciona versão de SDK
nem lista APIs como disponíveis. Essa pesquisa e a verificação no equipamento
pertencem à etapa de integração. Não há credenciais neste repositório.

## Supervisão e localização

Planejar supervisão local por operador e interrupção manual independente da
aplicação Python. O procedimento seguro precisa ser definido e testado para o
conjunto real: um pedido de interrupção aceito não confirma pouso nem garante
recuperação de enlace. Não presumir retorno automático por GNSS como resposta
segura em ambiente interno.

Não se assume precisão centimétrica, posição horizontal absoluta válida em
interiores ou capacidade de cumprir a aproximação da Questão 2. Será necessário
qualificar localização, calibração, oclusões, atraso e incerteza, além do ponto
geométrico da aeronave. Uma câmera externa ou outro método de referência é
somente uma possibilidade a avaliar. Medição independente de validação não
deve ser confundida com observação fornecida ao algoritmo.

O `MockBackend` prova somente contratos de software e não substitui integração
funcional, teste sem voo nem evidência de voo real. Antes de habilitar qualquer
backend físico, cumprir os gates do plano de testes e registrar as capacidades
efetivamente verificadas. CORE-01 termina antes dessa integração.
