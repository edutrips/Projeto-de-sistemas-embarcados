# Diagnóstico — CORE-01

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

## Investigação futura de telemetria e comunicação

Ainda não implementada. Ao introduzir um adaptador, registrar separadamente
timestamp da fonte, recepção no consumidor, domínio/época do relógio, qualidade
por campo, referencial e motivo de invalidação. Calibrar transformação espacial
e temporal antes de calcular atrasos, erros ou velocidade. Medir taxa efetiva,
latência, jitter, lacunas e perda de enlace; não inferir atualidade apenas porque
uma amostra chegou. `VALID` não significa que uma amostra continua recente.

Pedidos aceitos precisam de confirmação correlacionada. Perda de conexão,
timeout, reinício de relógio e dados parciais devem ser injetados primeiro em
testes sem voo. A continuidade dos 60 s exigirá reinício do intervalo quando
houver violação ou lacuna; o temporizador atual só mede duração. Logs,
reprodução e transporte ainda não existem. Consultar o README para diagnóstico
da infraestrutura existente, mantendo-a separada do diagnóstico do núcleo.
