# Relatório CORE-01 — 10/12/2026

## Auditoria inicial

- Branch: `main`. Python disponível: **3.12.3**, Linux x86_64.
- Nenhuma alteração preexistente em arquivos rastreados.
- Não rastreados preexistentes: `Aula 9  Gazebo.pdf`,
  `P2_PSI3442_2026_v2_5.docx`, `Projeto1_SysML.zip` e `Projeto1_SysML/`
  (modelo `Projeto1_VooQuadrado.sysml` e vista `Vistas_Projeto1.html`).
- Lidos README, os dois Compose, `.gitignore`, `scripts/gazebo-gui.sh`,
  enunciado DOCX por extração XML e modelo SysML local. Nenhum `AGENTS.md`
  aplicável encontrado na árvore inspecionada ou nos diretórios ancestrais.
- O README registra infraestrutura PX4/Gazebo/ROS 2 previamente validada;
  esta etapa não repetiu nem alterou essa validação.
- Confirmados P01–P06: altura 1,80 m, aresta 1,50 m, quatro permanências
  de 60 s e nenhuma segunda permanência obrigatória ao retornar a A.
- PyYAML, setuptools e ferramentas Python já estavam disponíveis no host.
- A regra `core` do `.gitignore` ocultaria o novo núcleo. Foi acrescentada
  uma exceção específica, preservando a exclusão de bytecode e core dumps.
- Não houve impedimento à implementação. A auditoria foi comunicada antes
  das alterações de código; documentos acadêmicos não foram modificados.

## Decisões e entrega

Pacote instalável com src layout e Python >=3.10. Dataclasses imutáveis e enums
validam dados; `Protocol` separa aplicação e backend. A qualidade é por campo,
com ausência explícita. Alvos de posição e velocidade são distintos, e aceite
de comando não é confirmação de execução. Relógios injetáveis distinguem
timestamp da fonte, recepção e duração de missão.

PyYAML é a única dependência de execução; testes usam `unittest`. O YAML tem
esquema estrito, rejeita chaves duplicadas, unidades incompatíveis, não finitos,
campos ausentes/extras e incoerências geométricas/temporais. Os limites estão
rotulados como propostas de engenharia, sem aprovação docente comprovada.

O backend é inteiramente inerte. Não implementa dinâmica, transporte ou
comandos físicos. Os módulos futuros não foram criados como diretórios vazios;
suas responsabilidades estão documentadas em `ARCHITECTURE.md`.

Modificados: **`.gitignore` e `README.md`**. Criados: `pyproject.toml`,
`configs/square.yaml`, nove arquivos Python em `src/p2_drone`, quatro arquivos
de testes e seis documentos em `docs` (incluindo este relatório).

## Estrutura final relevante

```text
.
├── .gitignore                         # atualizado
├── README.md                          # seção acrescentada
├── compose.yaml                       # preservado
├── compose.nvidia-gui.yaml             # preservado
├── scripts/gazebo-gui.sh               # preservado
├── Aula 9  Gazebo.pdf                  # preexistente, não rastreado
├── P2_PSI3442_2026_v2_5.docx            # preexistente, não rastreado
├── Projeto1_SysML.zip                  # preexistente, não rastreado
├── Projeto1_SysML/                     # preservado
│   ├── Projeto1_VooQuadrado.sysml
│   └── Vistas_Projeto1.html
├── pyproject.toml
├── configs/square.yaml
├── src/p2_drone/
│   ├── __init__.py
│   ├── cli.py
│   ├── core/
│   │   ├── __init__.py
│   │   ├── types.py
│   │   ├── interfaces.py
│   │   ├── clock.py
│   │   └── config.py
│   └── adapters/
│       ├── __init__.py
│       └── mock.py
├── tests/unit/
│   ├── test_types.py
│   ├── test_config.py
│   ├── test_clock_backend.py
│   └── test_cli.py
└── docs/
    ├── ARCHITECTURE.md
    ├── MANUAL.md
    ├── DEBUG.md
    ├── TEST_PLAN.md
    ├── DJI_INTEGRATION.md
    └── CORE_01_REPORT.md
```

`.venv`, bytecode, metadados egg-info e saída de build são artefatos locais
ignorados pelo Git. O wheel de verificação foi gerado em `/tmp/p2-core01-wheels`.

## Comandos e resultados efetivamente observados

Na auditoria foram usados `ls -la`, `rg --files`, `find` para instruções locais,
`cat` dos arquivos existentes, `git status --short`, `git branch --show-current`,
`git ls-files`, `python3 --version`, inspeção de dependências com Python e
extração do DOCX usando `zipfile`/`xml.etree.ElementTree`.

Instalação inicial tentada:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -e . --retries 0 --timeout 15 --disable-pip-version-check
```

Resultado: falha ao buscar dependências de build por indisponibilidade de DNS.
Uma consulta ao cache do pip também informou cache desabilitado por permissões.
Nenhum pacote global foi instalado. Alternativa offline bem-sucedida:

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --no-index --no-build-isolation -e . --disable-pip-version-check
```

Resultado: `Successfully installed p2-drone-0.1.0`, reutilizando **PyYAML 6.0.1**
do host. O venv compartilha a leitura dos pacotes do sistema; o caminho de
instalação isolada por download não pôde ser verificado nesta rede. O pip
também avisou sobre metadados preexistentes de `pybind11`, sem impedir o build.

Verificações executadas:

```bash
.venv/bin/python -m unittest discover -s tests/unit -v
.venv/bin/p2-drone --help
.venv/bin/p2-drone diagnose
.venv/bin/p2-drone validate-config --config configs/square.yaml
.venv/bin/python -m pip wheel --no-index --no-build-isolation --no-deps --wheel-dir /tmp/p2-core01-wheels . --disable-pip-version-check
git diff --check
git diff --stat
git status --short
```

Resultado da suíte: **48 testes executados em 1,037 s; OK; zero falhas e erros**.
Os subtestes cobrem múltiplos valores inválidos, campos ausentes e operações.
Todos os três comandos manuais retornaram **0**. Configuração reconhecida como
`P1-proposta-01`, com rota A → B → C → D → A. Diagnóstico informou ambiente
virtual ativo, posição indisponível, prontidão falsa e nenhum comando físico.

O build produziu `p2_drone-0.1.0-py3-none-any.whl`. Por um script Python, foi
criado outro venv temporário com `system_site_packages=True`; o wheel foi
instalado com `pip install --no-index`, e diagnóstico/validação foram executados
fora do checkout. O caminho importado foi confirmado dentro de
`venv/lib/python3.12/site-packages/p2_drone/`. Resultado:
**`WHEEL_INSTALL_AND_SMOKE = PASS`**. O venv temporário foi removido pelo contexto
de `TemporaryDirectory` após a verificação.

`git diff --check` não produziu erros. Comparação SHA-256 com o estado inicial
confirmou os dois Compose, script e todos os arquivos acadêmicos idênticos.
Comparação de bytes confirmou que o README antigo permanece integralmente como
prefixo do README atualizado. Nenhum comando Docker foi executado; o simulador
não foi interrompido. Nenhum reset, clean, sudo, commit ou push foi executado.

## Validação manual no ambiente preparado

```bash
.venv/bin/p2-drone --help
.venv/bin/p2-drone diagnose
.venv/bin/p2-drone validate-config --config configs/square.yaml
.venv/bin/python -m unittest discover -s tests/unit -v
```

Esperados: códigos 0, YAML válido, backend sem prontidão de voo e suíte aprovada.
`p2-drone run` deve retornar código 2, pois não existe. Para instalar em outro
computador, seguir `MANUAL.md`, incluindo as condições do procedimento offline.

## Limitações e pendências

- Validação executada com Python 3.12.3; outras versões não foram exercitadas.
- Nenhuma máquina de estados, continuidade de pairado, simulação matemática,
  log de missão, percepção, controle ou integração real implementados.
- O teste de 60 s comprova o relógio determinístico, não voo pairado contínuo.
- Controle remoto, SDK, APIs e capacidades reais DJI permanecem sem confirmação.
- O modelo acadêmico mantém alocação preliminar em Kotlin; atualização para a
  arquitetura Python e expansão à Questão 2 permanecem pendentes.
- Aprovação dos limites de engenharia e evidência de voo permanecem pendentes.
- Os testes bloqueiam imports das integrações e sockets; independência da
  infraestrutura não equivale a compatibilidade operacional com ela.
- SIM-01 não foi iniciada.

## Estado final do Git

Saída de `git diff --stat` (arquivos novos não rastreados não aparecem):

```text
 .gitignore |  6 ++++++
 README.md  | 37 +++++++++++++++++++++++++++++++++++++
 2 files changed, 43 insertions(+)
```

Saída de `git status --short`:

```text
 M .gitignore
 M README.md
?? "Aula 9  Gazebo.pdf"
?? P2_PSI3442_2026_v2_5.docx
?? Projeto1_SysML.zip
?? Projeto1_SysML/
?? configs/
?? docs/
?? pyproject.toml
?? src/
?? tests/
```

Os quatro primeiros itens não rastreados são preexistentes. Nenhum arquivo foi
adicionado ao índice automaticamente.

## Uso de IA nesta etapa

Implementação e documentação produzidas com assistência do Codex, identificado
nesta sessão como baseado em GPT-6, a partir da solicitação CORE-01 fornecida.
A solicitação definiu contratos, restrições, parâmetros e critérios de
aceitação. Foram confrontados enunciado, modelo local, código e resultados
efetivos. As correções incluíram a exceção Git para `core` sem expor bytecode e
a alternativa offline de instalação. Nenhum tradutor SysML foi utilizado.
Revisão acadêmica e validação dos resultados continuam sob responsabilidade da equipe.

```text
CORE_01_VERDICT = PASS
PYTHON_PACKAGE_INSTALLABLE = YES
CLI_FUNCTIONAL = YES
CONFIG_VALIDATION = PASS
ADAPTER_CONTRACTS = PASS
UNIT_TESTS_PASSED = 48
UNIT_TESTS_FAILED = 0
DOCKER_INDEPENDENCE = YES
ROS2_INDEPENDENCE = YES
PHYSICAL_FLIGHT_COMMANDS_IMPLEMENTED = NO
EXISTING_INFRASTRUCTURE_PRESERVED = YES
DOCUMENTATION_UPDATED = YES
COMMITS = 0
PUSHES = 0
NEXT_GATE = SIM-01
```
