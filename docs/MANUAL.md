# Manual — fundação Python CORE-01

Requer Python 3.10 ou superior com `venv` e `pip`; validado nesta entrega com
Python 3.12.3. Dependência de execução: `PyYAML>=6.0,<7`. Os testes usam
`unittest`, da biblioteca padrão. Não é necessário iniciar Docker, ROS 2,
Gazebo, Android ou conectar uma aeronave.

## Instalação usual

Na raiz do repositório:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
p2-drone --help
p2-drone diagnose
p2-drone validate-config --config configs/square.yaml
p2-drone plan --config configs/square.yaml
p2-drone plan --config configs/square.yaml --frequency 5 --output trajectory.csv
python -m unittest discover -s tests/unit -v
```

A instalação usual requer acesso ao índice de pacotes ou dependências em cache.
Nenhum pacote deve ser instalado globalmente. Os comandos também podem ser
executados sem ativação, usando `.venv/bin/python` e `.venv/bin/p2-drone`.
O YAML é um arquivo de configuração do checkout; não é embutido no pacote.
Ao executar de outra pasta, informe seu caminho absoluto.

## Instalação offline usada nesta entrega

O host já continha PyYAML 6.0.1, setuptools e wheel. Como o índice de pacotes
estava inacessível por DNS, foi utilizado:

```bash
python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install --no-index --no-build-isolation -e .
```

Esse modo compartilha a leitura dos pacotes Python existentes no host e instala
`p2-drone` no ambiente virtual. Não instala nem altera pacotes globais. Requer
que PyYAML e ferramentas de build compatíveis já existam; não é um ambiente
totalmente isolado das bibliotecas do sistema. Em outro computador offline,
prepare previamente um diretório de wheels compatíveis para instalação em um
venv isolado com `pip --no-index --find-links CAMINHO`. Os testes não usam rede.

## Comandos disponíveis

| Comando | Resultado |
|---|---|
| `p2-drone --help` | Uso e comandos futuros identificados |
| `p2-drone diagnose` | Versão Python, executável, ambiente, dependências e backend inerte |
| `p2-drone validate-config --config ARQUIVO` | Validação de esquema, geometria, unidades e parâmetros |
| `p2-drone plan --config ARQUIVO [--frequency HZ] [--output CSV]` | Gerar e resumir segmentos e exportar referências amostradas |

Código de saída 0 indica diagnóstico executado, configuração válida ou plano
calculado/exportado; código 2 indica argumento, arquivo, configuração, plano
ou dependência inválidos. O diagnóstico
é informativo e também funciona sem PyYAML, indicando a distribuição ausente.
Nenhum comando arma aeronaves, inicia voo ou emite comandos a hardware.

`plan` gera referências nominais analíticas em memória/CSV; não executa voo.
`simulate`, `monitor`, `replay` e `run` estão **planejados e não implementados**;
invocá-los produz erro de argumento. A máquina de estados, monitor de permanência,
simulador com dinâmica e adaptadores reais estão pendentes.

## Configuração da Questão 1

O perfil inicial estabelece A=(0;0;1,80), B=(1,50;0;1,80),
C=(1,50;1,50;1,80), D=(0;1,50;1,80), em metros. São quatro permanências de
60 s e retorno a A para estabilização e pouso futuros, sem repetir os 60 s.

| Parâmetro proposto | Valor inicial |
|---|---|
| Tolerância horizontal | 0,10 m |
| Tolerância de altitude | 0,08 m |
| Rapidez 3D máxima no pairado | 0,10 m/s |
| Módulo da velocidade vertical máxima no toque | 0,15 m/s |
| Frequência mínima de registro | 10 Hz |
| Lacuna máxima entre amostras | 0,25 s |

São propostas de engenharia, ainda sem aprovação docente comprovada. O parser
valida os parâmetros; não verifica um voo nem mede se a taxa real foi cumprida.
A tolerância horizontal deve ser menor que meia aresta, a de altura menor que
a altitude, a lacuna menor que a permanência e não menor que o período nominal
de registro. Valores positivos são exigidos para todos os limites.

O bloco `planning` da configuração fornece frequência padrão de 10 Hz, duração
de decolagem de 12 s, duração de deslocamento horizontal de 12 s por aresta e
30 s para o pouso. São valores ilustrativos de planejamento matemático, não
parâmetros aprovados para voo real. `--frequency` substitui a frequência para
uma geração. A saída CSV contém tempo relativo, relógio, segmento, posição,
velocidade, aceleração e marcador de permanência nominal. O perfil inicial gera
330 s e quatro permanências nominais totalizando 240 s.

Velocidade/aceleração em deslocamento não têm limites configurados nesta etapa.
O máximo de 0,10 m/s do perfil continua sendo critério proposto para pairado,
não limite de deslocamento. Permanência nominal no plano não significa
permanência contínua verificada por uma máquina de estados ou telemetria.

## Testes seletivos e inspeção

```bash
.venv/bin/python -m unittest discover -s tests/unit -p test_types.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_config.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_clock_backend.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_cli.py -v
.venv/bin/python -m unittest discover -s tests/unit -p test_trajectory.py -v
git diff --cached --check
git diff --check
git diff --stat
git status --short
```

Os testes da CLI exercitam o entrypoint instalado; instale o pacote antes de
executá-los. Os 60 s no relógio manual são tempo de teste avançado explicitamente,
não evidência de permanência física. A infraestrutura Docker continua descrita
no README original e não é necessária para nenhum procedimento deste manual.
