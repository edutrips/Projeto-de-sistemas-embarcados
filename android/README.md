# Base oficial DJI MSDK V5

`upstream.lock.json` fixa a tag e o commit oficiais, ferramentas e dependências
principais. `DJI_LICENSE.txt` preserva a licença MIT do sample, a referência à
EULA do SDK e os avisos de FFmpeg/LGPL. O SDK binário não é licenciado como MIT.

`scripts/android/fetch_sample.sh` exporta a fonte oficial em `android/upstream/`,
sem `.git`. Esse diretório é ignorado: contém exemplos alheios ao escopo,
assets grandes, um APK embarcado no próprio sample e o keystore público de
exemplo. Nada disso precisa entrar no histórico do nosso projeto. Os módulos
e assets originais são preservados para compilar o sample integralmente.

O módulo usado é `:sample`, com dependência em `:uxsdk`; os módulos Open Pilot
permanecem como fornecidos, mas não são executados. O projeto Gradle está em
`upstream/SampleCode-V5/android-sdk-v5-as/` e o código do aplicativo em
`../android-sdk-v5-sample/`.

Não executar `fetch_sample.sh` sobre uma árvore existente. Na DJI-01B, qualquer
alteração nessa árvore deve ser preservada como patch versionado em
`android/patches/`, aplicado sobre o commit fixado; não confiar apenas na cópia
ignorada. DJI-01A não altera a lógica do aplicativo.

Ambiente, App Key, build, instalação e mapa dos arquivos reutilizáveis estão em
[docs/DJI_INTEGRATION.md](../docs/DJI_INTEGRATION.md).
