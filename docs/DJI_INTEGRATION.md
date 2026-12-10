# DJI-01A — ambiente Android e sample oficial

Auditoria de 10/12/2026, branch `feature/dji-adapter`, base
`7bc68fd1055d87dce7602b62a7164155dbd0cfd5`. Núcleo Python, adaptador PX4 e
FSM preservados. Sem bridge Python–Android, adaptador DJI Python ou Questão 2.

## Origem, licença e compatibilidade

Fonte: [Mobile-SDK-Android-V5 oficial](https://github.com/dji-sdk/Mobile-SDK-Android-V5),
tag `V5.21.0`, commit `0910427c9e36ee2c8bbfaea59ce087e009b9741d`.
A versão estável 5.21.0 foi publicada em 01/12/2026. A tabela oficial inclui
Mini 4 Pro com RC-N2/RC-N3; o suporte ao Mini 4 Pro começou na 5.13.0.
Na tabela da 5.21.0 constam firmware Mini 4 Pro 01.00.1100 e RC-N2 01.01.0300.
É compatibilidade documental, não identificação do conjunto disponível.
Não houve atualização de firmware.
[Notas oficiais](https://developer.dji.com/doc/mobile-sdk-tutorial/en/index.html).

O sample é MIT, copyright DJI; o SDK binário tem EULA DJI e avisos
FFmpeg/LGPL 2.1. A licença original está em `android/DJI_LICENSE.txt`.
Não tratar o SDK inteiro como MIT.

`android/upstream.lock.json` fixa origem e ferramentas. A fonte é exportada
para `android/upstream/`, ignorado pelo Git e sem `.git` aninhado. Os módulos
e assets originais são preservados integralmente. Esse modelo evita versionar
APKs, keystores de exemplo e caches. O script de obtenção recusa sobrescrever
uma árvore existente. Na DJI-01B, alterações precisam de patches versionados
sobre esse commit, conforme `android/README.md`; não confiar apenas na cópia
ignorada. A comparação inicial dos 3.006 arquivos com a origem não encontrou
alterações; `logs/dji_01a_run01/upstream_verification.json` registra a verificação.

## Ambiente mínimo

| Componente | Versão / motivo |
|---|---|
| JDK local | Eclipse Temurin 17.0.21.1+2, com javac; AGP requer JDK 17 |
| Gradle | 8.12, exclusivamente o Wrapper original |
| Android Gradle Plugin | 8.7.0, declarado no projeto |
| Kotlin | 2.1.0, declarado no projeto |
| compileSdk / targetSdk / minSdk | 35 / 35 / 24 (Android 7.0 mínimo) |
| Build Tools | 34.0.0, padrão do AGP 8.7 |
| SDK Platform | android-35, revisão 2 |
| Command-line Tools | 17.0, download oficial fixado e conferido por checksum |
| Platform Tools / ADB | 37.0.3 / protocolo 1.0.41 |
| ABI do sample | somente arm64-v8a |
| Android Studio / emulador / imagens | não instalados |
| NDK / CMake | não instalados; apenas bibliotecas nativas precompiladas |

A propriedade upstream `NDK_VERSION=28.0.13004108` não é referenciada como
`ndkVersion` nos módulos usados; não existe `externalNativeBuild`. O aviso
sobre impossibilidade de remover símbolos resulta em empacotamento das
bibliotecas originais, não exige instalar NDK para este APK debug.
[Compatibilidade do AGP 8.7](https://developer.android.com/build/releases/agp-8-7-0-release-notes).

Instalação dedicada: `$HOME/.local/share/p2-android`, substituível por
`P2_ANDROID_ROOT`. Subdiretórios: `jdk/`, `sdk/`, `gradle/` (cache privado),
`android-user/` e `downloads/`. `env.sh` configura somente o processo/shell
atual. Java global 21 e ambientes existentes não foram substituídos.
Sem sudo, limpeza de disco ou execução de Gazebo. Marcos de espaço nos logs.

## Estrutura e dependências

Projeto Gradle: `android/upstream/SampleCode-V5/android-sdk-v5-as/`.
Aplicativo: **`:sample`**, em `../android-sdk-v5-sample/`.
Código reutilizado: **`:uxsdk`**, em `../android-sdk-v5-uxsdk/`.
Os módulos Open Pilot e `psdk-bridge` permanecem no settings original,
mas a tarefa solicitada é somente `:sample:assembleDebug`.

`dependencies.gradle` fixa `dji-sdk-v5-aircraft:5.21.0` e
`dji-sdk-v5-aircraft-provided:5.21.0` (compileOnly), e declara
`dji-sdk-v5-networkImp:5.21.0`. Não foram adicionadas dependências ao sample.
AndroidX, RxJava, MapLibre, Google Maps, Glide, WPMZ e bibliotecas auxiliares
seguem as versões e repositórios do código oficial.

## Reprodução e configuração privada da App Key

Na raiz deste repositório, Ubuntu x86_64 com curl, git, tar e python3:

```bash
scripts/android/fetch_sample.sh
scripts/android/setup.sh
scripts/android/build_sample.sh
```

O setup apresenta as licenças do Android SDK. Nesta sessão foi usado
`yes | scripts/android/setup.sh > logs/dji_01a_run01/setup.log 2>&1`, com somente
Platform Tools, Platform 35 e Build Tools 34.0.0 além de JDK/Command-line Tools.
A exportação inicial reutilizou o clone da tag em `/tmp`:

```bash
mkdir -p android/upstream
git -C /tmp/p2-dji-msdk-v5-5.21.0 archive HEAD SampleCode-V5 LICENSE.txt README_EN.md | tar -x -C android/upstream
scripts/android/build_sample.sh > logs/dji_01a_run01/build_original.log 2>&1
```

Comando efetivo após carregar `scripts/android/env.sh`:
`./gradlew --no-daemon --console=plain --max-workers=2 :sample:assembleDebug`.
Aplicativo original: versionName 1.0, versionCode 1. O debug usa o keystore
público de exemplo da DJI e é somente para desenvolvimento. O APK já incluído
em `src/main/assets/apk/` é um asset upstream, não nosso resultado de build.

No [DJI Developer](https://developer.dji.com/), entrar em Developer Center →
Apps → Create App, escolher Mobile SDK / plataforma Android, nome sugerido
`P2 PSI3442 Mini4Pro`, **Package Name `com.dji.sampleV5.aircraft`**
(respeitar maiúsculas). Completar a ativação solicitada e obter a App Key.
[Tutorial oficial](https://developer.dji.com/doc/mobile-sdk-tutorial/en/Mobile-SDK/quick-start/run-sample.html).

Configurar somente no terminal local, sem enviar a chave na conversa:

```bash
python3 scripts/android/configure_key.py
scripts/android/build_sample.sh
```

O script lê sem eco e grava `AIRCRAFT_API_KEY` com permissão 0600 em
`$P2_ANDROID_ROOT/gradle/gradle.properties`, fora do repositório. A propriedade
do Gradle User Home dedicado prevalece sobre o placeholder upstream;
`manifestPlaceholders["API_KEY"]` é preservado. Não usar chave em argumentos
`-P`, shell tracing, dumps de propriedades ou `--debug`. O .gitignore cobre
`android/local/`, local.properties, .gradle, APK/AAB e keystores.
O APK contém a chave no manifest: manter APK com chave apenas local, sem
publicá-lo ou registrar o valor do manifest. A inspeção registra somente um
booleano de placeholder. Mudança de chave exige recompilar e reinstalar.
Sem chave, compilar o placeholder não comprova registro do SDK.

## Validação física pendente: procedimento sem voo

`adb devices -l` não encontrou aparelho nesta sessão. Modelo do celular,
Android, ABI e modelo físico do controle não foram confirmados. RC-N2 é
presumido; Mini 4 Pro foi informado pelo operador. Instalação, inicialização,
permissões, registro e telemetria reais exigem hardware e App Key válidos.

Quando disponível, habilitar opções do desenvolvedor e depuração USB no
celular, usar cabo de dados e autorizar a impressão digital do computador.
Definir DEVICE_SERIAL com o serial retornado pelo primeiro comando:

```bash
source scripts/android/env.sh
adb devices -l
adb -s "$DEVICE_SERIAL" shell getprop ro.build.version.release
adb -s "$DEVICE_SERIAL" shell getprop ro.build.version.sdk
adb -s "$DEVICE_SERIAL" shell getprop ro.product.cpu.abilist
adb -s "$DEVICE_SERIAL" install -r android/upstream/SampleCode-V5/android-sdk-v5-sample/build/outputs/apk/debug/sample-debug.apk
adb -s "$DEVICE_SERIAL" shell am start -n com.dji.sampleV5.aircraft/dji.sampleV5.aircraft.DJIAircraftMainActivity
```

Os comandos com serial são procedimento futuro, não executados sem celular.
Conferir as permissões solicitadas pelo sample na tela, sem concessão
indiscriminada por script. Manter rede para o primeiro registro e confirmar
`Registration Status: Registered`, sem expor chave.

Solicitar ao operador identificação da etiqueta do controle e preparação em
bancada, aeronave imóvel, motores desligados, área livre e supervisão local.
Conectar o celular ao controle e aceitar o acessório USB na tela. O único USB
pode exigir desconectar o computador após instalar. Conferir produto,
conexão e telemetria. Não acionar takeoff/landing, Virtual Stick, atualização
de firmware ou opções de segurança. Não há comprovação física por lista
documental, mensagens injetadas ou simples geração de APK.

## Mapa reutilizável para DJI-01B

Base de todos os caminhos: `android/upstream/SampleCode-V5/`.
`S` = `android-sdk-v5-sample/src/main/java/dji/sampleV5/aircraft/`.
`U` = `android-sdk-v5-uxsdk/src/main/java/dji/v5/ux/`.
São caminhos reais do commit fixado, sem afirmação de exercício no hardware.

| Função | Arquivos / interface |
|---|---|
| Carga nativa e Application | `S/DJIAircraftApplication.kt`, `S/DJIApplication.kt`: Helper.install e initMobileSDK |
| Inicialização/registro | `S/models/MSDKManagerVM.kt`: SDKManager.init/registerApp, callbacks de registro e inicialização |
| Conexão/desconexão | mesmo MSDKManagerVM: onProductConnect/onProductDisconnect/onProductChanged; `S/models/MSDKInfoVm.kt`: KeyConnection/cancelListen |
| Produto e firmware | `S/models/MSDKInfoVm.kt`: ProductKey.KeyProductType e KeyFirmwareVersion |
| Posição geográfica | `U/map/MapWidgetModel.java`: KeyAircraftLocation3D; `U/flight/waypoint/WaypointTelemetry.kt`: KeyAircraftLocation |
| Altitude relativa | `U/core/widget/altitude/AltitudeWidgetModel.kt`: KeyAltitude, KeyTakeoffLocationAltitude |
| Velocidades | `U/core/widget/verticalvelocity/VerticalVelocityWidgetModel.kt`, `U/core/widget/horizontalvelocity/HorizontalVelocityWidgetModel.kt`: KeyAircraftVelocity |
| Atitude/orientação | `U/core/widget/compass/CompassWidgetModel.kt`: KeyAircraftAttitude, KeyCompassHeading |
| Estado de voo/motores | `U/flight/takeoff/TakeOffWidgetModel.kt`: KeyIsFlying/KeyAreMotorsOn; WaypointTelemetry: KeyFlightMode |
| Bateria | `U/core/widget/battery/BatteryInfoWidgetModel.kt`: BatteryKey.KeyChargeRemainingInPercent |
| Virtual Stick | `S/models/VirtualStickVM.kt`, `U/flight/virtualstick/controller/VirtualStickController.kt`, `U/flight/virtualstick/internal/DefaultVirtualStickController.kt`: enable/disableVirtualStick, sendVirtualStickAdvancedParam, modo avançado e listeners de autoridade |
| Decolagem/pouso | `S/models/BasicAircraftControlVM.kt`: KeyStartTakeoff/KeyStartAutoLanding; confirmação em TakeOffWidgetModel e ReturnHomeWidgetModel |
| Vídeo/frames | `S/models/CameraStreamDetailVM.kt`, `U/media/camerastream/multicamera/internal/DefaultCameraStreamGateway.kt`: MediaDataCenter.cameraStreamManager, addFrameListener/addReceiveStreamListener/putCameraStreamSurface |
| Liberação de listeners | MSDKInfoVm.removeListener/cancelListen, CameraStreamDetailVM.onCleared/cleanup e DefaultCameraStreamGateway.removeFrameListener/removeReceiveStreamListener |

As APIs de vídeo distinguem stream comprimido, Surface e frames decodificados.
Consultar câmeras disponíveis e formato suportado; não assumir taxa e tamanho
do live view iguais aos da gravação.
[ICameraStreamManager](https://developer.dji.com/api-reference-v5/android-api/Components/IMediaDataCenter/ICameraStreamManager.html).

## Limitações para a integração futura

Chaves geográficas não equivalem a posição cartesiana indoor.
KeyAircraftVelocity usa NED e m/s; atitude usa graus. A futura integração deve
converter Z para cima e yaw para radianos/eixos do núcleo, calibrar origem e
representar ausência explicitamente. Não copiar os defaults zero de widgets
como evidência de medida válida.
[FlightControllerKey](https://developer.dji.com/api-reference-v5/android-api/Components/IKeyManager/Key_FlightController_FlightControllerKey.html).

O AltitudeWidgetModel chama KeyAltitude de AGL e soma KeyTakeoffLocationAltitude
para exibir AMSL. Essa apresentação upstream não certifica altura geométrica
ao piso: origem de decolagem, deriva barométrica, ponto medido e leitura
inferior precisam ser qualificados. KeyUltrasonicHeight é genérica, em dm,
podendo integrar outros sensores conforme o modelo; seu nome não comprova
ultrassom nem disponibilidade no Mini 4 Pro. Não presumir covariância,
reset counters, timestamp ou precisão equivalentes aos do PX4.

O Mini 4 Pro tem visão binocular omnidirecional e infravermelho 3D inferior;
não se presume RTK. As especificações exigem textura e iluminação adequada
(>15 lux). A precisão de hover anunciada com visão é ±0,1 m em condições de
teste, não certificação do erro em nossa missão.
[Especificações DJI](https://www.dji.com/mini-4-pro/specs).
O manual (páginas 57–59) descreve limitações com água, transparência, padrões
repetidos e pouca luz. O sistema visual inferior auxilia sem GNSS, mas não
assegura localização métrica indoor.
[Manual oficial](https://dl.djicdn.com/downloads/DJI_Mini_4_Pro/20240627/DJI_Mini_4_Pro_User_Manual_en.pdf).

A lista explícita da API 5.21.0 para proteção de obstáculos em Virtual Stick
inclui M300/M350, M30, Mavic 3E e Mavic 3M, **não Mini 4 Pro**. Não contar com
essa proteção em Virtual Stick nesse equipamento. A recomendação de envio
é 5–25 Hz, não uma taxa de telemetria comprovada. Virtual Stick não foi
habilitado. Qualidade dos dados, proteções e perda de conexão exigem validação
específica, sem extrapolar o sample ou o PX4.
[IVirtualStickManager](https://developer.dji.com/api-reference-v5/android-api/Components/IVirtualStickManager/IVirtualStickManager.html).

## Evidências

Diretório exclusivo `logs/dji_01a_run01/`: inventário inicial, instalação,
comparação da fonte, build original e regressão. Nenhum log anterior foi
sobrescrito. O relatório final consolida o APK e as pendências. Compilação,
instalação, registro e conexão são gates distintos. Sem validação física,
o veredicto máximo é PARTIAL. DJI-01B depende das pendências documentadas.

Resultado consolidado: **DJI_01A_VERDICT = PARTIAL**. Build original aprovado
em 4 min 58 s (59 tarefas), assinatura v2 e alinhamento ZIP conferidos.
APK: `android/upstream/SampleCode-V5/android-sdk-v5-sample/build/outputs/apk/debug/sample-debug.apk`,
**235.247.335 bytes**, SHA-256
`0e3e31ba7336608cc63c3da919668df3da7e9071516dd50acc21164601144acc`.
Manifest conferido sem expor chave: package esperado, min24, target35,
placeholder oficial presente. ABI arm64-v8a, 64 bibliotecas nativas.
A comparação após build também preservou todos os 3.006 arquivos oficiais.
Regressão: 156 testes aprovados em 20,664 s. Inventário final e relatório com
todos os campos: `logs/dji_01a_run01/report.json` e `report.txt`.
Restam App Key privada, celular, instalação, abertura, registro e conexão/telemetria
físicas. Nenhum comando de voo real, commit ou push. Código futuro não iniciado.
