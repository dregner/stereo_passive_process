# Aquisição Bayer para BFS-U3-50S4C-C

## BayerRG12p: padrão atual do modo bruto

`acquisition_mode=raw_bayer` agora usa `raw_pixel_format=BayerRG12p` por padrão.
O modo `legacy` continua BayerRG8. Para repetir a aquisição bruta anterior em
8 bits, use `raw_pixel_format=BayerRG8` explicitamente.

```bash
source /opt/ros/jazzy/setup.bash
ros2 run passive_stereo_capture passive_stereo_node --ros-args \
  -p acquisition_mode:=raw_bayer -p raw_pixel_format:=BayerRG12p \
  -p frame_rate:=30.0 -p color_correction_enabled:=false \
  -p trigger_mode:=true -p trigger_generator:=external -p trigger_source:=Line3 \
  -p record_raw_enabled:=true -p raw_image_output_dir:=/tmp/rov_bayer12p
```

Esse exemplo mantém os seriais padrão e exige pulsos externos. Use os seriais e
o gerador de trigger efetivos do ROV. É necessário compilar/instalar a alteração
antes de executar `ros2 run` da instalação habitual.

No formato de 12 bits, o nó solicita `AdcBitDepth=Bit12` e rejeita a inicialização
se não conseguir ler esse valor efetivo. O formato real de cada payload também
é conferido. Isso evita transportar 12 bits contendo somente uma aquisição de
ADC em 8 bits. Existem até 4096 códigos por pixel, contra 256 em 8 bits; ruído,
exposição e saturação ainda limitam a informação útil.

Gravador contínuo e snapshot bruto salvam `left/<stamp>.bayer12p` e
`right/<stamp>.bayer12p`, acompanhados dos respectivos `.json`. O arquivo é o
fluxo **PFNC BayerRG12p**, sem cabeçalho, debayer, CCM, gamma ou desempacotamento.
Cada linha contém dois pixels em três bytes, sem padding USB:

```
b0 = p0[7:0]
b1 = p0[11:8] | (p1[3:0] << 4)
b2 = p1[11:4]
p0 = b0 | ((b1 & 0x0f) << 8)
p1 = (b1 >> 4) | (b2 << 4)
```

Este formato difere de `BayerRG12Packed`. Na resolução completa, uma linha tem
3672 bytes e cada imagem tem 7.520.256 bytes. O JSON informa `pixel_format`,
`packing`, `valid_bits=12`, profundidade do ADC, geometria em pixels, stride do
SDK, stride da memória própria e `saved_stride_bytes`/`saved_size_bytes`.
O arquivo `.bayer12p` não é PNG; precisa de leitor compatível ou desempacotamento
posterior para uint16 antes de debayer.

Na API C++, a matriz CV_8UC1 contém **linhas de bytes**: 2048 linhas × 3672 colunas
para BayerRG12p completo. As 2448 colunas de pixels estão no metadado `width`.
A cópia única na aquisição preserva os bytes empacotados e remove o padding;
o restante do contrato de propriedade continua igual. Para CUDA, envie 3672
bytes por linha e use kernel compatível com PFNC 12p.

O tópico Image usa `encoding=bayer_rggb12p`, um **encoding customizado**, com
`width=2448`, `height=2048` e `step=3672`. Não o interprete como `bayer_rggb16`;
cv_bridge/image viewers padrão precisam de um consumidor que desempacote 12p.
A aquisição BayerRG8 opcional mantém `bayer_rggb8` e gravação PNG monocanal.

O tráfego de pixels passa a 225,6 MB/s por câmera, 451,2 MB/s por par a 30 Hz,
sem overhead. O manual lista BayerRG12p/ADC12 em resolução completa com ISP Off;
a meta continua 30 pares/s, sem garantia de throughput USB/disco. Os testes
locais verificam preservação exata dos bytes de 12 bits (incluindo valores 0,
4095 e padrões com bits baixos/altos), exclusão de padding, metadados e rejeição
de geometria incorreta. A captura física continua pendente do acesso às câmeras.

## Arquitetura e modos

Antes desta alteração, o Spinnaker já entregava BayerRG8: duas threads obtinham
imagens, clonando a matriz antes de `Image::Release()`. Uma terceira thread
formava pares. O callback encaminhava Bayer ao SLAM e a uma fila de conversão
CPU/CUDA para profundidade e preview. CCM opcional ocorria nessa thread de cor.
O gravador contínuo salvava Bayer monocanal; o serviço `save_raw_images`, apesar
do nome, fazia debayer antes de salvar PNG.

`acquisition_mode=legacy` é o padrão e conserva esses caminhos, parâmetros,
conversões e pixels do snapshot (agora acompanhado de metadados JSON). `acquisition_mode=raw_bayer` acrescenta
uma saída dedicada, sem debayer, CCM, CLAHE, gamma de host ou mapeamento tonal.
Nesse modo SLAM, profundidade e preview são ignorados, nenhuma calibração é
necessária e CCM/MAVLink habilitados são rejeitados. Não há substituição automática
do algoritmo de cor do modo legado.

```bash
source /opt/ros/jazzy/setup.bash
ros2 run passive_stereo_capture passive_stereo_node --ros-args \
  -p acquisition_mode:=raw_bayer \
  -p cam_left_serial:=23267852 -p cam_right_serial:=23267854 \
  -p frame_rate:=30.0 -p exposure_time:=10000.0 \
  -p gain_auto:=false -p gain:=0.0 \
  -p color_correction_enabled:=false \
  -p trigger_mode:=true -p trigger_generator:=external \
  -p trigger_source:=Line3 \
  -p record_raw_enabled:=true -p raw_image_output_dir:=/tmp/rov_bayer
```

O exemplo exige o pulso externo já existente no ROV. Para os geradores do processo,
continue usando `trigger_generator=gpio` ou `pwm` e seus parâmetros atuais.
`trigger_mode=false` permite teste livre, sem sincronismo de exposição.
O launch também aceita `acquisition_mode:=raw_bayer`; seu arquivo YAML deve manter
CCM e MAVLink desabilitados. Não alteramos os arquivos de configuração do ROV.

## Capacidade documentada e verificação efetiva

A [tabela oficial deste modelo](https://softwareservices.flir.com/BFS-U3-50S4/latest/Model/spec.html)
lista 2448 × 2048, BayerRG8 e até 72 FPS com ISP desligado e ADC de 8 bits.
Assim, 30 pares/s cabe na capacidade nominal; não é uma medição deste programa.
O tráfego de pixels é 150.4 MB/s por câmera, 300.8 MB/s no par, sem overhead USB.
No formato opcional BayerRG8, o ADC é lido, não forçado a 8 bits: formato de transporte e profundidade do ADC
são conceitos diferentes. A exposição é limitada ao período menos 500 µs,
como no modo original. USB, controlador compartilhado, armazenamento e carga
no Jetson precisam ser medidos no ROV.

O bruto exige os dois seriais configurados e presentes, ou ambos vazios para
autodetecção; não substitui silenciosamente uma câmera configurada ausente.
O modo bruto solicita aquisição contínua, binning e decimação 1, ROI completa,
OffsetX/Y zero, ReverseX/Y falsos e o formato bruto selecionado. Lê de volta formato, geometria,
controles e trigger; rejeita saída diferente de 2448 × 2048 no formato selecionado, sem espelhos.
A programação de taxa/exposição/ganho continua usando limites do nó; os valores
solicitados não são apresentados como valores efetivos.

Os [controles do modelo](https://softwareservices.flir.com/BFS-U3-50S4/latest/Model/public/ImageFormatControl.html)
incluem `IspEnable`, `AdcBitDepth`, `PixelColorFilter`, binning, decimação e ROI.
O [controle analógico](https://softwareservices.flir.com/BFS-U3-50S4/latest/Model/public/AnalogControl.html)
documenta `GammaEnable`, balanço de branco e a interação gamma/LUT.
A [CCM](https://softwareservices.flir.com/bfs-u3-50s4/latest/Model/public/ColorTransformationControl.html)
é condicionada ao ISP. Disponibilidade depende do firmware e estado dos nós.

Solicitamos GammaEnable=false, LUTEnable=false (LUT1), CCM RGBtoRGB=false,
SaturationEnable=false e SharpeningEnable=false, depois IspEnable=false.
O bypass do ISP **precisa ser lido como falso**; caso contrário a inicialização
falha. Um estágio ainda legível como habilitado também causa falha. Leituras
anteriores ao bypass são preservadas com sufixo `BeforeIspBypass`; as posteriores
podem ficar indisponíveis devido às dependências. `unavailable`, `unreadable` e
`error:...` são estados desconhecidos, nunca sinônimos de desligado. Quando esses
nós ficam ocultos, a evidência para o caminho bruto é o bypass verificado do ISP,
não uma alegação de que cada chave foi lida como falsa. Confira o JSON de ambas
as câmeras na partida. BlackLevel e compensação de preto são registrados, não
recalibrados; Bayer8 não representa diretamente os bits originais do ADC.

BalanceWhiteAuto é solicitado Off no bruto. Os ganhos Red/Blue são registrados
quando acessíveis, inclusive se residuais de configuração anterior; o metadado
`white_balance_application=ISP_bypassed` descreve o caminho. No legado, os ganhos
são amostrados após recepção: com AWB contínuo, **não são valores latched por
exposição**. Não existe alegação de associação temporal exata desses ganhos.

## Contrato por imagem

`RawFrame::metadata` e `StereoFrame::{left,right}_metadata` preservam informações
independentes para os dois lados. As imagens do gravador contínuo e os snapshots do
modo bruto têm arquivos JSON de mesmo nome em `left/` e `right/`. Para BayerRG8, PNG é monocanal
sem perda: os bytes do mosaico são preservados, sem padding de transporte.

No bruto, publicamos sob `/Passive` (ou o parâmetro `namespace`):

| Saída | Conteúdo |
| --- | --- |
| `left/image_raw`, `right/image_raw` | sensor_msgs/Image, `bayer_rggb12p` (customizado) ou `bayer_rggb8` |
| `left/raw_metadata`, `right/raw_metadata` | std_msgs/String com JSON |

Os valores JSON são strings, inclusive inteiros, para não perder precisão de IDs
e timestamps de 64 bits. `pair_key` identifica o par; os headers ROS de ambas as
imagens usam a recepção esquerda para agrupar o par. Metadados contêm recepção
individual e timestamp da câmera. Tópicos têm QoS SensorData e podem perder
mensagens independentemente: correlacione `host_receipt_ns` esquerdo/`pair_key`
com o stamp ROS do par. Para associação completa use a API C++ ou arquivos Bayer+JSON.

Cada imagem inclui câmera, serial/modelo/firmware, formato real do payload,
CFA `RGGB` (R G / G B na origem entregue), largura/altura reais, `sdk_stride_bytes`,
`stride_bytes` da matriz própria, 12 bits empacotados ou 8 bits unpacked conforme o formato, alinhamento, timestamp/clock, frame ID, host receipt, ROI, espelhos,
controles ISP/gamma/LUT/CCM, AWB/ganhos, ADC, preto e configuração de trigger.
`ExposureTime_us` e `Gain_dB` vêm de chunks da imagem ou são `unavailable`;
nunca se disfarça uma leitura atual como valor da exposição. Valores dos nós na
configuração também ficam registrados separadamente. Configurações estáticas
são lidas antes de iniciar aquisição e replicadas nos metadados: não há escrita
de parâmetros de câmera durante a captura por este nó.

## Sincronização, filas e meta de 30 pares/s

Preservamos o emparelhamento existente: FrameID igual em hardware trigger tem
prioridade; caso contrário há fallback pela chegada ao host (tolerância padrão
75% de um período). Isso não prova correspondência física quando há perdas ou
offset dos contadores. Câmeras em free-run não ficam sincronizadas por esse
algoritmo. Timestamps das câmeras são clocks independentes, sem mapeamento para
ROS/PTP. A geração do trigger só começa depois de ambas estarem armadas.

Filas de aquisição têm quatro imagens por lado; a fila de saída tem um par
pendente e descarta o mais antigo. Publicação DDS ocorre fora da aquisição.
O gravador usa sua fila limitada existente. `PairsHz` mede pares formados na
janela do relatório; `RawOutputDropped` mede descarte da fila de publicação.
Os contadores do gravador informam perdas e gravações. 30 pares adquiridos/s não
garantem 30 pares publicados ou gravados/s. Teste por pelo menos 60 s com os dois
consumidores ativos, conte imagens/JSON por lado e confira incompletos e descartes.

## Propriedade dos buffers e futura integração CUDA

1. `GetNextImage()` entrega um buffer do pool Spinnaker. A matriz `view` apenas
   empresta `GetData()`, respeitando `GetStride()`. Ela não pode escapar da aquisição.
2. Há **uma cópia** `view.clone()` para matriz CV_8UC1 própria de linhas de bytes. Um guard RAII chama
   `Release()` inclusive em exceções; o buffer USB retorna imediatamente após a
   cópia. Não há conversão de formato no grabber.
3. Cópias de `RawFrame`, `StereoFrame` e filas compartilham armazenamento
   refcountado do OpenCV. Os consumidores devem tratar pixels como imutáveis.
   A memória vive até a última referência à matriz ser destruída e continua
   válida após parar/desinicializar as câmeras.
4. Mensagens ROS exigem sua própria alocação/cópia quando há assinante; nenhum
   buffer de imagem ROS é criado sem assinante. Gravação 12p escreve os bytes diretamente; PNG em BayerRG8 comprime os mesmos
   bytes. Essas etapas não retêm buffers Spinnaker.
5. A memória atual é CPU pageable, não pinned e não memória CUDA. Para upload
   assíncrono futuro, retenha o `StereoFramePtr` até o evento CUDA confirmar fim
   da leitura; use `stride_bytes` no `cudaMemcpy2DAsync`. Se introduzir pool pinned,
   sua devolução deve depender do evento e da última referência de consumidor.
   Não faça `cudaHostRegister`/unregister a cada frame nem prometa zero-copy USB/GPU.
   Reter `ImagePtr` diretamente precisaria de pool dimensionado, backpressure e
   teardown que espere todos os consumidores; esta alteração evita esse acoplamento.

## Spinnaker versus OpenCV

A ferramenta `tools/compare_debayer.cpp` faz a comparação **fora da captura**,
sem WB, CCM ou gamma. Usa o mesmo Bayer e salva PNGs com ordem de canais explícita.
Sem argumentos, usa RGGB constante (R=220, G=100, B=30) para detectar inversão R/B.
Isso testa CFA/ordem de canais, não qualidade de reconstrução espacial.

```bash
cmake -S . -B /tmp/passive_bayer_build -DPASSIVE_BAYER_VALIDATION=ON \
  -DMAVLINK_INCLUDE_DIR=/home/daniel/c_library_v2
cmake --build /tmp/passive_bayer_build -j2
ctest --test-dir /tmp/passive_bayer_build --output-on-failure
/tmp/passive_bayer_build/compare_debayer /caminho/left/123.png /tmp/debayer_comparison
```

O [OpenCV](https://docs.opencv.org/4.x/d8/d01/group__imgproc__color__conversions.html)
tem bilinear, VNG e edge-aware. O SDK instalado documenta HQ_LINEAR como equilíbrio
entre velocidade/qualidade, e DIRECTIONAL_FILTER como opção de maior qualidade
com custo de memória (`/opt/spinnaker/include/SpinnakerDefs.h`). Isso não demonstra
superioridade universal sobre OpenCV. O [exemplo oficial do SDK](https://softwareservices.flir.com/Spinnaker/4.4/examples/cpp/Acquisition.html)
usa HQ_LINEAR, sem oferecer comparação de qualidade com OpenCV.

Medição local inicial, CPU x86_64, OpenCV 4.6.0, 2448 × 2048 sintético, uma
conversão de aquecimento e média de dez execuções; não é medição do Jetson/ROV:

| Algoritmo | ms/imagem | ms/par sequencial |
| --- | ---: | ---: |
| OpenCV bilinear RGGB explícito | 0.19 | 0.39 |
| OpenCV edge-aware | 0.23 | 0.45 |
| OpenCV VNG | 18.72 | 37.44 |
| Spinnaker HQ_LINEAR | 11.97 | 23.94 |
| Spinnaker DIRECTIONAL_FILTER | 62.80 | 125.59 |

As políticas de threads das bibliotecas diferem; não normalize esses números
como comparação intrínseca dos algoritmos. A ferramenta inclui no tempo a
criação/conversão da saída de cada biblioteca. Nenhum resultado acima avalia
fidelidade de cor, ruído, zippering ou falso detalhe em cenas subaquáticas.
Compare os PNGs dos mesmos frames do ROV com bordas, carta de cores, partículas,
ruído e luzes reais; meça latência p95 e throughput no Jetson antes de escolher.

Achado reproduzível: o legado usa `COLOR_BayerRG2RGB`, que produz **BGR** para o
mosaico PFNC RGGB. No sintético, a variável chamada RGB contém [30,100,220],
enquanto `COLOR_BayerRGGB2RGB` e o SDK RGB8 dão [220,100,30]. Preview JPEG e parte
do empacotamento da nuvem já tratam esses dados como BGR; por isso não se deve
apenas trocar a constante globalmente. Uma CCM interpretada como RGB nesse
caminho pode atuar nos canais errados. Preservamos o legado e isolamos essa
questão para a próxima etapa de correção de cor, sem alterar o mosaico bruto.

## Validação e limites desta execução

A compilação completa e os testes offline verificam os pixels do snapshot legado, CFA dos algoritmos,
preservação byte a byte do Bayer com stride/padding, JSON, IDs de 64 bits e
rejeição de imagem inválida. A enumeração USB local falhou (`lsusb`: libusb -99;
o exemplo Enumeration do SDK terminou com sinal 11). Portanto não houve leitura
de nós de câmeras físicas nem teste de 30 pares/s nesta execução. Os logs efetivos
serão produzidos quando o nó executar no ROV; os valores do manual não substituem
essa leitura. libgpiod e OpenCV CUDA não estão disponíveis no build local,
embora o compilador/runtime CUDA esteja instalado.
