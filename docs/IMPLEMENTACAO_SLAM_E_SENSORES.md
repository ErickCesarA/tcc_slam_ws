# Implementação SLAM, sensores e aquisição

**Estado:** candidata para piloto, não validada em ROS 2. Base:
`f8c01d90932552d3142d9016f373521b49b7735b`, fornecida por ZIP.
A matriz canônica de 144 ensaios (3 métodos × 4 mapas × 2 movimentações ×
2 condições × 3 repetições) não foi alterada. A nova versão não utiliza
nenhum resultado histórico para escolher um vencedor.

## 1. Alterações realizadas e justificativa

| Componente | Antes | Agora / verificação necessária |
|---|---|---|
| Inicialização | GraphSLAM avançava até encontrar fronteiras; outros métodos estacionários | Todos avançam com comando 0,08 m/s por 10 s simulados, após repouso de 2 s, seguidos de repouso de 1 s. A duração independe de mapa e estimativa. Meta de deslocamento comandado 0,80 m; piloto aceita 0,60–1,00 m medidos. Verificar todos os mapas. |
| Segurança experimental | Bootstrap parava de acordo com o próprio mapa | Intertravamento pre-Nav2 usa exclusivamente o LiDAR bruto para impedir aproximação a obstáculo abaixo de 0,30 m, além de prontidão/atualidade do relógio, scan e GT. O bruto não alimenta os estimadores. Se bloqueado, registrar falha de pré-condição e investigar. |
| LiDAR, IMU e odom | Nominal via bridge direto e adverso via nó adicional | Mesma ponte e relé sensorial para ambas as condições. Raw preservado em ambos. Nominal sem perturbação numérica, aplicando só a mesma política de validação dos feixes. |
| Feixes inválidos | MRPT podia inferir livre; EKF descartava NaN e tratava Inf como livre | Normaliza NaN, infinitos, saturação e fora do alcance em NaN (desconhecido), conservando os dados brutos. MRPT usa `considerInvalidRangesAsFreeSpace=0`; EKF descarta não retornos. Conservador: não presume livre sem retorno de obstáculo, pode reduzir cobertura e clearing. Validar Nav2 no piloto. |
| Resolução | Graph 0,03 m; RBPF 0,10 m; EKF 0,05 m | Configurados em 0,05 m nativos; verificar `/map.info.resolution` em execução. Alcance máximo de inserção ajustado para 8 m nos três construtores; o sensor adverso continua limitado a 6,4 m. O mapa de referência por contornos e tolerância é trabalho da análise. |
| Sementes | Adverso manual caía em 1001; RBPF MRPT sorteava por conta própria | Seed adversa explícita obrigatória; mesma regra canônica de 24 sementes pareadas mantida. RBPF e GraphSLAM recebem a seed inteira pelo launch e inicializam o gerador global MRPT antes da execução. Executor confere o parâmetro ROS efetivo. EKF não recebe seed artificial. |
| Ruído LiDAR | Número de sorteios dependia dos feixes elegíveis | Consome sorteios para todos os índices da varredura, antes da seleção dos elegíveis. Então, no mesmo índice de scan de uma sequência sem perdas, os sorteios dos raios compartilhados permanecem alinhados mesmo quando retornos diferem. |
| TF odom | Cadeia nominal e adversa diferente | Sempre gerado a partir da mesma mensagem de odom pelo relé e com o mesmo stamp. TF original do Gazebo é preservado em /raw/tf e não fornece o elo odom->base_link consumido. |
| Ground truth | Stamp de recepção ROS, dependente da chegada de /clock | Stamp de origem do Pose ou Pose_V do Gazebo; sem substituir por relógio de recepção. Mensagem sem stamp é rejeitada, devendo bloquear pré-condição se não existir GT válido. Velocidade no GT não foi disponibilizada. |
| RBPF | Pose zero usada como sentinela de inicialização; primeiro scan válido ignorado; nenhuma checagem temporal explícita | Flag booleana de inicialização; primeiro scan processado se TF disponível; rejeita duplicatas/fora de ordem; publica pose no timestamp efetivo do update. |
| EKF | Fila de mapa podia perder scans silenciosamente ou aguardar TF antigo por tempo indefinido | Contadores de descarte, espera limitada (2 s simulados), publica estatísticas do construtor e pose no instante real de atualização; reduz logs repetidos. |
| Prontidão | Flags cumulativas; espera pré-Nav2 ilimitada; lifecycle manager criado explicitamente além do launch Nav2 | Monitor exige sensores e GT recentes, mapa com células observadas, um publicador de mapa e de cada sensor, relógio progredindo e cadeia TF. Timeout 150 s reais. Reutiliza o navigation_launch.py do Nav2 conforme o projeto original (autostart=False), seguido do lifecycle_manager_navigation próprio (autostart=true, bond_timeout=15 s e nove servidores gerenciados). Docking e following não são ativados. O mapa e a localização são do MRPT. Confirma o estado ativo antes de liberar a movimentação. |
| Simulação | URDF em caminho fixo; dependência de GUI | URDF temporário individual; opção `headless:=true` (servidor Gazebo com renderização headless, sem RViz). GPU LiDAR precisa de backend EGL compatível; checar no PC. |
| Aquisição | Raw e costmaps apenas no adverso | São registrados nos dois perfis; adicionados diagnósticos de cada método, além de conferência de descoberta do gravador. Opção `--somente-gravar` para adiar análise. |
| Proveniência | Hash parcial de arquivos fonte e instalações | Verifica hashes de arquivos de configuração/launch, todos os JSON de rota, scripts do bringup e módulos Python no pacote instalado; registra caminho/hash dos quatro executáveis C++, ambiente, commit, estado dirty, seed real do SLAM e do relé e relatório de bootstrap quando presente. Binário hashado não prova que foi compilado do fonte; rebuild limpo obrigatório antes do congelamento. |

Decisões: preservei os parâmetros probabilísticos próprios (100 partículas, proposta
ótima aproximada do RBPF, parâmetros de associação do EKF, registros de nós/arestas
do GraphSLAM), NavFn/MPPI, perfil numérico de perturbacões e arquivos de rota,
sem calibrar para favorecer algum método. A normalização dos feixes e a resolução
nativa comum são decisões novas; devem ser confirmadas no piloto. Não foram
introduzidas perturbações isoladas ou severidades adicionais, pois mudariam a matriz.
IMU continua registrada, sem afirmar impacto direto nos estimadores quando não
consumida. A escala odométrica média 1,05 é um viés sistemático, não ruído de média zero.

**Limitações do pareamento**: configurações e seeds compartilhadas não tornam
idênticas as trajetórias de um sistema fechado com Nav2. O início de uma sequência
sensorial pode depender da descoberta DDS e da carga da máquina. O piloto deve
conferir perdas e tempos; a bateria automatizada deve controlar a sequência e os limites
de inicialização. Não foi confirmado o controle das fontes internas de aleatoriedade
do Gazebo, MPPI/Nav2 e de todas as threads/bibliotecas MRPT. Semente no processo não
equivale a determinismo bit a bit.

## 2. Dados registrados

- /clock, /ground_truth/odom, /scan, /odom, /imu/data, /tf, /tf_static, /map.
- /raw/scan, /raw/odom, /raw/imu/data, /raw/tf e /sensor_uncertainty/status nos dois perfis.
- /cmd_vel, /cmd_vel_nav, /cmd_vel_smoothed, /exploration/events, /plan,
  /global_costmap/costmap e /local_costmap/costmap.
- GraphSLAM: /feedback/graphslam_stats e /feedback/robot_position (posto no ritmo
  de publicação do grafo, ainda não é necessariamente timestamp de atualização).
- RBPF: /particlecloud e /rbpf/pose_at_update (timestamp da varredura processada).
- EKF: /landmark_observations, /state_viz, /data_association_viz,
  /ekf/pose_at_update e /ekf/map_builder_status.
- Manifesto: hashes, seeds, logs, status, bootstrap (se fornecido), origem do intervalo.

O executor manual legado começa a gravação depois da prontidão do Nav2, portanto o
bootstrap é resumido num JSON/log, mas ainda **não é integralmente gravado na bag**.
O executor automatizado move o início do gravador para antes do bootstrap e manterá dados
suficientes para avaliar a inicialização sem viés. CPU/RAM por processo, auditoria
dos eventos de navegação e a janela fixa desde EXPLORATION_STARTED também
são tratados pelo protocolo da bateria experimental e pela análise. Não usar o legado como bateria oficial.

A auditoria sensorial agora pode processar ambos os perfis:
```bash
python3 validar_incertezas.py 901
```
No nominal, compara raw/relay por stamp (exceto a conversão de feixes inválidos
em desconhecidos) e a coerência odom/TF. No adverso, mantém a reconstrução
independente da perturbação e acrescenta verificações da política de feixes
e TF duplicados. Auditoria preliminar não prova causalidade ou desempenho.

## 3. Bibliografia aplicada

- Trejos et al., *Sensors*, 22, 6903 (2022), DOI 10.3390/s22186903:
  referência para avaliação de pose, mapas, parametrização e recursos computacionais;
  nenhuma nova calibração fatorial foi executada nesta etapa.
- İnce, Yiltas-Kaplan e Keleş, *Electronics*, 14, 4822 (2025),
  DOI 10.3390/electronics14244822: infraestrutura ROS 2/Gazebo comum e condições
  controladas. Não compara os três métodos deste TCC diretamente.
- Felix et al., arXiv:2512.08653 (2025): modelagem fenomenológica controlada e
  reprodutível de degradação LiDAR; os parâmetros de 3D não foram importados para o 2D.
- Grisetti et al., *IEEE Intelligent Transportation Systems Magazine*, 2(4), 31–43
  (2010): separação entre construção e otimização do grafo; preservar o princípio
  do algoritmo e corrigir condições externas.
- Orientações de Thyago Leite de Vasconcelos Lima: diferença entre versões,
  bootstrap, sementes, feixes inválidos, registros/manifestos e métricas.

## 4. Teste local obrigatório (antes da bateria experimental)

### Compilação no workspace Git existente

No repositório Git existente:
```bash
cd ~/tcc_slam_ws
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release 2>&1 | tee build_implementacao_slam.log
```
Confira o resumo do colcon; se houver qualquer erro NÃO continue e envie o log.
Depois, em cada terminal limpo:
```bash
source /opt/ros/lyrical/setup.bash
cd ~/tcc_slam_ws
source install/setup.bash
```
Execute `python3 -m unittest discover -s tests -v`.

### Piloto manual curto (somente para verificar integração, não são ensaios oficiais)

Use inicialmente GUI (`headless:=false`), para distinguir um problema de GPU
headless de um problema do algoritmo. Use IDs acima de 900 e seed **42** apenas
para piloto, repetida nos três métodos e nas duas condições. Não usar IDs oficiais.

Terminal A (por exemplo, GraphSLAM nominal):
```bash
mkdir -p logs/piloto_901
export ROS_DOMAIN_ID=31
export GZ_PARTITION=tcc_piloto_901
export TCC_BOOTSTRAP_REPORT="$PWD/logs/piloto_901/bootstrap.json"
ros2 launch tcc_slam_bringup navigation.launch.py \
  map:=1 slam_method:=graph incertezas:=nao uncertainty_seed:=42 \
  headless:=false graph_output_directory:="$PWD/logs/piloto_901/graph" \
  2>&1 | tee logs/piloto_901/navigation.log
```

Terminal B (mesmo workspace, sourcing e variáveis de A):
```bash
export ROS_DOMAIN_ID=31
export GZ_PARTITION=tcc_piloto_901
export TCC_BOOTSTRAP_REPORT="$PWD/logs/piloto_901/bootstrap.json"
python3 executar_experimento.py 901 --metodo graph --mapa 1 \
  --movimentacao fronteiras --duracao 30 --incertezas nao \
  --seed-incertezas 42 --somente-gravar
python3 validar_incertezas.py 901
```
Ao terminar, Ctrl+C no terminal A, aguardar a saída de todos os processos, conferir
`ros2 node list --no-daemon` antes de iniciar a próxima sessão. Não iniciar
simulações em paralelo. Repetir:
| ID piloto | Método | Condição |
|---|---|---|
| 901 | graph | nao |
| 902 | rbpf | nao |
| 903 | ekf | nao |
| 904 | graph | sim |
| 905 | rbpf | sim |
| 906 | ekf | sim |

Trocar **todas** as ocorrências de 901 (ID, caminho, partição) pelo ID escolhido,
método e condição nos dois terminais. Se necessário, testar M2–M4 também.
Após esses seis pilotos, testar headless e o controlador de rota fixa, sem usar
o plano oficial. O piloto manual serve só à depuração do código; o executor de bateria
automatiza o piloto formal com o mesmo executor da bateria oficial.

### Critérios técnicos a inspecionar

- Sem erro de build, sem travamento de spawn, um lifecycle manager ativo.
- Boot report `status=ok`, duração e deslocamento comum adequados; nenhum
  mapa/estimador é usado para decidir quando parar o movimento comum.
- /raw e /processado com timestamps pareados; /odom e TF iguais por stamp.
- Dados GT provenientes do stamp de origem e continuamente atualizados.
- /map frame=map, resolução efetiva 0,05 m, dados conhecidos; conferir
  `ros2 topic echo /map --once --field info.resolution`, se a CLI instalada
  suportar essa opção.
- Verificar que `ros2 param get /mrpt_rbpf_slam random_seed` ou
  `ros2 param get /mrpt_graphslam_2d random_seed` retorna 42.
- `validacao_sensorial.json` com status ok; investigar avisos, perda de mensagens,
  frequências (LiDAR 10 Hz, IMU 50 Hz nominal), atraso e contagens.
- Verificar visualmente a navegação e a disponibilidade dos diagnósticos.
  Não exigir menor erro de algum método como critério de aceitação.
- Enviar logs de build e dos pilotos, JSON de bootstrap, manifestos,
  relatórios sensoriais e, se possível, respectivas bags.

## 5. Próximas etapas e critérios de bloqueio

1. Confirmar implementação em ROS 2 Lyrical, MRPT e Gazebo instalados.
2. Implementar nova bateria headless com supervisão de subprocessos, escopo
   de domínio/partição, início de bag pré-bootstrap, retries somente de
   infraestrutura, classificação de falhas e retomada de tentativas.
3. Implementar análise oficial (contornos/tolerância, RPE temporal comum,
   baseline odometria, exploração, recursos, comparação pareada, rastreabilidade).
4. Rodar piloto formal dos 12 cenários (método × condição × movimentação),
   validar ambiente/software, hashes, métricas e taxa de aquisição.
5. Congelar commit/tag de código, artefatos instalados e plano, sem misturar registros
   preliminares com oficiais. Só então executar os 144.

Nenhuma alteração no TCC LaTeX, nenhuma simulação oficial e nenhum resultado
experimental foram produzidos nesta etapa. Falhas de compilação, de backend EGL,
ausência de stamp no Gazebo e particularidades da versão do Nav2/MRPT são riscos
a confirmar. O conjunto histórico foi mantido apenas como infraestrutura legada.
