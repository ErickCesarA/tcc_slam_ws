# TCC SLAM — Robô diferencial e comparação de métodos SLAM

Projeto acadêmico de Engenharia Mecânica desenvolvido no Instituto Federal da
Paraíba (IFPB), por Erick César de Farias Albuquerque Filho, sob orientação de
Thyago Leite Vasconselos Lima.

**Tema:** Avaliação da influência do ruído sensorial e das características
ambientais no desempenho de algoritmos SLAM para robôs móveis.

O workspace integra ROS 2 Lyrical, Gazebo Sim, MRPT, Nav2 e RViz2 para simular um
robô diferencial, executar experimentos reproduzíveis e comparar EKF-SLAM,
RBPF-SLAM e GraphSLAM sob condições sensoriais nominais e adversas.

## 1. Visão geral

- Quatro ambientes virtuais, com características geométricas distintas.
- Robô diferencial com LiDAR, IMU, odometria e referência independente de pose
  (ground truth).
- Três estimadores:
  - **EKF-SLAM** (`ekf`): filtro de Kalman estendido com landmarks, incluindo
    predição de pose antes da primeira observação e detector geométrico revisado.
  - **RBPF-SLAM** (`rbpf`): filtro de partículas Rao-Blackwellized.
  - **GraphSLAM** (`graph`): estimação por otimização de grafos.
- Navegação por rota fixa ou exploração autônoma por fronteiras.
- Relé sensorial comum: perfil nominal ou adverso, com sementes registradas.
- Aquisição sequencial em rosbag2/MCAP, auditoria de integridade, retomada e
  análise offline com relatórios HTML, CSV e gráficos.

## 2. Estrutura do repositório

```text
tcc_slam_ws/
├── src/
│   ├── mrpt_ekf_slam_2d/       # EKF-SLAM
│   ├── mrpt_rbpf_slam/         # RBPF-SLAM
│   ├── mrpt_graphslam_2d/      # GraphSLAM
│   ├── tcc_slam_description/  # Modelo do robô, mundos e visualização
│   ├── tcc_slam_bringup/      # Launches e configurações MRPT/Nav2
│   ├── tcc_slam_exploration/  # Fronteiras e rotas fixas
│   ├── tcc_slam_ground_truth/ # Pose de referência
│   ├── tcc_slam_uncertainty/  # Relé e perturbações sensoriais
│   └── tcc_slam_analysis/     # Métricas e avaliação geométrica
├── executar_bateria_oficial.py
├── protocolo_oficial.py
├── matriz_tcc.py
├── monitor_ensaio_oficial.py
├── auditar_aquisicao_oficial.py
├── analisar_bateria_oficial.py
├── comparar_bateria_oficial.py
├── validar_incertezas.py
├── validacao_automatica/
├── tests/
├── docs/
└── baterias_tcc/              # Gerado durante a execução
```

## 3. Requisitos e instalação

Ambiente de referência: Ubuntu 26.04, ROS 2 Lyrical, Gazebo Sim com
`ros_gz`, Nav2, RViz2, rosbag2 com armazenamento MCAP, MRPT e interfaces
ROS correspondentes. As análises utilizam Python 3, NumPy, SciPy, pandas,
Matplotlib e PyYAML. Utilize a instalação da distribuição ROS compatível
com o sistema; mantenha suas versões durante a coleta.

Para uma instalação nova:

```bash
git clone https://github.com/ErickCesarA/tcc_slam_ws.git
cd tcc_slam_ws
source /opt/ros/lyrical/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

Se o workspace já existe, não clone nem extraia outra cópia dentro dele.
Atualize o repositório existente. Compile em um terminal limpo:

```bash
cd ~/tcc_slam_ws
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 -m unittest discover -s tests -v
```

`--base-paths src` restringe a descoberta aos pacotes do projeto. Resolva
dependências e erros de compilação antes de iniciar experimentos.

## 4. Simulação e navegação manual

Somente simulação (sem iniciar SLAM e Nav2):

```bash
ros2 launch tcc_slam_bringup simulation.launch.py map:=1
```

Simulação, SLAM e navegação (inicializa a simulação internamente):

```bash
ros2 launch tcc_slam_bringup navigation.launch.py \
    map:=2 slam_method:=ekf incertezas:=nao
```

Para o perfil adverso, escolha uma semente explícita:

```bash
ros2 launch tcc_slam_bringup navigation.launch.py \
    map:=2 slam_method:=rbpf incertezas:=sim uncertainty_seed:=1000
```

Mapas disponíveis: `1`, `2`, `3`, `4`. Métodos: `ekf`, `rbpf`,
`graph`. Encerre cada launch antes de iniciar outro; não execute
`simulation.launch.py` em paralelo com `navigation.launch.py`.

Para um ensaio manual de exploração (com o launch nominal correspondente
já ativo, em outro terminal com o mesmo ambiente ROS):

```bash
python3 executar_experimento.py 1 --metodo ekf --mapa 2 \
    --movimentacao fronteiras --duracao 180 --incertezas nao
```

O executor manual é destinado a inspeções e experimentos avulsos. Sua
aquisição não substitui a bateria oficial, que controla o bootstrap, a
gravação e a inicialização dos componentes.

## 5. Protocolo experimental automatizado

A bateria oficial percorre a combinação completa:

| Fator | Níveis |
|---|---|
| Método SLAM | EKF, RBPF, GraphSLAM |
| Ambiente | Mapas 1 a 4 |
| Movimentação | Fronteiras, rota fixa |
| Condição sensorial | Nominal, adversa |
| Repetições por condição | N, inteiro positivo (padrão: 3) |

Há **48 condições** e **48 × N experimentos**. Exemplos:

| Repetições | Nominais | Adversos | Total |
|---:|---:|---:|---:|
| 3 | 72 | 72 | 144 |
| 4 | 96 | 96 | 192 |
| 5 | 120 | 120 | 240 |

Os seis ensaios de cada bloco (mapa, movimentação, repetição) compartilham
a semente experimental. A ordem é aleatorizada de forma reprodutível.
As sementes das repetições existentes não mudam com N. A exploração é
limitada a 180 s simulados; a rota fixa termina pelo desfecho registrado,
com limites de 60 s simulados por objetivo e 300 s para a rota. Cada
ensaio começa em uma simulação isolada. A análise de desempenho é realizada
depois da coleta, não em paralelo com ela.

### 5.1 Planejar a bateria

```bash
python3 executar_bateria_oficial.py --modo oficial --repeticoes 5 --planejar
```

Imprime o plano completo em JSON, sem iniciar ROS ou criar uma bateria.
A numeração é única dentro de cada bateria: N=3 preserva 1–72 e 101–172;
N=4 usa 1–96 e 101–196; N=5 usa 1–120 e 201–320. A faixa adversa começa
após o primeiro múltiplo de 100 que comporta todos os IDs nominais.
O campo `id_nominal` identifica o par correto, sem presumir deslocamento de 100.
N, IDs e ordem ficam congelados ao criar a bateria.

### 5.2 Validar o piloto

Antes do ensaio oficial, compile, confira os testes offline e consolide a
versão do código em um commit limpo. Não mantenha outros simuladores em execução.

```bash
python3 executar_bateria_oficial.py --modo piloto --bateria piloto_release
python3 analisar_bateria_oficial.py --bateria piloto_release
python3 comparar_bateria_oficial.py --bateria piloto_release
```

O piloto executa sempre 12 ensaios: fronteiras no mapa 1 (45 s simulados) e
rota fixa no mapa 2, com os três métodos e dois perfis. Não é uma amostra
oficial de desempenho. Inspecione a integridade das 12 aquisições, a validação
sensorial, os resultados e os relatórios; a meta de prontidão são 12 ensaios
concluídos e com métricas completas. `--piloto-local` permite testar código ainda
não consolidado, mas nunca libera a coleta oficial.

### 5.3 Iniciar a bateria oficial

Após a aprovação do piloto, crie uma tag Git única para o commit validado
(exemplo: `tcc-oficial-v3`, se ainda não existir). Preserve a tag; não altere
código, ambiente, perfil, domínio ou modo de visualização entre piloto e oficial.

```bash
git tag -a tcc-oficial-v3 -m "Versao validada do protocolo experimental"
git push origin tcc-oficial-v3

python3 executar_bateria_oficial.py \
    --modo oficial \
    --bateria bags_oficiais \
    --repeticoes 5 \
    --piloto-aprovado piloto_release \
    --tag tcc-oficial-v3
```

Troque `5` pela quantidade desejada antes de iniciar. Se omitido, o valor
padrão é 3. O número de repetições não é uma opção de alteração de uma
bateria já existente. Para outra quantidade, use um novo nome de bateria.

### 5.4 Interrupções, falhas e retomada

- Pressione Ctrl+C para uma interrupção controlada. Para retomar, execute
  exatamente o mesmo comando oficial, incluindo `--repeticoes`.
- Não apague nem renomeie as pastas de uma bateria iniciada.
- Falhas funcionais/operacionais validadas permanecem registradas como
  resultados experimentais; não são repetidas para obter um resultado melhor.
- Reexecuções administrativas por infraestrutura ou interrupção preservam
  ID, semente e evidências. Elas não são novas repetições científicas.
- Falhas de auditoria, divergência de versão, domínio ocupado ou falta de
  espaço podem pausar a bateria. Investigue antes de retomar. A opção
  `--execucoes-extras 1` aumenta o limite de reexecuções administrativas, sem
  reexecutar falhas do método ou inconclusivos.

A execução padrão é headless. Se optar por `--gui`, use-a também no
piloto e em toda a bateria oficial. Confirme o espaço livre antes da
coleta (a reserva mínima padrão de 8 GiB não representa o tamanho total
necessário).

## 6. Análise dos resultados

Depois de terminar a coleta:

```bash
python3 analisar_bateria_oficial.py --bateria bags_oficiais
python3 comparar_bateria_oficial.py --bateria bags_oficiais
```

Os scripts leem a matriz congelada e detectam automaticamente N. Incluem
todos os IDs planejados, inclusive falhas e dados ausentes. São calculadas,
quando os controles de qualidade correspondentes permitem:

- ATE e RPE translacional/angular, com referência de pose independente e
  comparação com odometria pareada;
- IoU, precisão, recall, F1, cobertura e erros geométricos do mapa;
- Duração e distância real percorrida, objetivos/waypoints, resultados de
  navegação e taxas de conclusão;
- Validação independente dos dados brutos e perturbados;
- CPU/RSS amostradas e fator de tempo real da simulação (não custo isolado
  do algoritmo).

As comparações apresentam médias, dispersão amostral quando há pelo menos
duas repetições válidas, pares entre métodos, nominal/adverso e
movimentações. Falhas integram as contagens de conclusão; dados ausentes
não são substituídos por zero. Não elimine ensaios por erro elevado.

## 7. Organização dos dados

```text
baterias_tcc/<nome>/
├── bateria.json
├── plano.json
├── resumo.json
├── resumo.csv
├── bags/
│   └── exp_1_mtd_graph_time_180_map_1_perfil_nominal/
│       ├── repeticao_01_exp_1/
│       ├── repeticao_02_exp_2/
│       └── .../
├── execucoes/                  # Registros administrativos e evidências
└── analises/
    └── analise_<data_hora>/
        ├── resumo_analise.csv
        ├── experimentos/
        └── comparacoes/
            ├── relatorio_comparativo.html
            ├── todos_experimentos.csv
            ├── metodos_repeticoes_comuns.csv
            ├── sucessos_falhas.csv
            └── ...             # Pares, gráficos, manifests
```

O nome do grupo identifica método, tempo, mapa e perfil. As N repetições
ficam agrupadas na mesma pasta. Cada aquisição validada tem seu manifesto,
dados MCAP, informações de auditoria e logs. Preserve os dados brutos e
os hashes em backup; dados grandes devem ser versionados ou arquivados
separadamente do código (considere Git LFS quando apropriado). Não execute
a análise simultaneamente à coleta. Se publicar novas bags no Git,
faça-o após concluir a bateria para não alterar a versão experimental.

Os 144 experimentos preliminares e os pilotos são parte do histórico de
desenvolvimento e diagnóstico, não devem ser misturados à coleta oficial.
Os scripts históricos de matriz fixa continuam disponíveis para leitura
e manutenção dos resultados anteriores.

## 8. Documentação complementar

- [Implementação SLAM e sensores](docs/IMPLEMENTACAO_SLAM_E_SENSORES.md)
- [Protocolo experimental, classificação e retomada](docs/PROTOCOLO_BATERIA_EXPERIMENTAL.md)
- [Análise e comparação das baterias](docs/ANALISE_BATERIA_OFICIAL.md)
- [Validação de navegação e sensores](docs/VALIDACAO_NAVEGACAO_E_SENSORES.md)
- [Correção da predição inicial do EKF](docs/CORRECAO_PREDICAO_EKF.md)
- [Correção do detector de landmarks](docs/CORRECAO_DETECTOR_LANDMARKS.md)
- [Manutenção e compatibilidade histórica](docs/MANUTENCAO.md)

Os testes offline verificam as regras de planejamento, agrupamento,
pareamento, classificação e integridade com dados sintéticos.
A validação operacional exige o piloto no ambiente ROS/Gazebo de coleta.
Os componentes de terceiros mantêm suas respectivas licenças; consulte
`third_party/` e os arquivos dos próprios pacotes.
