# TCC SLAM — Robô diferencial e comparação de métodos SLAM

Projeto acadêmico de Engenharia Mecânica desenvolvido no IFPB. O workspace integra ROS 2 Lyrical, Gazebo Sim, MRPT, Nav2 e RViz2 para simular um robô diferencial, executar missões autônomas e comparar GraphSLAM, RBPF-SLAM e EKF-SLAM em quatro ambientes virtuais, com sensores nominais e com incertezas sintéticas.

A aquisição utiliza rosbag2 (MCAP), relógio simulado, eventos de navegação e odometria de referência do Gazebo. Os relatórios de análise incluem métricas de trajetória, mapa, cobertura, fidelidade geométrica e desempenho operacional. A referência do simulador é usada para avaliação, não para corrigir a estimativa SLAM na bateria principal.

## 1. Estrutura

```text
tcc_slam_ws/
├── src/
│   ├── tcc_slam_description/   # Xacro/URDF e quatro mundos SDF
│   ├── tcc_slam_bringup/       # Launches, bridges, Nav2, MRPT e prontidão
│   ├── tcc_slam_exploration/   # Fronteiras, rotas fixas e waypoints JSON
│   ├── tcc_slam_ground_truth/  # Odometria de referência em C++
│   ├── tcc_slam_uncertainty/   # Modelos e perfil de perturbação sensorial
│   ├── tcc_slam_analysis/      # Métricas, geometria e relatórios
│   ├── mrpt_graphslam_2d/      # GraphSLAM adaptado
│   ├── mrpt_rbpf_slam/         # RBPF-SLAM adaptado
│   └── mrpt_ekf_slam_2d/       # EKF-SLAM adaptado
├── validacao_automatica/       # Controles científicos independentes A/B/C/D
├── tests/                     # Testes offline reproduzíveis
├── docs/                      # Rastreabilidade e histórico da limpeza
├── third_party/               # Licença dos componentes MRPT
├── executar_experimento.py
├── executar_bateria_tcc.py
├── analisar_experimento.sh
├── analisar_bateria.py
├── comparar_experimento.py
├── comparar_bateria_72.py
├── comparar_bateria_172.py
├── comparar_incertezas.py
├── validar_incertezas.py
├── coletar_diagramas_tcc.py
├── exportar_pdf.py
└── README.md
```

As rotinas auxiliares `experimento_paths.py`, `matriz_tcc.py`, `auditoria_bags_tcc.py`, `comparador_tcc.py`, `consistencia_repeticoes.py` e `worker_experimento_terminal.py` permanecem na raiz para preservar os imports e pontos de entrada existentes. Os dados de experimentos (`bags/`, `results/`), logs, capturas e arquivos gerados pelo Colcon são criados durante o uso e não devem ser enviados ao GitHub. **Não apague suas cópias locais de dados científicos.**

## 2. Ambiente e instalação

Ambiente-alvo: Ubuntu 26.04, ROS 2 Lyrical, Gazebo Sim com `ros_gz_sim` e `ros_gz_bridge`, Nav2, RViz2, MRPT 3.x da mesma instalação ROS (a versão registrada no desenvolvimento foi 3.3.1), compilador C++, Eigen3, Python 3 e Colcon. A bateria usa uma sessão gráfica e um dos terminais GNOME Terminal, Xfce Terminal, Konsole ou Xterm.

Após instalar o ROS 2 Lyrical e configurar o repositório APT da distribuição, entre na raiz do workspace (o nome da pasta pode ser diferente de `tcc_slam_ws`):

```bash
cd ~/tcc_slam_ws
source /opt/ros/lyrical/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-rosdep \
  python3-numpy python3-pandas python3-matplotlib python3-yaml \
  libeigen3-dev graphviz python3-weasyprint
```

`graphviz` é necessário para a captura de diagramas; `python3-weasyprint` é opcional para exportação PDF. Se o `rosdep` ainda não estiver inicializado, execute `sudo rosdep init` uma única vez. Depois:

```bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro lyrical -y
```

Verifique também as dependências de runtime e bibliotecas MRPT da distribuição. Os seguintes pacotes são necessários para o fluxo principal; instale os que estiverem ausentes:

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-navigation2 \
  ros-lyrical-nav2-bringup ros-lyrical-rosbag2-storage-mcap \
  ros-lyrical-rviz2 ros-lyrical-xacro ros-lyrical-tf2-tools \
  ros-lyrical-mrpt-slam ros-lyrical-mrpt-graphslam \
  ros-lyrical-mrpt-msgs ros-lyrical-mrpt-msgs-bridge \
  ros-lyrical-mrpt-libros-bridge
```

Os nomes de pacotes acima correspondem às dependências esperadas; a disponibilidade dos repositórios da distribuição deve ser confirmada no ambiente local. Se `rosdep` indicar dependências não resolvidas, examine o erro antes de compilar. Não misture bibliotecas MRPT do sistema/PPA com as do ROS: o GraphSLAM depende da consistência de versões e ABI. Os três wrappers MRPT em `src/` são adaptações locais, não substitua por versões genéricas.

### Compilação

```bash
colcon build --symlink-install --parallel-workers 1 --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
ros2 pkg list | grep -E 'tcc_slam|mrpt_.*slam'
```

Abra cada terminal ROS com `source /opt/ros/lyrical/setup.bash` e `source /caminho/do/workspace/install/setup.bash`. Recompile após alterar código C++, configurações instaladas ou pacotes Python. Se necessário, compile um pacote isolado com `colcon build --symlink-install --packages-select NOME_DO_PACOTE`.

## 3. Simulação e navegação

Execute na raiz do projeto, com o ambiente ROS carregado.

### Simulação sem SLAM/Nav2

```bash
ros2 launch tcc_slam_bringup simulation.launch.py map:=1
```

Inicia Gazebo, RViz2, robô, bridges e sensores. Os mapas disponíveis são `1`, `2`, `3` e `4`. O argumento `incertezas:=sim` habilita a perturbação sensorial; `uncertainty_seed:=1001` define sua semente.

### Navegação com SLAM

```bash
ros2 launch tcc_slam_bringup navigation.launch.py map:=2 slam_method:=graph
```

| `slam_method` | Implementação |
|---|---|
| `graph` | GraphSLAM MRPT |
| `rbpf` | RBPF-SLAM MRPT |
| `ekf` | EKF-SLAM MRPT, com detecção de landmarks e construção da grade auxiliar |

O launch de navegação já inclui a simulação: **não execute os dois launches simultaneamente**. Aguarde a prontidão do SLAM e dos nós lifecycle do Nav2. Para verificar:

```bash
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
ros2 lifecycle get /bt_navigator
ros2 topic list
```

Exemplo de navegação adversa:

```bash
ros2 launch tcc_slam_bringup navigation.launch.py \
  map:=2 slam_method:=rbpf incertezas:=sim uncertainty_seed:=1001
```

Para testar movimentação sem gravar um experimento científico, com a navegação já ativa, execute apenas um dos comandos:

```bash
ros2 run tcc_slam_exploration frontier_explorer --ros-args -p use_sim_time:=true
ros2 run tcc_slam_exploration fixed_route --ros-args -p use_sim_time:=true -p map_id:=2
```

Não inicie esses nós manualmente ao usar `executar_experimento.py`: o executor controla a movimentação, os eventos e a gravação.

## 4. Executar experimentos

### Experimento individual

No primeiro terminal, inicie `navigation.launch.py`. Em outro terminal, já com ROS e workspace carregados, use:

```bash
# Fronteiras: janela de 180 segundos simulados
python3 executar_experimento.py 300 --metodo graph --mapa 2 \
  --movimentacao fronteiras --duracao 180

# Em uma nova sessão de navegação correspondente, rota fixa
python3 executar_experimento.py 301 --metodo graph --mapa 2 \
  --movimentacao rota_fixa
```

Cada execução requer uma sessão limpa; encerre o launch anterior antes de iniciar o próximo experimento. O método, mapa e perfil informados ao executor devem corresponder ao launch. Para uma aquisição adversa, inicie o launch com o mesmo mapa, método e semente, e depois:

```bash
python3 executar_experimento.py 302 --metodo rbpf --mapa 2 \
  --movimentacao fronteiras --duracao 180 --incertezas sim \
  --seed-incertezas 1001
```

`--experimento-nominal ID` permite registrar uma referência nominal real quando aplicável. Para fronteiras, informe explicitamente a duração; o default do executor individual é 600 s. Para rota fixa, a duração é determinada pelos eventos terminais, não por `--duracao`. O executor cria manifesto, journal de eventos, rosbag e chama a análise; no perfil adverso, também chama a validação sensorial. IDs existentes são protegidos contra sobrescrita.

### Bateria automatizada

Encerre launches e gravadores manuais. O supervisor abre uma janela por teste, executa navegação, aguarda prontidão, executa o experimento e encerra os processos daquele teste.

```bash
# Planejar primeiro (sem abrir Gazebo)
python3 executar_bateria_tcc.py --inicio 300 --metodos graph rbpf \
  --mapas 1 2 --movimentacao ambas --repeticoes 2 --duracao 180 \
  --sem-comparacoes --simular

# Execute o mesmo comando sem --simular quando o plano estiver correto.
```

| Opção | Função |
|---|---|
| `--inicio` | Primeiro ID; use IDs livres, em ordem crescente |
| `--metodos graph rbpf ekf` / `--mapas 1 2 3 4` | Métodos e ambientes |
| `--movimentacao ambas` | `fronteiras`, `rota_fixa` ou `ambas` |
| `--repeticoes 3` | Repetições por combinação; existem opções separadas `--repeticoes-fronteiras` e `--repeticoes-rota-fixa` |
| `--duracao 180` | Duração simulada das fronteiras |
| `--incertezas sim --seed-base 1000` | Perfil adverso e base de sementes determinísticas |
| `--excluir-ekf-rota-fixa-mapas 2 3 4` | Exclusão explícita (não use para a matriz final completa) |
| `--retomar` | Verifica IDs já adquiridos; não sobrescreve resultados incompletos |
| `--tentativas-inicializacao 2` / `--pausa 12` | Tentativas antes da primeira meta e pausa real entre testes |
| `--timeout-prontidao 240` / `--timeout-fronteiras 3600` / `--timeout-rota 7200` | Limites reais de supervisão |
| `--terminal auto` / `--ros-domain-id 76` | Terminal gráfico e domínio ROS (76 é default adverso) |
| `--sem-verificar-janelas` | Dispensa checagem das janelas, mantém verificação lifecycle |
| `--sem-comparacoes` | Não chama o comparador individual legado ao fim da bateria |
| `--somente-comparar` / `--comparar-metodos` | Fluxo de comparação individual nominal, adequado a aquisições completas |
| `--simular` | Apenas imprime o plano |

A bateria nominal interrompe ao encontrar aquisição inválida; no perfil adverso pode prosseguir após uma falha de aquisição se a limpeza dos processos foi confirmada. Falhas funcionais com intervalo verificável são preservadas, não repetidas seletivamente. Use os comparadores da matriz final para interpretar falhas e dados ausentes; não dependa da comparação automática antiga. Logs e resumos ficam em `logs/baterias_terminais/`.

### Matriz experimental definitiva (144 IDs)

São 3 métodos × 4 mapas × 2 movimentações × 3 repetições × 2 perfis. Em cada perfil são 72 experimentos:

| Faixa nominal | Faixa adversa | Movimento | Método |
|---|---|---|---|
| 1–12 | 101–112 | Fronteiras | GraphSLAM |
| 13–24 | 113–124 | Fronteiras | RBPF-SLAM |
| 25–36 | 125–136 | Fronteiras | EKF-SLAM |
| 37–48 | 137–148 | Rota fixa | GraphSLAM |
| 49–60 | 149–160 | Rota fixa | RBPF-SLAM |
| 61–72 | 161–172 | Rota fixa | EKF-SLAM |

Cada faixa tem três repetições por mapa (1, 2, 3, 4). IDs 73–100 não fazem parte da matriz. Para reproduzir o **planejamento** completo em um workspace sem esses IDs:

```bash
python3 executar_bateria_tcc.py --inicio 1 --metodos graph rbpf ekf \
  --mapas 1 2 3 4 --movimentacao ambas --repeticoes 3 --duracao 180 \
  --incertezas nao --sem-comparacoes --simular
python3 executar_bateria_tcc.py --inicio 101 --metodos graph rbpf ekf \
  --mapas 1 2 3 4 --movimentacao ambas --repeticoes 3 --duracao 180 \
  --incertezas sim --seed-base 1000 --sem-comparacoes --simular
```

Remover `--simular` inicia aquisições novas. Nunca execute por cima das aquisições originais. O plano atribui IDs sequencialmente: alterar a ordem de métodos/mapas ou excluir combinações pode deslocar IDs, portanto não use seleções reduzidas para recriar a numeração oficial automaticamente. A associação histórica de IDs é documentada em `docs/correspondencia_manifestos.csv`, incluindo os casos renomeados; a semente efetiva registrada deve ser preservada, não substituída pela planejada. Para novos experimentos, registre a versão Git e configurações efetivamente instaladas.

## 5. Análise dos dados

### Análise individual

```bash
./analisar_experimento.sh 300
```

Localiza a bag pelo ID, lê o manifesto, usa o intervalo oficial e executa `ros2 run tcc_slam_analysis analisar_experimento` com o método e movimentação registrados. Não inventa a duração nem o método. O shell carrega ROS e o workspace automaticamente. A análise individual escreve no diretório de resultados; arquive resultados antigos antes de reprocessar. Para a matriz definitiva, prefira a análise em bateria, que preserva backups e recibos de auditoria.

```bash
# Validação independente dos sensores registrados no perfil adverso
python3 validar_incertezas.py 101
```

Validação compara mensagens brutas e perturbadas por timestamp, verifica semente/perfil e integridade preliminar. Requer ROS e leitor de bags, mas não Gazebo ativo. `ok` não certifica desempenho SLAM.

### Auditoria e análise em lote

```bash
python3 analisar_bateria.py --todos --simular
python3 analisar_bateria.py --todos --somente-auditoria
python3 analisar_bateria.py --intervalos 1-24 101-124
python3 analisar_bateria.py --todos
# Reprocessar todos os resultados, mesmo válidos (opcional)
python3 analisar_bateria.py --todos --forcar
```

Sem argumentos, seleciona os 144 IDs. `--intervalos` aceita também IDs isolados; `--timeout 1800` limita cada subprocesso em segundos reais. O modo de auditoria não decodifica MCAP. O modo real lê as bags e revalida sensores adversos; não reexecuta a simulação. Dados originais, manifestos e journals não são modificados. Resultados válidos são preservados por padrão; saídas anteriores de reanálise ficam em `backup_resultados/` na pasta de auditoria.

Saídas em `results/auditorias_analise/<data>/`: `auditoria_analise.csv`, `reexecutar_manualmente.csv`/`.txt`, `revisar_processamento.csv`, `pendentes_analise.csv` (na auditoria), `resumo.json`, logs e resultados parciais quando aplicável. Uma pendência de análise não significa que a simulação deve ser repetida. Preserve tentativas anteriores e registre o motivo de qualquer nova aquisição.

## 6. Comparação e relatórios

### Comparação avulsa

```bash
python3 comparar_experimento.py 1 2 3
python3 comparar_experimento.py --grupo-a 1 2 3 --grupo-b 13 14 15
```

Para aquisições compatíveis e completas, gera CSV, gráficos, consistência de repetições e relatório HTML em `results/comparacoes/`. `--saida NOME` define um nome de pasta. Cada grupo deve conter pelo menos duas repetições. A exportação automática de PDF é opcional. Para dados adversos ou rotas interrompidas da matriz, use os comparadores abaixo.

### Comparadores definitivos

```bash
python3 comparar_bateria_72.py --simular
python3 comparar_bateria_172.py --simular
python3 comparar_incertezas.py --simular

python3 comparar_bateria_72.py
python3 comparar_bateria_172.py
python3 comparar_incertezas.py
```

| Script | Escopo | Comparações | Saída |
|---|---|---:|---|
| `comparar_bateria_72.py` | Nominais 1–72 | 44 | `results/comparacoes_1_72/` |
| `comparar_bateria_172.py` | Adversos 101–172 | 44 | `results/comparacoes_101_172/` |
| `comparar_incertezas.py` | Nominal × adverso | 24 | `results/comparacoes_incertezas/` |

Por perfil: 24 comparações de repetibilidade, 8 entre métodos, 12 entre movimentações. Ao todo são 112 comparações planejadas. Cada execução cria subpasta com `index.html`, CSVs consolidados, auditorias, gráficos e relatórios individuais. `--sem-graficos` permite gerar HTML e CSV sem Matplotlib. Não requerem Gazebo nem ROS ativo, mas precisam dos resultados e metadados correspondentes.

Valores ausentes não são zeros; rotas interrompidas com aquisição válida são distinguidas de dados inválidos. O tempo de conclusão de rotas completas é separado do tempo até falha. Diferenças de grupos são B−A, relativas ao módulo de A quando diferente de zero; para frações e percentuais aplicáveis, há diferenças em pontos percentuais. Em incertezas, A é nominal e B adverso. Não se presume pareamento probabilístico nem causalidade se configurações históricas divergem. Consulte as auditorias e a documentação de rastreabilidade antes de concluir.

### PDF

```bash
python3 exportar_pdf.py results/exp_1_mtd_graph_time_180_map_1/relatorio.html
python3 exportar_pdf.py --todos results
```

Requer WeasyPrint. `--todos` busca `relatorio.html` e `relatorio_comparativo.html`; `--forcar` atualiza PDFs já existentes. Para converter um `index.html` consolidado, informe seu caminho explicitamente. HTML e imagens originais são preservados.

## 7. Validação complementar e diagramas

### Controles A/B/C/D

Esta bateria independente foi preservada porque é uma ferramenta de validação científica, não um log de debug. Não misture suas saídas com a amostra oficial. Os controles A/B/C isolam componentes de navegação, mapa e localização; D reproduz bags compatíveis Graph/RBPF para avaliação EKF offline. Alguns controles usam mapa/pose de referência; não são resultados do SLAM autônomo principal.

```bash
bash validacao_automatica/executar_validacao.sh --simular
bash validacao_automatica/executar_validacao.sh --mapas 2 --testes A B C D
bash validacao_automatica/executar_validacao.sh --mapas 2 3 4 --testes D --repeticoes 3
```

Requer workspace compilado mesmo no modo `--simular`. Por padrão A/B/C/D, mapas 2–4, uma repetição. `--taxa 0.5` é a taxa de reprodução D. `VALIDACAO_ROS_DOMAIN_ID=74` é o domínio padrão; encerre outros launches e gravadores antes. Saídas isoladas em `resultados_validacao/`; veja [documentação específica](validacao_automatica/LEIA-ME.txt).

### Diagramas ROS 2 / TF para documentação

```bash
python3 coletar_diagramas_tcc.py --simular
python3 coletar_diagramas_tcc.py --mapa 2 --cenarios graph_fronteiras_nominal ekf_rota_fixa_adverso
```

A ferramenta coleta 12 cenários por padrão (método × movimentação × perfil). `--movimentar` permite missão curta, sem gravação experimental; `--seed`, `--dominio`, `--timeout`, `--estabilizar` e `--no-tf-nativo` ajustam a captura. Requer Graphviz e, para TF nativo, `tf2_tools`. Cria DOT, diagramas renderizados e metadados em `diagramas_tcc/`, além de um arquivo `.tar.gz`. Não execute junto da bateria principal.

## 8. Arquivos científicos e configuração

| Caminho | Conteúdo |
|---|---|
| `bags/exp_<ID>_mtd_<metodo>_time_<tempo>_map_<mapa>/` | `manifest.json`, eventos e `dados/ground_truth/metadata.yaml` + MCAP |
| `results/exp_.../` | CSV de métricas/trajetória, gráficos, HTML, avaliação geométrica e, para perfil adverso, validação sensorial |
| `src/tcc_slam_description/worlds/` | Mundos SDF |
| `src/tcc_slam_exploration/routes/` | Waypoints, referenciais e configuração de rota |
| `src/tcc_slam_bringup/config/` | Nav2 e parâmetros MRPT (GraphSLAM usa também o INI do pacote MRPT) |
| `src/tcc_slam_uncertainty/config/adverso.json` | Perfil sintético de incerteza |
| `docs/correspondencia_manifestos.csv` | Rastreabilidade histórica de IDs e hashes; não é uma medição independente |

Rotas fixas usam `time_auto`. Nomes antigos `experimento_017` e IDs preenchidos com zeros são reconhecidos. O identificador `toolbox` permanece apenas na leitura de arquivos legados; não há launch ativo para SLAM Toolbox. Não altere configurações físicas, sensores, Nav2, mapas ou rotas durante uma série de comparações sem registrar a versão e iniciar uma série separada.

## 9. Testes e desenvolvimento

```bash
python3 -m unittest discover -s tests -v
python3 -m compileall -q .
bash -n analisar_experimento.sh
bash -n validacao_automatica/executar_validacao.sh
```

Os testes offline cobrem matriz, auditoria, comparações HTML/CSV com fixtures sintéticas, modelos sensoriais, eventos e tratamento de falhas. Eles não substituem a compilação MRPT/ROS nem um ensaio integrado. Para smoke test local, compile o projeto e execute um ID livre em cada método e perfil, verificando bag, manifesto, journal, métricas e validação. Depois teste uma bateria curta; só então faça aquisições extensas. Consulte [registro de manutenção](docs/MANUTENCAO.md).

## 10. GitHub e preservação de dados

Publique somente a árvore de código, testes, configurações e documentação. O `.gitignore` exclui arquivos gerados; não remove do histórico arquivos previamente versionados. Se já existir `.git/`, preserve-o localmente e revise as alterações antes de commitar. Nunca descompacte a versão limpa por cima do único exemplar do workspace original: use outra pasta e mantenha os dados e histórico antigos.

Para um **novo repositório** vazio, entre na pasta descompactada e execute:

```bash
git init -b main
git add .
git status --short
git diff --cached --stat
git commit -m "Organiza versão final do projeto TCC SLAM"
git remote add origin URL_DO_SEU_REPOSITORIO
git push -u origin main
```

Revise os arquivos antes do commit. Para atualizar um repositório já existente, trabalhe em uma cópia/clone com histórico e importe as mudanças revisadas, sem apagar bags/results ou forçar push. Arquive MCAP, relatórios, logs científicos e capturas separadamente; não dependa do GitHub como único backup.

## 11. Licenças e créditos

As adaptações MRPT preservam a licença BSD de terceiros em `third_party/MRPT_ROS_LICENSE.txt`, avisos dos arquivos e autoria dos pacotes. Os pacotes próprios já declaravam Apache-2.0 em seus metadados (os dois placeholders inconsistentes foram alinhados ao `setup.py`). Consulte `third_party/APACHE-2.0.txt` e confirme com o autor a licença dos scripts de raiz e eventuais obrigações adicionais antes de tornar o repositório público. Nenhuma licença geral nova foi atribuída ao repositório inteiro nesta limpeza.
