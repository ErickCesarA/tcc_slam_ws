# Protocolo da bateria experimental — aquisição automatizada, candidata à validação integrada

Esta atualização é incremental: deve ser aplicada na raiz do repositório Git
existente, sobre a implementação SLAM e dos sensores. Não é um workspace novo. A execução oficial depende
da validação integrada e da revisão dos analisadores antes da bateria oficial.

## Protocolo

- 144 IDs canônicos (1–72 nominais, 101–172 adversos): 3 métodos × 4 mapas ×
  2 movimentações × 2 condições × 3 repetições.
- 24 blocos (mapa, movimentação, repetição); ordem dos blocos e dos seis ensaios
  por bloco aleatorizada com semente fixa 20261218. A ordem não altera IDs.
- A semente experimental é compartilhada entre os três métodos e as duas
  condições no mesmo bloco. Os streams individuais dos sensores são definidos no relé sensorial comum.
  Isso não significa que as mesmas leituras físicas ocorram quando trajetórias
  divergem, nem que os algoritmos sejam determinísticos bit a bit.
- Mesmo simulador, bootstrap, configuração Nav2, parâmetros previamente definidos
  para cada método, perfil sensorial, modo de visualização, registro e critério
  de duração. O gravador é iniciado antes da simulação. A etapa de prontidão
  confirma assinaturas antes do SLAM/bootstrap; o controlador só inicia depois
  de bootstrap e lifecycle Nav2. O executor chama apenas navigation.launch.py do TCC, que inclui simulation.launch.py uma única vez. A configuração Nav2 original inclui navigation_launch.py com autostart=False e cria um lifecycle_manager_navigation próprio com bond_timeout=15 s, gerenciando controller, smoother, planner, route, behaviors, velocity smoother, collision monitor, BT navigator e waypoint follower; docking e following não são gerenciados. O MRPT permanece como fonte de mapa e TF. Após os estados ativos e actions disponíveis, a cadeia cmd_vel_nav → cmd_vel_smoothed → cmd_vel é conferida separadamente. Uma falha explícita de bringup no log é detectada sem aguardar o timeout. Depois da prontidão pré-Nav2, a ausência desse gerenciador é detectada em 45 s reais; a ativação tem limite de 150 s reais, reportando o estado dos servidores. Os tópicos de navegação e os de diagnóstico
  específicos de cada método são registrados conforme disponíveis. Na bateria, o gerenciador recebe STARTUP uma única vez depois da descoberta estável dos serviços de lifecycle; a inicialização manual por navigation.launch.py continua automática por padrão. Antes de liberar o controlador, exige dois mapas de custo recentes de cada servidor; as assinaturas temporárias são removidas em seguida. A janela de fronteiras começa apenas após o próprio explorador confirmar mapa, TF e actions; nenhuma fronteira válida é exigida. O timeout comum de atualização do costmap é 2 s (planner e controller) e a espera por serviços BT é 20 s. Esses valores ainda precisam de validação integrada no ROS 2 Lyrical.
- Fronteiras: janela de 180 s de relógio simulado a partir do evento
  EXPLORATION_STARTED (45 s no piloto). Não depende de achar o primeiro objetivo.
- Rota fixa: início ROUTE_STARTED, fim ROUTE_COMPLETED ou ROUTE_FAILED;
  limite de 60 s simulados por objetivo, 300 s simulados para a rota.
  Registra rotas parciais. Limites reais são apenas guardas de comunicação
  e segurança do executor; não são duração científica.
- Nenhuma análise ATE/RPE, gráfico ou agregação enquanto o simulador está ativo.
  Medição leve de CPU cumulativa e RSS por PID em intervalos de aproximadamente
  1 s real, com relógio simulado associado. CPU/RSS e RTF poderão ser calculados
  na análise dos experimentos; ferramentas de medição e gravação ainda consomem recursos.
- A cada execução, domínio ROS isolado (por padrão 41 e descoberta localhost),
  novo GZ_PARTITION e token exclusivo. Encerramento do controlador/monitor,
  launch e gravador (flush), seguido da limpeza dos processos do token,
  sem pkill global. Não inicie outros nós nesse domínio.
- Auditoria MCAP após cada ensaio: cobertura de sensores desde bootstrap,
  frequências mínimas fixas (LiDAR 8 Hz; IMU 40 Hz; odom, TF e GT 5 Hz
  simulados), lacunas máximas de 1 s, pareamento de timestamps raw/relay e
  odom/TF de 95%, igualdade de pose odom/TF, ausência de reset de clock e TF
  duplicada, presença do status sensorial e TF estática, eventos independentes
  conferidos contra a bag. Critérios de aquisição, não de acurácia SLAM.
  Os limiares devem ser confirmados no piloto; não alterá-los por resultado.
- A classificação exige evidência, não uma suposição sobre o algoritmo.
  A ausência de um mapa/TF do método com bootstrap e infraestrutura saudável,
  ou encerramento comprovado de componente do SLAM com sensores saudáveis,
  pode ser uma falha funcional. Desaparecimento apenas no grafo DDS não comprova crash. Uma rota incompleta ou fronteiras sem objetivo são resultados
  operacionais; não se atribui automaticamente a causa ao SLAM.
- A auditoria não exige mapa para falha funcional. Eventos ou dados insuficientes
  impedem conclusões quantitativas. Não sintetiza dados, não substitui dados
  faltantes por zeros e não repete um resultado por baixa qualidade do método.

## Classificações e retomada

| Classificação | Tratamento |
|---|---|
| concluido | Bag validada se aquisição íntegra; sem repetição |
| falha_funcional | Evidência de falha do método; preserve a bag e não repita se íntegra |
| falha_operacional | Resultado da navegação/rota; preserve a bag e não repita se íntegra |
| infraestrutura | Execução administrativa rejeitada; nova execução com o mesmo ID e seed (até o teto) |
| inconclusivo | Retenha evidências; revisão necessária, não repetir automaticamente (ex. timeout de costmap durante o percurso) |
| erro_auditoria | Falha do auditor; preservar gravação e pausar a bateria para evitar reexecuções desnecessárias |
| interrompido | Nova execução possível; preserve a execução incompleta |

Padrão: no máximo duas execuções por repetição prevista. A bateria segue para os demais IDs
quando esgotado o teto ou após falha inconclusiva. A falta de espaço, domínio
ocupado, alteração de versão, integridade comprometida ou limpeza incompleta
pausa a bateria. Ctrl+C preserva o progresso. Uma interrupção abrupta sem
recibo fica inconclusiva, exigindo investigação. Não se sobrescreve uma bag
aceita. Após investigar um problema de infraestrutura, pode-se retomar com
`--execucoes-extras 1` (novo teto total 3); essa opção não reexecuta falhas
funcionais/operacionais ou resultados inconclusivos. Se houver inconclusivos,
não declare 144 registros oficiais válidos. Uma revisão de causa e resolução
documentada é necessária. Não há garantia de disponibilidade contínua de
simulador, disco, energia e middleware.

## Aplicação e testes

Aplique os arquivos da atualização na raiz de `~/tcc_slam_ws`, mantendo
`.git` e o histórico. Confira `git status --short`, `git diff` e use
`colcon build --base-paths src` para que backups de outros workspaces não
sejam descobertos. Faça commit **somente do código**, depois de revisar.

```bash
cd ~/tcc_slam_ws
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 -m unittest discover -s tests -v
python3 executar_bateria_oficial.py --modo oficial --planejar
python3 executar_bateria_oficial.py --modo piloto --planejar
```

Depois de commit limpo e sem outros launches ativos:

```bash
python3 executar_bateria_oficial.py --modo piloto --bateria bags_validacao
```

O piloto são 12 ensaios (mapa 1, fronteiras; mapa 2, rota fixa; três métodos;
dois perfis), com IDs separados acima de 900. O modo padrão é headless,
para reduzir carga de GUI; se necessário use `--gui` desde o início de
uma nova bateria. Não misture modos entre piloto e oficial. Confirme
compatibilidade EGL/headless na máquina. A reserva de espaço padrão é 8 GiB
(floor; não é estimativa de espaço total). Meça tamanho real das bags piloto
e estime a bateria inteira, incluindo margem e reexecuções. Se necessário,
ajuste a reserva antes de iniciar o piloto; ela fica congelada.

Para retomar execute o mesmo comando (e mesmos argumentos); não apague as
execuções. Não rode os scripts legados `executar_bateria_tcc.py` ou
`analisar_bateria.py` para produzir o resultado oficial.

Diretórios locais, excluídos do Git:

```text
baterias_tcc/<bateria>/
  bateria.json       # ambiente, commit, hashes e configuração congelados
  plano.json          # todos os ensaios e ordem de execução
  resumo.json         # estado/contagem atual
  resumo.csv
  bags/<grupo>/repeticao_01_exp_<id>/  # somente aquisições aprovadas em integridade
    manifest.json
    observacao.json
    bootstrap.json
    auditoria_aquisicao.json
    eventos_monitor.json
    eventos_monitor.jsonl
    recursos.csv
    dados/ground_truth/metadata.yaml + MCAP
    launch.log, monitor.log, gravacao.log, auditoria.log, ros_logs/
  execucoes/<grupo>/repeticao_01_exp_<id>/execucao_001/ # recibos e rejeitadas
```

Em cada grupo (método × mapa × movimentação × condição), as três repetições planejadas têm IDs próprios e ficam juntas; reexecuções administrativas do mesmo ID não são repetições amostrais. Baterias anteriores conservam seus caminhos e manifests, podendo ser lidas em modo legado.

O comprovante de aceite inclui hashes de metadados, arquivos MCAP e
eventos monitorados. O estado do Git precisa ser limpo, a configuração
instalada precisa coincidir com a fonte, e as versões/hashes registrados
precisam ser compatíveis com a bateria. Recompilar ou mudar a máquina
pode alterar os hashes; não misture as baterias.

O executor oferece modo oficial, bloqueado até a aprovação das 12
aquisições piloto com início real de movimentação e fingerprint idêntico,
mais uma análise e comparação verificadas e uma tag Git que aponte para o HEAD. O piloto antigo não autoriza a versão atual, pois houve mudanças na aquisição. Use o novo piloto, analise e compare antes de aprovar:

```bash
# SOMENTE após aprovação da etapa de análise/piloto e autorização para os 144
git tag tcc-oficial-v2
python3 executar_bateria_oficial.py --modo oficial --bateria bags_oficiais \
  --piloto-aprovado bags_validacao --tag tcc-oficial-v2
```

## Limitações e próximos passos

A compilação da implementação SLAM e dos sensores foi confirmada pelos logs do workspace do usuário.
O executor automatizado foi validado por testes offline e inspeção de código; o ambiente
de desenvolvimento aqui não contém ROS 2 Lyrical/Gazebo, logo integração,
QoS/discovery, taxas, estabilidade, tempo e resultados não foram verificados
em simulação. A rotina de aquisição será confirmada com o novo piloto. Utilize somente os novos analisadores e comparadores descritos em ANALISE_BATERIA_OFICIAL.md. O piloto anterior revelou um NameError no auditor, confirmado por inspeção dos MCAPs, e falhas de prontidão Nav2. A versão 2 não deve ser considerada validada em operação até rodar as doze execuções e verificar seus relatórios. O TCC deve distinguir as 144 execuções
preliminares das novas 144 oficiais e não reutilizar os números antigos.
