# Análise das baterias experimentais

O mesmo processamento offline atende à bateria piloto de 12 ensaios e à
oficial de 48 × N ensaios. O número de repetições é lido de `bateria.json` e conferido com o plano congelado; não é necessário repeti-lo no comando de análise. Os scripts abrem somente as gravações aceitas, sem iniciar
Gazebo, Nav2, SLAM ou alterar os arquivos de aquisição.

## Executar

Na raiz **do workspace existente**, com ROS 2 Lyrical e as interfaces
instaladas (as mesmas usadas para gravar):

    source /opt/ros/lyrical/setup.bash
    source install/setup.bash
    python3 analisar_bateria_oficial.py --bateria bags_validacao
    python3 comparar_bateria_oficial.py --bateria bags_validacao

O nome `bags_validacao` corresponde a `baterias_tcc/bags_validacao`, e não à pasta de bags
legadas na raiz. Na bateria oficial, substitua apenas o nome da bateria.
Não é necessário recompilar: o executor usa o código Python de `src` e
as interfaces ROS instaladas. O código de saída 2 da análise significa que
há ensaios que merecem revisão, não que o processamento foi interrompido.
Execute a comparação mesmo nesse caso.

Cada execução cria `baterias_tcc/<nome>/analises/analise_<UTC>/`.
Para repetir a comparação de uma análise específica, informe
`--id-analise <nome-da-pasta>`. Os resultados originais permanecem no
diretório original. `ultima_analise.json` aponta para a última passagem
completa. Não execute a análise simultaneamente à aquisição oficial.

## O que se verifica

- Plano congelado e fingerprint de aquisição; manifesto individual,
  SHA-256 do MCAP, metadata e journal de eventos conforme auditoria original.
- Valores raw versus tratados: identidade nominal (com canonicalização do
  LiDAR), limites e estatística das perturbações adversas, IMU, modelo
  incremental da odometria e coerência odom/TF. Avisos estatísticos demandam
  inspeção, não certificam/falsificam automaticamente o funcionamento.
- Janela de movimentação entre EXPLORATION_STARTED/ROUTE_STARTED e o fim
  registrado. A duração parcial de falhas é preservada, nunca completada
  artificialmente. Falha antes do início não produz métricas de movimento.
- Pose publicada pelo próprio estimador: /ekf/pose_at_update,
  /rbpf/pose_at_update e /feedback/robot_position. Grade uniforme de 5 Hz
  relativa ao início; interpolação sem extrapolação e com lacuna máxima de
  0,5 s. Critério preliminar de cobertura: ≥95% da grade, sem lacuna entre
  amostras válidas maior que 0,5 s, inclusive nas extremidades. Trajetórias com distância física menor que 0,10 m são exibidas individualmente, mas não ranqueadas por ATE/RPE para evitar premiar imobilidade. A pose usada
  pelo Nav2, reconstruída de TF, é um diagnóstico complementar (descontado o
  adiantamento de validade de 100 ms nos três wrappers). Não substitui
  seletivamente a pose nativa. O ATE usa alinhamento inicial SE(2), não
  ajuste de toda a trajetória. Odometria pareada e SLAM usam os mesmos
  instantes. RPE em 1, 5 e 10 s. Distância real e métricas de movimento.
- Mapa final sem dados posteriores à janela e SDF verificado pelo hash
  do mundo específico da bateria, com rasterização comum de 5 cm; IoU,
  precisão, recall, F1, cobertura, erros geométricos e idade da grade.
  Uma estimativa com erro grande ainda pode ser uma observação confiável.
- Navegação: metas, cancelamentos, objetivos, tempo, waypoints reportados
  e visitas físicas confirmadas por GT, quando aplicável.
- Consumo amostrado da simulação inteira: CPU observada, soma RSS, RTF.
  RSS pode contar páginas compartilhadas mais de uma vez; processos que
  desaparecem entre amostras podem não entrar na soma de CPU. Não são
  medições isoladas de custo computacional do algoritmo.

## Comparações

`comparacoes/relatorio_comparativo.html` é o ponto de entrada. Os CSVs
contêm resultados por ensaio, médias e DP entre repetições, e diferenças
pareadas. A comparação de três métodos usa repetições comuns com valores
válidos da métrica, no mesmo mapa, movimento e condição; mostra também
quantos dados disponíveis cada método tem. Comparação nominal/adverso
pareia método, mapa, movimento e repetição. Comparação de movimento
pareia método, mapa, condição e repetição, mas as sementes e critérios de
fim podem diferir entre movimentos; não representa efeito causal puro.

Falhas funcionais e operacionais validadas entram na taxa de conclusão,
não nas médias dos ensaios concluídos. Métricas parciais estão nos CSVs
individuais; falha de infraestrutura ou de análise não é atribuída ao
método. Métricas indisponíveis aparecem como N/D, nunca zero. Métricas
de cada família podem ser aproveitadas independentemente quando os
respectivos controles passam. Dados de condição sensorial não confirmada
não entram nas comparações de desempenho. Uma repetição não permite
estimar DP amostral; não há inferência estatística no piloto.

O piloto usa um mapa para fronteiras e outro para rota fixa e apenas
uma repetição; serve para verificar o protocolo, não para concluir qual
método é superior na bateria oficial. Confira avisos, gráficos individuais,
falhas, cobertura e a consistência das condições antes de aprová-lo.

## Proveniência e Git

A versão de aquisição original está gravada nos manifests e não é
reescrita. O manifesto de análise registra a versão e hash dos scripts de processamento. Após alterações no código de aquisição ou análise, é obrigatório executar um novo piloto a partir de um commit limpo antes de iniciar a coleta oficial. O supervisor confirma a identidade do commit, ambiente, hashes do plano, das bags, da análise e do relatório comparativo antes de aceitar a tag oficial. Não modifique o código entre piloto e oficial. Nenhum dado precisa ser movido nem se deve editar manualmente o manifest.

Os testes offline verificam as regras de comparação, janela, pareamento
e cobertura. A decodificação de MCAP e os resultados reais exigem o
ambiente ROS e as bags gravadas.
