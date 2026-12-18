# Validacao dos sensores e da navegacao

Atualizacao incremental sobre `bateria_oficial_v2`. Nao altera a matriz,
sementes, mapas, tempos cientificos ou as aquisicoes ja arquivadas.

## Evidencias do piloto bags_validacao

- 12/12 aquisicoes aprovadas, 14 execucoes (duas falhas de infraestrutura),
  oito conclusoes operacionais e quatro falhas operacionais.
- 10 auditorias sensoriais interrompidas por KeyError em topicos de actions
  que nao pertencem a selecao. O leitor agora descarta topicos nao selecionados
  antes da desserializacao, mantendo todas as verificacoes originais.
- Mapa RBPF inicial nominal: 2 celulas de fronteira e 0 grupos >=5 usando
  ocupacao <=25; com <=49, 987 celulas e 35 grupos. Adverso: 5 celulas e
  0 grupos; com <=49, 1482 celulas e 45 grupos. Contagem offline dos mapas
  da primeira atualizacao durante a janela de exploracao.
- A deteccao de fronteira (probabilidade de ocupacao <50%) e separada da
  seguranca do destino (<=25%, raio 0.30 m). Se nao houver destino seguro
  no anel ate 0.85 m, pode-se procurar ate 1.50 m, mantendo o disco livre,
  distancia minima, blacklist e validacao de caminho. A mesma regra vale
  para os tres metodos. O evento FRONTIER_STANDOFF_EXPANDED documenta uso.
  A existencia geometrica de destinos nao garante caminho executavel.
- O quinto waypoint foi declarado atingido em 0.211 s (Graph nominal) e
  0.112 s (RBPF nominal), a mais de 2.9 m do alvo. A pose estimada do
  proprio Nav2 tambem estava longe do objetivo. A rota da 1 s simulado
  para o encerramento da action precedente entre objetivos. A verificacao
  independente de SUCCESS usa somente TF estimada, tolerancia de
  consistencia 0.40 m (0.20 goal checker + 0.15 planner + 0.05 margem) e
  idade absoluta maxima de 1 s do TF. Nao altera a tolerancia de chegada
  fisica de 0.20 m da analise ground truth. NAV2_RESULT_INCONSISTENT impede
  registrar falso sucesso, encerra como inconclusivo (origem nao isolada)
  e preserva os dados. Nao classificar automaticamente como falha SLAM.
  O intervalo de 1 s passa a integrar o tempo simulado da rota, igualmente
  em todos os metodos. A guarda nao demonstra que o defeito interno do
  Nav2 foi eliminado: isso deve ser verificado na simulacao.
- Duas inicializacoes falharam no bond controller_server aos 15 s. A
  tolerancia foi ampliada para 30 s reais, sem retirar watchdogs nem
  desativar o bond. Recuperacao automatica de infraestrutura permanece.
- IMU registrada mas sem consumidor SLAM direto no piloto. Nao foi
  introduzida fusao artificial; verificar/explicitar o escopo da metodologia.

## Sequencia de validacao

1. Extrair somente os arquivos deste patch na raiz do workspace original.
2. Reanalisar a bateria anterior (sem nova aquisicao):
   `python3 analisar_bateria_oficial.py --bateria bags_validacao`
   e `python3 comparar_bateria_oficial.py --bateria bags_validacao`.
   Sao criados novos resultados; bags antigas permanecem intactas.
3. Recompilar e rodar testes offline.
4. Executar `python3 executar_bateria_oficial.py --modo piloto --piloto-local --bateria bags_validacao_nova`.
   Esse modo assina os arquivos rastreados e nao ignorados por SHA-256 sem
   alterar o index Git. A aquisicao pausa se o codigo/ambiente mudar.
   Resultados experimentais ignorados nao mudam a assinatura.
5. Analisar/comparar a nova bateria; revisar falhas de infraestrutura,
   eventos NAV2_RESULT_INCONSISTENT, standoff e objetivos, cobertura da
   grade, sensores e geometria. Falhas genuinas dos metodos nao precisam
   ser eliminadas nem repetidas seletivamente.
6. Somente apos aprovar o comportamento, registrar a versao no Git.
   O piloto local e diagnostico: o gate oficial ainda exige um piloto
   final com commit limpo/tag correspondente; nao desativar esse gate.

Os testes offline nao substituem uma execucao ROS 2 Lyrical/Gazebo.
