# Correção e validação geométrica do detector de landmarks do EKF-SLAM

## Problema

A versão anterior ajustava uma reta por PCA e escolhia a máxima distância
ortogonal como índice de divisão. Se a máxima estivesse no primeiro ou
último ponto (caso frequente em cantos em L com lados de comprimentos
distintos), a função retornava uma lista vazia para todo o agrupamento.
Um retorno vazio não representa necessariamente ausência de cantos reais.

Foram observados agrupamentos como 37 pontos em que o máximo resíduo de
0,444 m ocorria no último ponto e 60 pontos com máximo de 0,639 m também
no último ponto, no scan do experimento 964 em 10,0 s simulados.
O teste sintético de cantos assimétricos reproduz essa deficiência.

## Correção

A segmentação continua usando PCA, os mesmos limiares de resíduo,
comprimento mínimo, apoio de pontos, ângulo e tolerâncias de interseção.
Para um agrupamento rejeitado, avalia todas as divisões admissíveis e
escolhe a que minimiza a soma dos resíduos ortogonais quadráticos (SSE)
das duas retas. Por momentos cumulativos, o custo da escolha de uma
divisão é O(n). Os filhos continuam sujeitos à validação original.
A junção dos extremos de uma varredura circular é permitida somente
quando ambos os raios são válidos e geometricamente próximos. A
segmentação é calculada uma vez por callback e reutilizada na detecção
e no diagnóstico.

Nenhum ground truth, mapa prévio, coordenada de waypoint, landmark
artificial ou ajuste específico para um mapa é utilizado na execução.

## Auditoria offline

Foram reprocessadas integralmente as varreduras que possuíam mensagem
de observação correspondente em oito bags EKF de dois pilotos
(`piloto_definitivo` e `piloto_predicao_ekf`; casos 925, 1025, 964 e
1064 de cada piloto). A versão anterior do detector reproduziu as
observações originais sem divergências, com tolerância cartesiana
de 0,0001 m e contagem idêntica.

SHA-256 do detector anterior (confirmado nos manifestos dos dois pilotos):
`7b8e6d14502d5e749064adaa7a975a7d04b5ace4b6447bb4bbcf1b3e10763cfb`.

A associação com a geometria de referência é uma métrica **offline**:
projetar cada observação no mundo usando a pose real interpolada no
timestamp da varredura (LiDAR centrado em x,y no robô) e medir a menor
distância a um vértice dos obstáculos retangulares do SDF ou à
interseção interna das paredes. O limite de 0,20 m é o mesmo para
ambos os detectores e ambos os perfis. Essa proximidade não prova
visibilidade física, identidade correta no mapa SLAM, nem independência
estatística das amostras. Não é uma avaliação de trajetória fechada.

| Perfil | Varreduras | Com canto compatível, anterior / corrigido | Observações compatíveis / totais, anterior | Observações compatíveis / totais, corrigido |
|---|---:|---:|---:|---:|
| Nominal | 4672 | 338 / 4672 | 340 / 340 | 14123 / 14124 |
| Adverso | 4544 | 1382 / 4347 | 1585 / 2180 | 9219 / 9992 |
| Total | 9216 | 1720 / 9019 | 1925 / 2520 | 23342 / 24116 |

Os dados detalhados estão em `AUDITORIA_DETECTOR_EKF.csv`.
A ferramenta `validacao_automatica/auditar_detector_landmarks.py`
reproduz a auditoria a partir dos ZIPs de pilotos (MCAP não comprimido
e CDR little-endian do TCC) e da revisão anterior do detector. A
auditoria é explicitamente limitada aos mapas piloto 1 e 2.

Exemplo (a partir do workspace, com as duas bags ZIP disponíveis):

```bash
python3 validacao_automatica/auditar_detector_landmarks.py \
    ~/Downloads/piloto_definitivo.zip \
    ~/Downloads/piloto_predicao_ekf.zip \
    --baseline 02a6c674e410a58629779fede9351021907d35df \
    --saida /tmp/auditoria_detector_ekf
```

## Covariância, associação e rota

A auditoria de odometria (`AUDITORIA_ODOMETRIA_EKF.csv`) compara
incrementos locais SE(2) da odometria e do ground truth a cada 0,1 s,
usando interpolação temporal. Intervalos com deslocamento real acima
de 1 mm ou rotação acima de 0,1 grau são classificados como movimento.
Nos oito ensaios, o RMSE angular durante movimento da odometria fornecida
ao SLAM variou de cerca de 0,00349 a 0,00578 rad por intervalo; o P95
variou aproximadamente de 0,00457 a 0,01140 rad. O piso de
`minStdPHI=0.05` do modelo de movimento é maior que esses resíduos.
Isso motiva calibração futura se necessário, mas não demonstra por
si só um erro de modelagem: há vieses, correlação temporal, deslizamento
e termos de ruído dependentes de movimento.

Nesta atualização **não** se modificam parâmetros da covariância, a
associação nativa do MRPT, os perfis sensoriais, ou a correção anterior
da predição inicial. A melhoria de observabilidade deve ser validada
isoladamente; mais observações válidas não garantem que a associação
de dados as ligue ao landmark correto.

A rota fixa do mapa 2 permanece a mesma para os três métodos. Uma
amostragem de 1001 pontos em cada segmento retilíneo (incluindo a
partida após bootstrap em (0,8; 0,0)) encontrou distância mínima de
0,50 m do centro ideal à geometria dos obstáculos e paredes do SDF.
Isso supera o raio de inflação configurado de 0,35 m; não garante
que o controlador siga os segmentos ideais. Não há justificativa
geométrica para alterar a rota nesta etapa.

## Validação e execução

```bash
python3 -m unittest tests.test_detector_landmarks_offline -v
source /opt/ros/lyrical/setup.bash
source install/setup.bash
colcon build --symlink-install --packages-select tcc_slam_bringup \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 executar_bateria_oficial.py --modo piloto --piloto-local \
    --bateria piloto_landmarks_ekf
python3 analisar_bateria_oficial.py --bateria piloto_landmarks_ekf
python3 comparar_bateria_oficial.py --bateria piloto_landmarks_ekf
```

Os dez testes geométricos offline passam. A auditoria verifica a
qualidade da detecção, não o sucesso da rota ou a acurácia final
do filtro. O novo piloto local deve verificar as aquisições válidas,
os saltos de pose e o desempenho computacional do EKF com a maior
quantidade de observações. A versão precisa de confirmação no ROS
2 Lyrical e no MRPT instalados no computador de aquisição. Falhas
operacionais genuínas permanecem resultados válidos; não se deve
ajustar a rota ou repetir ensaios apenas para obter 12/12 conclusões.
