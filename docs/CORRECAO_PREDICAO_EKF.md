# Correção da predição inicial do EKF-SLAM (MRPT)

## Evidência experimental

No experimento piloto 964 (EKF, rota fixa, mapa 2, perfil nominal), a rosbag
contém 651 poses nativas do EKF antes da primeira detecção de um landmark
(69,2 s simulados). A pose permaneceu na origem apesar de existir odometria
válida e movimento. O diagnóstico isolado da biblioteca instalada, com
`ekf_slam.ini` do projeto e ações sintéticas, retornou 1/4 verificações:
falharam translação e rotação antes de qualquer landmark, além da chegada
do primeiro landmark após movimento. O controle com landmark inicial passou.
Nas falhas, a covariância também permaneceu zerada.

## Escopo e modelo

A classe `EKFInitialPrediction` estende `CRangeBearingKFSLAM2D`. Para a
aquisição ao vivo, enquanto o estado possui somente a pose do robô (três
componentes), a predição aplica o incremento odométrico **já calculado pelo
modelo de movimento original**, representado pela PDF gaussiana do próprio
MRPT. A composição SE(2) atualiza a média e a covariância, com
`P' = F P F^T + G Q G^T`. O primeiro incremento nulo apenas estabelece
a origem, sem ruído artificial inicial.

Na primeira medição real de distância/ângulo, a biblioteca recebe a pose e
a covariância preditas e uma ação determinística nula, de modo que a mesma
translação/rotação não seja contabilizada duas vezes. A ampliação do estado
com o landmark e todas as associações/correções seguintes são realizadas
pelo EKF do MRPT. A partir do primeiro landmark, o processamento completo
volta a ser nativo, incluindo a propagação das covariâncias cruzadas.

A alteração não usa ground truth, não insere landmarks falsos, não modifica
o detector, o ruído, a navegação, as rotas ou os critérios de avaliação.
Aplica-se a todos os ensaios EKF ao vivo. O modo de reprodução de rawlogs
pré-existentes não foi alterado por este patch.

## Regressão obrigatória

No workspace existente, após aplicar o patch e carregar ROS:

```bash
bash validar_predicao_ekf.sh
```

O teste compila a extensão diretamente contra a versão instalada do MRPT,
sem executar a simulação. Espera-se 7/7 verificações, incluindo comparação
da covariância com a predição analítica; preservação da pose, covariância e
correlações na inserção da primeira medição; equivalência com o MRPT nativo
no caso em que já há landmark; e teste de 650 incrementos sem detecções.

Só depois de aprovação:

```bash
colcon build --symlink-install --packages-select mrpt_ekf_slam_2d \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 executar_bateria_oficial.py --modo piloto --piloto-local \
    --bateria piloto_predicao_ekf
```

O piloto local não aprova a bateria oficial e não exige commit. Após análise
do piloto, consolidar a versão corrigida e registrar um novo tag/piloto
limpo, sem reaproveitar a assinatura da versão anterior.

A aprovação da implementação não exige que o método complete todos os
percursos: falhas reais de desempenho, adquiridas corretamente, precisam
continuar registradas. A predição não pode, entretanto, descartar movimento
válido devido à ausência inicial de landmarks.

**Limite da validação disponível:** a biblioteca MRPT/ROS 2 Lyrical não está
instalada no ambiente que preparou o patch. A compilação e a execução das
regressões no computador de aquisição são obrigatórias antes de utilizar
esta versão na bateria.
