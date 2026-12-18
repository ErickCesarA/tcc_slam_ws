# TCC SLAM — Bateria experimental automatizada

Workspace ROS 2 Lyrical para avaliar GraphSLAM, RBPF-SLAM e EKF-SLAM.
Atualização da implementação SLAM e dos sensores: preservar o repositório Git existente.
Somente código, configurações, testes e documentação devem ir ao Git.

**Não execute ainda a bateria oficial de 144 ensaios.** Consulte
[docs/PROTOCOLO_BATERIA_EXPERIMENTAL.md](docs/PROTOCOLO_BATERIA_EXPERIMENTAL.md) para o protocolo automatizado, isolamento,
auditoria, piloto e retomada; [docs/IMPLEMENTACAO_SLAM_E_SENSORES.md](docs/IMPLEMENTACAO_SLAM_E_SENSORES.md) descreve as
mudanças de base e as limitações metodológicas.

## Compilar no workspace existente

```bash
cd ~/tcc_slam_ws
source /opt/ros/lyrical/setup.bash
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 -m unittest discover -s tests -v
python3 executar_bateria_oficial.py --modo oficial --planejar
```

Após revisão e commit limpo, rode o piloto:

```bash
python3 executar_bateria_oficial.py --modo piloto --bateria bags_validacao
```

Após o piloto, execute `python3 analisar_bateria_oficial.py --bateria bags_validacao` e `python3 comparar_bateria_oficial.py --bateria bags_validacao`; confira [docs/ANALISE_BATERIA_OFICIAL.md](docs/ANALISE_BATERIA_OFICIAL.md).

Os resultados ficam em `baterias_tcc/` (ignorado pelo Git). Os scripts
legados continuam disponíveis para inspeção; não devem ser utilizados na
nova bateria oficial. A integração ROS e os analisadores novos ainda
precisam de validação.
