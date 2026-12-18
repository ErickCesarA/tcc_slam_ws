# TCC SLAM — Etapa 3 (candidata à validação)

Workspace ROS 2 Lyrical para avaliar GraphSLAM, RBPF-SLAM e EKF-SLAM.
Atualização incremental da etapa 2: preservar o repositório Git existente.
Somente código, configurações, testes e documentação devem ir ao Git.

**Não execute ainda a campanha oficial de 144 ensaios.** Consulte
[docs/ETAPA_3.md](docs/ETAPA_3.md) para o protocolo automatizado, isolamento,
auditoria, piloto e retomada; [docs/ETAPA_2.md](docs/ETAPA_2.md) descreve as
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
python3 executar_bateria_oficial.py --modo piloto --campanha piloto_etapa3
```

Os resultados ficam em `campanhas_tcc/` (ignorado pelo Git). Os scripts
legados continuam disponíveis para inspeção; não devem ser utilizados na
nova campanha oficial. A integração ROS e os analisadores novos ainda
precisam de validação.
