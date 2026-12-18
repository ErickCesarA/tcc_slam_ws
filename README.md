# TCC SLAM — Etapa 2 (candidata à validação)

Revisão da versão de código enviada por Erick, exportada do commit
`f8c01d90932552d3142d9016f373521b49b7735b`. Esta cópia contém **somente código,
configurações, testes e documentação**, sem resultados dos experimentos.
Não é a versão oficial congelada. **Não execute ainda a bateria de 144 ensaios.**

Leia [docs/ETAPA_2.md](docs/ETAPA_2.md) para as decisões metodológicas,
alterações, limitações e comandos de compilação e piloto. Os scripts antigos
foram preservados para inspeção e compatibilidade; o executor automatizado
oficial será revisado na etapa 3, antes de qualquer nova bateria.

## Compilar em um workspace novo (ROS 2 Lyrical)

Abra um terminal limpo, sem sourcing de outros workspaces ROS:

```bash
cd ~/tcc_slam_etapa2_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
python3 -m unittest discover -s tests -v
```

O programa foi testado offline (Python), mas a compilação C++ e a execução
integrada ROS 2/Gazebo/MRPT/Nav2 precisam ser confirmadas no ambiente do TCC.
